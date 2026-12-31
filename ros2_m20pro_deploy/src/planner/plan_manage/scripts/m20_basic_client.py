#!/usr/bin/env python3
"""Read-only AOS usage-mode telemetry for the live navigation interlock."""
import json
import os
import secrets
import socket
import struct
import threading
import time

AOS_DEFAULT_HOST = os.environ.get("M20_AOS_HOST", "10.21.31.103")
AOS_DEFAULT_PORT = int(os.environ.get("M20_BASIC_SERVER_PORT", "30001"))

def _pack_frame(type_id: int, command_id: int, items: dict, seq: int = 1) -> bytes:
    payload = {
        "PatrolDevice": {
            "Type": int(type_id),
            "Command": int(command_id),
            "Time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "Items": items if items is not None else {},
        }
    }
    body = json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    hdr = struct.pack("<4BHHB7B", 0xEB, 0x90, 0xEB, 0x90, len(body), int(seq) & 0xFFFF, 1, 0, 0, 0, 0, 0, 0, 0)
    return hdr + body


def _parse_frames(buf: bytes):
    pkts = []
    i = 0
    n = len(buf)
    while n - i >= 16:
        magic = buf[i : i + 4]
        if magic not in (b"\xeb\x90\xeb\x90", b"\xeb\x91\xeb\x90"):
            i += 1
            continue
        plen = struct.unpack("<H", buf[i + 4 : i + 6])[0]
        if n - i < 16 + plen:
            break
        raw = buf[i + 16 : i + 16 + plen].decode("utf-8", "replace")
        try:
            pkts.append(json.loads(raw))
        except Exception:
            pkts.append({"_raw": raw})
        i += 16 + plen
    return pkts, buf[i:]


class ModeMonitor:
    """Only request telemetry. Never take control from a remote operator."""

    # BasicStatus arrives at 2 Hz. Fail closed after two missed reports.
    TIMEOUT = 1.1

    def __init__(self):
        self._last = (None, None, 0.0)
        self._stop = threading.Event()
        self._lock = threading.RLock()
        self._session = ""
        self._last_nav = False

    def start(self):
        threading.Thread(target=self._run, name="aos-mode", daemon=True).start()

    def stop(self):
        self._stop.set()

    def reason(self, now):
        return self.snapshot(now)[0]

    def snapshot(self, now):
        with self._lock:
            reason = self._reason(now)
            return reason, self._last[0], "" if reason else self._session

    def _reason(self, now):
        mode, charge, stamp = self._last
        if mode is None or now - stamp > self.TIMEOUT:
            return "aos_status_timeout"
        if mode != 1:
            return "manual_override"
        if charge not in (None, 0):
            return "aos_not_idle"
        return ""

    def publish(self, session, send, brake=None):
        """Serialize the last check and ROS send against the telemetry thread."""
        with self._lock:
            reason = self._reason(time.monotonic())
            if session and session == self._session and not reason:
                send()
                return True
            # Unknown telemetry while under navigation: only a zero command.
            # Never keep sending even zeros against confirmed manual control.
            if self._last_nav and reason == "aos_status_timeout" and brake:
                brake()
            return False

    def _update(self, mode, charge, now):
        with self._lock:
            was_valid = not self._reason(now)
            self._last = (mode, charge, now)
            if mode is not None:
                self._last_nav = mode == 1 and charge in (None,0)
            if self._reason(now):
                self._session = ""
            elif not was_valid:
                # A loss and recovery can happen between two bridge ticks.
                self._session = secrets.token_hex(12)

    def _receive(self, packet, now):
        pd = packet.get("PatrolDevice") if isinstance(packet, dict) else None
        if not isinstance(pd, dict) or (pd.get("Type"), pd.get("Command")) != (1002, 6):
            return
        items = pd.get("Items")
        # Firmware reports either flat Items or a nested BasicStatus.
        basic = items.get("BasicStatus", items) if isinstance(items, dict) else None
        if isinstance(basic, dict):
            mode = basic.get("ControlUsageMode")
            charge = basic.get("Charge")
            if isinstance(mode, str) and mode.isdecimal():
                mode = int(mode)
            if isinstance(charge, str) and charge.isdecimal():
                charge = int(charge)
            self._update(mode if type(mode) is int else None, charge, now)
        else:
            self._update(None, None, now)

    def _run(self):
        while not self._stop.is_set():
            try:
                with socket.create_connection((AOS_DEFAULT_HOST, AOS_DEFAULT_PORT), timeout=2.5) as sock:
                    sock.settimeout(0.5)
                    buf = b""
                    seq = 0
                    next_request = 0.0
                    while not self._stop.is_set():
                        now = time.monotonic()
                        if now >= next_request:
                            seq += 2
                            sock.sendall(_pack_frame(100, 100, {}, seq - 1) + _pack_frame(1002, 2, {}, seq))
                            next_request = now + 1.0
                        try:
                            chunk = sock.recv(16384)
                        except socket.timeout:
                            continue
                        if not chunk:
                            break
                        packets, buf = _parse_frames(buf + chunk)
                        for packet in packets:
                            self._receive(packet, time.monotonic())
            except OSError:
                pass
            finally:
                self._update(None, None, time.monotonic())
            self._stop.wait(1.0)


def navigation_ready(timeout=4.0):
    """One read-only preflight, before stopping a factory planner."""
    monitor = ModeMonitor()
    monitor.start()
    deadline = time.monotonic()+timeout
    try:
        while time.monotonic() < deadline:
            reason = monitor.reason(time.monotonic())
            if reason != "aos_status_timeout":
                return not reason
            time.sleep(.05)
        return False
    finally:
        monitor.stop()


if __name__ == "__main__":
    if not navigation_ready():
        raise SystemExit("未确认 AOS 导航模式，请先用遥控器选择导航模式并检查状态。")
    print("ControlUsageMode=1")
