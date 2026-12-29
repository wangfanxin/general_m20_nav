#!/usr/bin/env python3
"""Read-only AOS usage-mode telemetry for the live navigation interlock."""
import json
import os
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

    def __init__(self):
        self._last = (None, None, 0.0)
        self._stop = threading.Event()

    def start(self):
        threading.Thread(target=self._run, name="aos-mode", daemon=True).start()

    def stop(self):
        self._stop.set()

    def reason(self, now):
        mode, charge, stamp = self._last
        if mode is None or now - stamp > 2.0:
            return "aos_status_timeout"
        if mode != 1:
            return "manual_override"
        if charge not in (None, 0):
            return "aos_not_idle"
        return ""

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
            self._last = (mode if type(mode) is int else None, charge, now)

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
                self._last = (None, None, 0.0)
            self._stop.wait(1.0)
