#!/usr/bin/env python3
"""
山猫 M20 Pro 机载总控网页服务 (GOS 10.21.31.104:8090)
提供免命令行的双模式一键切换界面：
  - 模式 1：与桌面共用机载 BIEVR 录制、回环和地图校验
  - 模式 2：实机预览、规划与执行（自动停 NOS 原厂规划 + 启动定位/Mode 3 实车导航 + 内嵌 :8088 控制台）
"""

import json
import math
import os
import re
import subprocess
import threading
import time
import urllib.request
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

_SCRIPT_DIR = Path(__file__).resolve().parent
_DEFAULT_REPO = _SCRIPT_DIR.parent if _SCRIPT_DIR.name == "scripts" else (_SCRIPT_DIR / "SCAN-Planner-Ros2")
GOS_REPO = Path(os.environ.get("M20_GOS_REPO", str(_DEFAULT_REPO)))
_ws = GOS_REPO.parent
if _ws.name == "m20-mapping-nav" and (_ws.parent / "m20-bievr").is_dir():
    _ws = _ws.parent
    os.environ.setdefault("M20_CONTAINER_NAME", "m20_mapping_nav")
GOS_WS = Path(os.environ.get("M20_GOS_WS", os.environ.get("M20_WS_HOST_DIR", str(_ws))))
GOS_DATA = GOS_WS / "data"
GOS_MAPS = GOS_DATA / "maps"
GOS_LOGS = GOS_DATA / "logs"
NOS_HOST = os.environ.get("M20_NOS_HOST", "10.21.31.106")
NOS_USER = os.environ.get("M20_NOS_USER", "user")
PORT = int(os.environ.get("M20_SUPERVISOR_PORT", "8090"))

def run_cmd(cmd, timeout=120, env=None, stdin=""):
    merged_env = os.environ.copy()
    if env:
        merged_env.update(env)
    proc = subprocess.run(
        cmd,
        cwd=str(GOS_REPO),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        input=stdin,
        timeout=timeout,
        env=merged_env,
    )
    return proc.returncode, proc.stdout


def run_gos(args, timeout=120):
    return run_cmd(["./scripts/m20_gos.sh", *args], timeout=timeout)


RECORDER = GOS_WS / "m20-bievr/mapper/record.py"
RECORDING = ("starting", "recording", "closing", "rebuilding", "checking")


def bievr(*args):
    if not RECORDER.is_file():
        return {"ok": False, "phase": "missing", "error": "请先安装机载 BIEVR 录制组件"}
    sudo = ["sudo", "-n"] if args[0] != "status" and os.geteuid() else []
    try:
        rc, out = run_cmd([*sudo, "python3", str(RECORDER), *args], timeout=20)
        data = json.loads(out)
        if isinstance(data, dict) and (not rc or data.get("error")):
            return data
    except (OSError, ValueError, subprocess.TimeoutExpired):
        pass
    return {"ok": False, "phase": "unknown", "error": "无法访问 BIEVR，请检查机载服务权限或使用桌面录制页"}


def run_nos(remote_cmd, timeout=20, stdin=""):
    env = {}
    if os.environ.get("M20_NOS_PASSWORD"):
        env.update(SSH_ASKPASS=str(GOS_REPO / "scripts/m20_nos_askpass.sh"),
                   SSH_ASKPASS_REQUIRE="force", DISPLAY="1")
    return run_cmd(
        [
            "ssh",
            "-o", "StrictHostKeyChecking=accept-new",
            "-o", "ConnectTimeout=5",
            f"{NOS_USER}@{NOS_HOST}",
            remote_cmd,
        ],
        timeout=timeout,
        env=env, stdin=stdin,
    )


def nos_planner_status():
    try:
        rc, out = run_nos("systemctl is-active planner.service 2>&1 || true", timeout=8)
    except (OSError, subprocess.TimeoutExpired):
        return "unknown"
    if rc:
        return "unknown"
    lines = [l.strip() for l in out.splitlines() if l.strip()]
    state = lines[-1] if lines else "unknown"
    if state in ("active", "inactive", "dead", "activating", "deactivating", "failed"):
        return state
    return f"unknown ({state[:40]})"


def nos_planner_set(action):
    assert action in ("start", "stop")
    password = os.environ.get("M20_NOS_SUDO_PASSWORD", os.environ.get("M20_NOS_PASSWORD"))
    sudo = "sudo -S -p ''" if password else "sudo -n"
    return run_nos(
        f"{sudo} systemctl {action} planner.service && (systemctl is-active planner.service || true)",
        timeout=15, stdin=password + "\n" if password else "",
    )


def check_editor_ready(pcd=None, live=None):
    try:
        with urllib.request.urlopen("http://127.0.0.1:8088/api/state", timeout=1.5) as resp:
            state = json.load(resp)
            if state.get("profile") != "mapping-nav" or not state.get("online") or state.get("pct_strategy") != "wide":
                return False
            if pcd is None:
                return True
            telemetry = state["live"]
            bridge = telemetry.get("bridge_status") or {}
            return (state["pcd_name"] == pcd and telemetry.get("bridge_alive")
                    and bridge.get("dryrun") is (not live))
    except Exception:
        return False


def get_container_procs():
    rc, out = run_cmd(
        [
            "docker", "exec", os.environ.get("M20_CONTAINER_NAME", "scan_planner_m20pro"), "bash", "-c",
            "ps -eo comm=,args= | grep -E 'super_lio_node|bievr_localize|relocation_node|scan_planner_node|twist_to_nav_cmd_bridge|map_route_editor|m20_imu_relay|ros2 bag|step1_navigation\\.launch\\.py' | grep -v grep || true",
        ],
        timeout=6,
    )
    if rc != 0:
        return []
    return [l.strip() for l in out.splitlines() if l.strip()]


def tail_log(filename, max_lines=35):
    p = GOS_LOGS / filename
    if not p.is_file():
        return ""
    try:
        text = p.read_text(encoding="utf-8", errors="replace")
    except Exception:
        return ""
    lines = [l for l in text.splitlines() if "ddsi_udp_conn_write" not in l]
    return "\n".join(lines[-max_lines:])


def list_maps():
    GOS_MAPS.mkdir(parents=True, exist_ok=True)
    items = []
    for f in sorted(GOS_MAPS.glob("*.pcd"), key=lambda x: x.stat().st_mtime, reverse=True):
        if not f.is_file() or not re.fullmatch(r"[\w-][\w.-]*\.pcd", f.name):
            continue
        st = f.stat()
        items.append({
            "name": f.name,
            "stem": f.stem,
            "size_mb": round(st.st_size / (1024 * 1024), 2),
            "mtime": int(st.st_mtime),
        })
    return items


class HubState:
    def __init__(self):
        self.lock = threading.Lock()
        self.busy = False
        self.busy_msg = ""
        self.last_action = ""
        self.last_output = ""
        self.last_ok = True
        self.active_mode_hint = "idle"  # idle | mapping | nav_live | nav_dryrun
        self.nos_cache = {"state": "unknown", "ts": 0.0}

    def get_nos_state(self, force=False):
        now = time.monotonic()
        if not force and (now - self.nos_cache["ts"] < 5.0):
            return self.nos_cache["state"]
        st = nos_planner_status()
        self.nos_cache = {"state": st, "ts": now}
        return st

    def start_job(self, desc, fn):
        with self.lock:
            if self.busy:
                return False, f"正在执行：{self.busy_msg}，请稍候"
            self.busy = True
            self.busy_msg = desc
            self.last_action = desc

        def runner():
            try:
                ok, out = fn()
                with self.lock:
                    self.last_ok = ok
                    self.last_output = out
            except Exception as exc:
                with self.lock:
                    self.last_ok = False
                    self.last_output = f"[EXCEPTION] {exc}"
            finally:
                with self.lock:
                    self.busy = False
                    self.busy_msg = ""
                self.get_nos_state(force=True)

        threading.Thread(target=runner, daemon=True).start()
        return True, "started"

    def snapshot(self):
        procs = get_container_procs()
        joined = "\n".join(procs)
        session = bievr("status")
        has_map = session.get("phase") in RECORDING or "super_lio_node" in joined
        has_nav = "scan_planner_node" in joined or "relocation_node" in joined or "bievr_localize" in joined
        has_live = has_nav and ("bridge_dryrun:=false" in joined or self.active_mode_hint == "nav_live")
        if has_map:
            mode = "mapping"
        elif has_nav:
            mode = "nav_live" if has_live else "nav_dryrun"
        else:
            mode = "idle"

        preview = session.get("preview") or {}
        map_init_done = bool(session.get("phase") == "recording" and session.get("ready")
                             and preview.get("poses") and preview.get("age", 99) < 5
                             and not session.get("live_error") and session.get("elapsed",0) >= 4)
        active_map = session.get("name", "")
        step0_log = json.dumps({k:session[k] for k in (
            "phase","name","elapsed","free_gib","preview","windows","points","loops",
            "gravity_applied","gravity_tilt_deg","near_removed","other_removed","warning","error")
            if k in session}, ensure_ascii=False, indent=2)

        with self.lock:
            busy = self.busy
            busy_msg = self.busy_msg
            last_action = self.last_action
            last_output = self.last_output
            last_ok = self.last_ok

        return {
            "ok": True,
            "profile": "mapping-nav",
            "mode": mode,
            "busy": busy or session.get("phase") in ("closing","rebuilding","checking"),
            "busy_msg": busy_msg if busy else "结束建图并校验 BIEVR 地图",
            "record_phase": session.get("phase"),
            "last_action": last_action,
            "last_ok": last_ok,
            "last_output": last_output[-3000:],
            "nos_planner": self.get_nos_state(),
            "editor_ready": check_editor_ready(),
            "map_init_done": map_init_done,
            "active_map": active_map,
            "maps": list_maps(),
            "active_procs": procs,
            "step0_log": step0_log,
            "step1_log": tail_log("step1_nav.log", 35),
        }


HUB = HubState()

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>山猫 M20 Pro 一体化控制中心</title>
<style>
  :root {
    --bg: #f4f7fb; --card: #ffffff; --border: #dde5f0; --text: #152238; --muted: #5a6b84;
    --primary: #1a66ff; --green: #0f9d58; --amber: #e67e22; --red: #d93025;
  }
  * { box-sizing: border-box; }
  body { margin: 0; font-family: "Segoe UI","PingFang SC","Microsoft YaHei",sans-serif; background: var(--bg); color: var(--text); }
  .topbar {
    position: sticky; top: 0; z-index: 50;
    display: flex; align-items: center; justify-content: space-between; gap: 12px; flex-wrap: wrap;
    background: #0f1b2d; color: #fff; padding: 10px 18px; box-shadow: 0 2px 10px rgba(0,0,0,.18);
  }
  .brand { display: flex; align-items: center; gap: 10px; font-weight: 700; font-size: 16px; }
  .brand .dot { width: 10px; height: 10px; border-radius: 50%; background: #22c55e; box-shadow: 0 0 8px #22c55e; }
  .badges { display: flex; align-items: center; gap: 8px; flex-wrap: wrap; }
  .badge { padding: 4px 10px; border-radius: 999px; font-size: 12px; font-weight: 600; background: rgba(255,255,255,.12); }
  .badge.green { background: rgba(34,197,94,.22); color: #86efac; }
  .badge.blue { background: rgba(59,130,246,.28); color: #93c5fd; }
  .badge.amber { background: rgba(245,158,11,.25); color: #fde68a; }
  .badge.red { background: rgba(239,68,68,.28); color: #fca5a5; }
  .btn {
    border: none; border-radius: 8px; padding: 8px 14px; font-size: 13px; font-weight: 600;
    cursor: pointer; transition: .15s; display: inline-flex; align-items: center; gap: 6px;
  }
  .btn:disabled { opacity: .5; cursor: not-allowed; }
  .btn-primary { background: var(--primary); color: #fff; }
  .btn-primary:hover:not(:disabled) { background: #1452cc; }
  .btn-green { background: var(--green); color: #fff; }
  .btn-green:hover:not(:disabled) { background: #0b7d45; }
  .btn-amber { background: var(--amber); color: #fff; }
  .btn-amber:hover:not(:disabled) { background: #c56817; }
  .btn-red { background: var(--red); color: #fff; }
  .btn-red:hover:not(:disabled) { background: #b2251c; }
  .btn-ghost { background: #eef3fa; color: var(--text); }
  .btn-ghost:hover:not(:disabled) { background: #e1eaf6; }

  .tabs { display: flex; gap: 10px; padding: 12px 18px 0; }
  .tab {
    padding: 10px 20px; border-radius: 10px 10px 0 0; font-weight: 700; font-size: 14px;
    background: #e3ebf6; color: var(--muted); cursor: pointer; border: 1px solid transparent;
  }
  .tab.active { background: var(--card); color: var(--primary); border-color: var(--border); border-bottom-color: var(--card); }

  .container { padding: 0 18px 18px; }
  .panel {
    background: var(--card); border: 1px solid var(--border); border-radius: 0 12px 12px 12px;
    padding: 16px; box-shadow: 0 2px 8px rgba(15,27,45,.05); display: none;
  }
  .panel.active { display: block; }
  .row { display: flex; align-items: center; gap: 12px; flex-wrap: wrap; margin-bottom: 12px; }
  label { font-size: 13px; color: var(--muted); font-weight: 600; }
  input[type=text], select {
    padding: 7px 10px; border: 1px solid var(--border); border-radius: 7px; font-size: 13px; color: var(--text); background: #fff;
  }
  .banner {
    padding: 10px 14px; border-radius: 9px; font-size: 13px; margin-bottom: 12px;
    background: #eef5ff; border: 1px solid #c9dfff; color: #19458f;
  }
  .banner.ok { background: #eafaf1; border-color: #b7ebd0; color: #0e6b3b; }
  .banner.warn { background: #fff7e6; border-color: #ffe0a3; color: #8a5200; }
  .banner.err { background: #fdecec; border-color: #f8c2c2; color: #9c1b1b; }
  .grid2 { display: grid; grid-template-columns: 1.4fr 1fr; gap: 14px; }
  @media (max-width: 960px) { .grid2 { grid-template-columns: 1fr; } }
  .subcard { border: 1px solid var(--border); border-radius: 10px; padding: 12px; background: #fafcff; }
  .subcard h4 { margin: 0 0 8px; font-size: 13px; color: var(--muted); }
  pre.logbox {
    margin: 0; background: #0f172a; color: #e2e8f0; border-radius: 8px; padding: 10px;
    font-size: 12px; line-height: 1.45; max-height: 290px; overflow: auto; white-space: pre-wrap; word-break: break-all;
  }
  table.maptbl { width: 100%; border-collapse: collapse; font-size: 12px; }
  table.maptbl th, table.maptbl td { text-align: left; padding: 6px 8px; border-bottom: 1px solid var(--border); }
  .iframe-wrap {
    margin-top: 10px; border: 1px solid var(--border); border-radius: 10px; overflow: hidden;
    height: calc(100vh - 235px); min-height: 600px; background: #fff; position: relative;
  }
  .iframe-wrap iframe { width: 100%; height: 100%; border: none; display: block; }
  .iframe-placeholder {
    display: flex; flex-direction: column; align-items: center; justify-content: center;
    height: 100%; color: var(--muted); gap: 10px; font-size: 14px;
  }
</style>
</head>
<body>
  <div class="topbar">
    <div class="brand">
      <span class="dot"></span>
      <span>山猫 M20 Pro 一体化控制中心</span>
    </div>
    <div class="badges">
      <span class="badge blue" id="bdMode">模式: 检测中...</span>
      <span class="badge" id="bdNos">NOS 原厂规划: --</span>
      <span class="badge" id="bdEditor">导航网页 :8088: --</span>
      <span class="badge amber" id="bdBusy" style="display:none;">处理中...</span>
    </div>
    <div style="display:flex;gap:8px;">
      <button class="btn btn-ghost" onclick="runDiag('sensor')">传感器体检</button>
      <button class="btn btn-ghost" onclick="runDiag('chassis')">底盘状态体检</button>
      <button class="btn btn-red" onclick="stopAll()">⏹ 停止任务并恢复原厂</button>
    </div>
  </div>

  <div class="tabs">
    <div class="tab active" id="tab1" onclick="switchTab(1)">① 建图</div>
    <div class="tab" id="tab2" onclick="switchTab(2)">② 多楼层规划与导航</div>
  </div>

  <div class="container">
    <div id="globalNotice" class="banner" style="display:none;margin-top:10px;"></div>

    <!-- 模式 1：录制地图 -->
    <div class="panel active" id="panel1">
      <div class="banner" id="mapInitBanner">
        操作流程：先用遥控器让狗保持<b>站立（普通遥控模式）</b> → 点<b>开始录制地图</b> → 等上方提示 <b>Map init done</b> 后遥控慢走建图 → 走完停稳点<b>结束建图并保存</b>。多楼层请连续采集各层和楼梯，最后统一保存。
      </div>
      <div class="row">
        <label>地图名称：</label>
        <input type="text" id="mapNameInput" placeholder="留空按时间命名" style="width:180px;" />
        <span>BIEVR · 双雷达与 IMU · 结束后回环优化</span>
        <button class="btn btn-green" id="btnMapStart" onclick="startMapping()">▶ 切换原厂模式并开始建图</button>
        <button class="btn btn-amber" id="btnMapStop" onclick="stopMapping()">■ 结束建图并保存校验</button>
      </div>
      <div class="grid2">
        <div class="subcard">
          <h4>机载录制与重建状态</h4>
          <pre class="logbox" id="step0Log">（尚未启动建图）</pre>
        </div>
        <div class="subcard">
          <h4>GOS 已存先验地图（/ws/data/maps）</h4>
          <table class="maptbl">
            <thead><tr><th>地图文件</th><th>大小</th><th>快捷操作</th></tr></thead>
            <tbody id="mapListBody"><tr><td colspan="3">加载中...</td></tr></tbody>
          </table>
        </div>
      </div>
    </div>

    <!-- 模式 2：实机导航 -->
    <div class="panel" id="panel2">
      <div class="row">
        <label>先验地图：</label>
        <select id="navMapSel" style="min-width:200px;"></select>
        <label for="initPose">初始位姿</label>
        <input id="initPose" placeholder="默认原点 · x,y,z,roll,pitch,yaw" style="width:245px" title="world 机身坐标，米和度。留空使用建图原点。" />
        <label>下发模式：</label>
        <select id="navLiveSel">
          <option value="true">实车闭环（nav-live，自动停原厂规划）</option>
          <option value="false" selected>空跑预览（nav-dryrun，不动车）</option>
        </select>
        <label for="climbSpeed">直梯上行</label>
        <select id="climbSpeed">
          <option value="0.40" selected>踏步确认后 0.40 m/s</option>
          <option value="0">保守 0.15 m/s</option>
        </select>
        <button class="btn btn-primary" id="btnNavStart" onclick="startNav()">启动定位与规划</button>
        <button class="btn btn-ghost" onclick="reloadNavIframe()">🔄 刷新下方地图控制台</button>
        <button class="btn btn-ghost" onclick="openNavNewTab()">↗ 新标签页全屏打开</button>
      </div>
      <div class="banner warn" style="margin-bottom:8px;padding:7px 12px;font-size:12px;">
        <b>跨层规划</b>　核对楼层高程 → 标定楼梯框和上下入口 → 分层选点 → 一键联通。平地与楼梯按区域切换步态。
        <br>平地 0x3002，进入楼梯区停稳切换 0x3003，转弯、平台和下楼限速 0.15 m/s。仅直线上楼允许提速。
        <br>实车需手动切到导航模式和 RL(17)，专人手持实体急停。电脑断网后已接收的路线继续机载执行，网页急停不可用。换地图请先停机。
      </div>
      <div class="iframe-wrap" id="navFrameWrap">
        <div class="iframe-placeholder" id="navPlaceholder">
          <div>尚未启动模式 2 导航控制台（端口 :8088）</div>
          <div>选择地图后点击上方 <b>「启动定位与规划」</b>，启动后将自动在此展示规划与执行界面。</div>
        </div>
        <iframe id="navIframe" style="display:none;"></iframe>
      </div>
    </div>
  </div>

<script>
let currentTab = 1;
let iframeLoaded = false;
let lastEditorReady = false;
let lastMapsKey = "";

function navBaseUrl() {
  return `http://${window.location.hostname}:8088`;
}

function switchTab(n) {
  currentTab = n;
  document.getElementById("tab1").classList.toggle("active", n === 1);
  document.getElementById("tab2").classList.toggle("active", n === 2);
  document.getElementById("panel1").classList.toggle("active", n === 1);
  document.getElementById("panel2").classList.toggle("active", n === 2);
  if (n === 2 && lastEditorReady && !iframeLoaded) {
    reloadNavIframe();
  }
}

function reloadNavIframe() {
  const f = document.getElementById("navIframe");
  const ph = document.getElementById("navPlaceholder");
  f.src = navBaseUrl() + "/?_t=" + Date.now();
  f.style.display = "block";
  ph.style.display = "none";
  iframeLoaded = true;
}

function openNavNewTab() {
  window.open(navBaseUrl(), "_blank");
}

function showNotice(msg, kind="") {
  const el = document.getElementById("globalNotice");
  el.textContent = msg;
  el.className = "banner" + (kind ? " " + kind : "");
  el.style.display = "block";
}

async function postJson(url, body) {
  const r = await fetch(url, {
    method: "POST",
    headers: {"Content-Type": "application/json"},
    body: JSON.stringify(body || {}),
  });
  return await r.json();
}

async function startMapping() {
  const mapName = document.getElementById("mapNameInput").value.trim() || ("site_" + Date.now());
  showNotice(`正在切换到模式 1（恢复原厂行动模式 + 启动建图 ${mapName}）...`, "warn");
  const res = await postJson("/api/hub/mode1/start", {map_name: mapName});
  if (!res.ok) showNotice(res.error || "启动失败", "err");
}

async function stopMapping() {
  showNotice("正在结束录制，等待机载回环、清理和地图校验…", "warn");
  const res = await postJson("/api/hub/mode1/stop", {});
  if (!res.ok) showNotice(res.error || "停止失败", "err");
}

async function startNav() {
  const pcd = document.getElementById("navMapSel").value;
  const init_pose = document.getElementById("initPose").value.trim();
  const live = document.getElementById("navLiveSel").value === "true";
  if (!pcd) { showNotice("请先选择一张地图！", "err"); return; }
  const ascent = document.getElementById("climbSpeed").value;
  if (live && !confirm(`直梯上行目标 ${ascent === "0" ? "0.15" : ascent} m/s。实车模式将停止 NOS 原厂规划，并允许底盘输出。电脑断网后仍会继续执行。请确认地图、初值、现场和实体急停已就绪。`)) return;
  iframeLoaded = false;
  showNotice(`正在切换到模式 2（${live ? "停原厂规划 + 实车导航" : "空跑预览"}，地图 ${pcd}）...`, "warn");
  const res = await postJson("/api/hub/mode2/start", {pcd, init_pose, live, ascent});
  if (!res.ok) showNotice(res.error || "启动失败", "err");
}

async function stopAll() {
  showNotice("正在安全停机并恢复 NOS 原厂规划服务...", "warn");
  const res = await postJson("/api/hub/stop_all", {});
  iframeLoaded = false;
  if (!res.ok) showNotice(res.error || "操作失败", "err");
}

async function runDiag(kind) {
  showNotice(`正在运行 ${kind === "sensor" ? "S1 传感器体检 (5s)" : "底盘控制状态体检 (5s)"}...`, "warn");
  const res = await postJson("/api/hub/diag", {kind});
  if (!res.ok) showNotice(res.error || "体检启动失败", "err");
}

function quickUseMap(name) {
  document.getElementById("navMapSel").value = name;
  switchTab(2);
}

let prevBusy = false;
async function pollStatus() {
  try {
    const r = await fetch("/api/hub/status");
    const d = await r.json();
    if (!d.ok) return;

    const modeMap = {
      idle: ["模式: 待机", "badge"],
      mapping: ["模式 1: 建图中", "badge green"],
      nav_live: ["模式 2: 实车导航 (LIVE)", "badge blue"],
      nav_dryrun: ["模式 2: 空跑预览 (DRYRUN)", "badge amber"],
    };
    const [mTxt, mCls] = modeMap[d.mode] || ["模式: 未知", "badge"];
    const bdMode = document.getElementById("bdMode");
    bdMode.textContent = mTxt; bdMode.className = mCls;

    const bdNos = document.getElementById("bdNos");
    bdNos.textContent = "NOS 原厂规划: " + (d.nos_planner === "active" ? "运行中 (原厂)" : d.nos_planner === "inactive" ? "已停止 (我方接管)" : d.nos_planner);
    bdNos.className = "badge " + (d.nos_planner === "active" ? "green" : d.nos_planner === "inactive" ? "blue" : "amber");

    const bdEd = document.getElementById("bdEditor");
    bdEd.textContent = "导航网页 :8088: " + (d.editor_ready ? "在线" : "未启动");
    bdEd.className = "badge " + (d.editor_ready ? "green" : "");
    lastEditorReady = !!d.editor_ready;

    const bdBusy = document.getElementById("bdBusy");
    bdBusy.style.display = d.busy ? "inline-block" : "none";
    bdBusy.textContent = "⏳ " + (d.busy_msg || "处理中...");
    for (const id of ["btnMapStart","btnMapStop","btnNavStart"]) {
      const b = document.getElementById(id);
      if (b) b.disabled = !!d.busy || (id === "btnMapStop" ? d.mode !== "mapping"
        : d.mode === "mapping" || (id === "btnNavStart" && d.mode === "nav_live"));
    }

    // 任务刚结束时弹出结果
    if (prevBusy && !d.busy && d.last_action) {
      if (d.last_ok && d.last_action.includes("结束建图") && d.record_phase === "done") {
        const savedPcd = `${d.active_map || "site"}.pcd`;
        const sel = document.getElementById("navMapSel");
        if (sel && Array.from(sel.options).some(o => o.value === savedPcd)) sel.value = savedPcd;
        showNotice(`✅ 建图已结束并保存完成（${savedPcd}）！下一步请切换到「② 实机预览、规划与执行」检查地图并规划路径。`, "ok");
      } else {
        const snippet = (d.last_output || "").split("\n").slice(-6).join(" | ");
        showNotice(`${d.last_ok ? "✅ 完成" : "❌ 异常"} [${d.last_action}]：${snippet}`, d.last_ok ? "ok" : "err");
      }
      if (d.last_ok && d.mode.startsWith("nav_") && d.editor_ready) {
        switchTab(2);
        reloadNavIframe();
      }
    }
    prevBusy = !!d.busy;

    const mapBanner = document.getElementById("mapInitBanner");
    if (mapBanner) {
      const savedPcd = `${d.active_map || "site"}.pcd`;
      if (d.record_phase === "error" && !d.busy) {
        mapBanner.className = "banner warn";
        mapBanner.textContent = "本次未生成地图，请检查机载录制与重建状态。";
      } else if (d.busy && (d.busy_msg || "").includes("结束建图")) {
        mapBanner.className = "banner warn";
        mapBanner.innerHTML = `⏳ 正在结束录制并优化校验 <b>${savedPcd}</b>，请稍候…`;
      } else if (d.mode === "mapping") {
        if (d.map_init_done) {
          mapBanner.className = "banner ok";
          mapBanner.innerHTML = `✅ <b>Map init done！</b> 正在录制地图 <b>${savedPcd}</b>，现在可以遥控慢走建图；走完停稳后点击「结束建图并保存校验」。`;
        } else {
          mapBanner.className = "banner warn";
          mapBanner.innerHTML = `⏳ 正在初始化建图 <b>${savedPcd}</b>，请让机器狗原地静止等待出现 Map init done...`;
        }
      } else if ((d.last_action || "").includes("结束建图") && d.record_phase === "done") {
        if (d.last_ok) {
          mapBanner.className = "banner ok";
          mapBanner.innerHTML = `✅ <b>建图已保存完成（${savedPcd}）！</b> 下一步请前往 <b>「② 实机预览、规划与执行」</b> 检查地图并规划路径。 <button class="btn btn-primary" style="margin-left:10px;padding:4px 12px;font-size:12px;" onclick="quickUseMap('${savedPcd}')">前往检查地图并规划路径 →</button>`;
        } else {
          mapBanner.className = "banner err";
          mapBanner.innerHTML = `❌ <b>建图保存出现异常</b>，请查看下方日志后重试或重新录制。`;
        }
      } else {
        mapBanner.className = "banner";
        mapBanner.innerHTML = `操作流程：先用遥控器让狗保持<b>站立（普通遥控模式）</b> → 点<b>开始录制地图</b> → 等上方提示 <b>Map init done</b> 后遥控慢走建图 → 走完停稳点<b>结束建图并保存</b>。多楼层请连续采集各层和楼梯，最后统一保存。`;
      }
    }

    document.getElementById("step0Log").textContent = d.step0_log || "（暂无建图日志）";

    // 更新地图列表
    const maps = d.maps || [];
    const mKey = maps.map(m => m.name + ":" + m.size_mb + ":" + m.mtime).join("|");
    if (mKey !== lastMapsKey) {
      lastMapsKey = mKey;
      const sel = document.getElementById("navMapSel");
      const prevSel = sel.value;
      sel.innerHTML = "";
      maps.forEach(m => {
        const opt = document.createElement("option");
        opt.value = m.name;
        opt.textContent = `${m.name} (${m.size_mb} MB)`;
        sel.appendChild(opt);
      });
      if (prevSel && maps.some(m => m.name === prevSel)) sel.value = prevSel;

      const tb = document.getElementById("mapListBody");
      tb.innerHTML = maps.length ? maps.map(m =>
        `<tr><td><b>${m.name}</b></td><td>${m.size_mb} MB</td><td><button class="btn btn-ghost" style="padding:3px 8px;font-size:11px;" onclick="quickUseMap('${m.name}')">用此图导航</button></td></tr>`
      ).join("") : `<tr><td colspan="3">暂无地图</td></tr>`;
    }

    if (currentTab === 2 && d.editor_ready && !iframeLoaded) {
      reloadNavIframe();
    } else if (!d.editor_ready && iframeLoaded) {
      document.getElementById("navIframe").style.display = "none";
      document.getElementById("navPlaceholder").style.display = "flex";
      iframeLoaded = false;
    }
  } catch (e) {}
}

pollStatus();
setInterval(pollStatus, 2000);
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _send_json(self, obj, code=HTTPStatus.OK):
        raw = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def _read_json(self):
        n = int(self.headers.get("Content-Length", "0") or "0")
        if n <= 0:
            return {}
        return json.loads(self.rfile.read(n).decode("utf-8"))

    def do_GET(self):
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            raw = HTML_PAGE.encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
            return
        if path == "/api/hub/status":
            self._send_json(HUB.snapshot())
            return
        self._send_json({"ok": False, "error": f"Not found: {path}"}, HTTPStatus.NOT_FOUND)

    def do_POST(self):
        path = urlparse(self.path).path
        try:
            body = self._read_json()
            if not isinstance(body, dict):
                raise ValueError("请求体必须为 JSON 对象")
        except Exception as exc:
            self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
            return

        if path in ("/api/hub/mode1/start", "/api/hub/mode1/stop", "/api/hub/mode2/start"):
            procs = "\n".join(get_container_procs())
            session = bievr("status")
            recording = session.get("phase") in RECORDING
            mapping = recording or "super_lio_node" in procs
            if session.get("phase") in ("unknown","closing","rebuilding","checking"):
                self._send_json({"ok":False, "error":session.get("error") or "请等待机载建图任务结束"}, HTTPStatus.CONFLICT)
                return
            if mapping != (path == "/api/hub/mode1/stop"):
                self._send_json({"ok": False, "error": "请先结束建图并保存" if mapping else "当前没有建图任务"},
                                HTTPStatus.CONFLICT)
                return
            if path.endswith("/start") and ("bridge_dryrun:=false" in procs or HUB.active_mode_hint == "nav_live"):
                self._send_json({"ok": False, "error": "请先停止实车导航并恢复原厂模式"}, HTTPStatus.CONFLICT)
                return

        if path == "/api/hub/mode1/start":
            map_name = str(body.get("map_name") or time.strftime("site_%Y%m%d_%H%M%S")).strip()
            map_name = re.sub(r"\.pcd$", "", map_name)
            if not re.match(r"^[A-Za-z0-9_-][A-Za-z0-9_.-]*$", map_name):
                self._send_json({"ok": False, "error": "地图名仅允许字母、数字、下划线或连字符"})
                return
            if ((GOS_MAPS / (map_name + ".pcd")).exists() or
                    (GOS_DATA / "routes" / (map_name + ".stairwell_zones.json")).exists()):
                self._send_json({"ok": False, "error": "已有同名地图或标定，请换一个名称"}, HTTPStatus.CONFLICT)
                return
            if not session.get("ok") or not session.get("available"):
                self._send_json({"ok":False, "error":session.get("error") or "机载 BIEVR 不完整"}, HTTPStatus.CONFLICT)
                return

            def job():
                logs = []
                HUB.active_mode_hint = "mapping"
                rc0, out0 = run_gos(["stop"], timeout=45)
                logs.append("[GOS stop]\n" + out0)
                if rc0 != 0:
                    return False, out0
                rc1, out1 = nos_planner_set("start")
                logs.append("[NOS restore normal]\n" + out1)
                if rc1 != 0:
                    return False, out1
                result = bievr("start", map_name)
                logs.append(result.get("error") or "BIEVR 录制已启动，等待首帧。")
                return result.get("ok", False), "\n".join(logs)

            ok, msg = HUB.start_job(f"模式 1：开始建图 ({map_name})", job)
            self._send_json({"ok": ok, "message": msg} if ok else {"ok": False, "error": msg})
            return

        if path == "/api/hub/mode1/stop":
            def job():
                if recording:
                    result = bievr("stop", session["id"])
                    HUB.active_mode_hint = "idle"
                    return result.get("ok", False), result.get("error") or "机载任务正在结束录制"
                rc, out = run_gos(["map-stop"], timeout=90)
                HUB.active_mode_hint = "idle"
                return rc == 0, out

            ok, msg = HUB.start_job("模式 1：结束建图并保存校验", job)
            self._send_json({"ok": ok, "message": msg} if ok else {"ok": False, "error": msg})
            return

        if path == "/api/hub/mode2/start":
            pcd = str(body.get("pcd") or "").strip()
            live = body.get("live", False)
            if not isinstance(live, bool) or pcd not in {m["name"] for m in list_maps()}:
                self._send_json({"ok": False, "error": "请选择有效地图和执行模式"}, HTTPStatus.BAD_REQUEST)
                return
            ascent = body.get("ascent", "0.40")
            if ascent not in ("0", "0.40"):
                self._send_json({"ok": False, "error": "请选择有效上楼速度"}, HTTPStatus.BAD_REQUEST)
                return
            args = ["--pcd", pcd, "--gait", "flat", "--port", "8088", "--stair-up-vx", ascent]
            init_pose = str(body.get("init_pose") or "").strip()
            if init_pose:
                try:
                    values = [float(x) for x in init_pose.split(",")]
                    if len(values) != 6 or not all(map(math.isfinite, values)):
                        raise ValueError
                except ValueError:
                    self._send_json({"ok": False, "error": "初始位姿应为 x,y,z,roll,pitch,yaw（米、度）"}, HTTPStatus.BAD_REQUEST)
                    return
                args += ["--init-pose", ",".join(map(str, values))]

            def job():
                logs = []
                if live:
                    mode_rc, mode_msg = run_gos(["nav-check-mode"], timeout=12)
                    if mode_rc:
                        return False, "未确认导航模式，未暂停原厂规划。请先用遥控器切换。\n" + mode_msg
                    rc_n, out_n = nos_planner_set("stop")
                    logs.append("[NOS stop planner.service]\n" + out_n)
                    st = nos_planner_status()
                    if rc_n != 0 or st not in ("inactive", "dead"):
                        return False, f"无法确认 NOS 原厂 planner.service 已停止（当前状态: {st}），已中止实车启动！\n" + "\n".join(logs)
                sub = "nav-live" if live else "nav-dryrun"
                HUB.active_mode_hint = "nav_live" if live else "nav_dryrun"
                try:
                    rc_g, out_g = run_gos([sub, *args], timeout=90)
                except (OSError, subprocess.TimeoutExpired) as exc:
                    rc_g, out_g = 1, f"GOS 启动失败，检查残留进程。{exc}"
                logs.append(f"[GOS {sub}]\n" + out_g)
                if rc_g == 0:
                    for _ in range(20):
                        if check_editor_ready(pcd, live):
                            return True, "\n".join(logs)
                        time.sleep(1)
                    logs.append("编辑器 :8088 未就绪，请检查 step1_nav.log")
                if live:
                    # Never bring up a second command source until GOS has stopped.
                    stopped, output = run_gos(["stop"], timeout=45)
                    logs.append(output)
                    if stopped == 0:
                        restored, output = nos_planner_set("start")
                        logs.append(f"[NOS restore rc={restored}] {output}")
                HUB.active_mode_hint = "idle"
                return False, "\n".join(logs)

            ok, msg = HUB.start_job(f"模式 2：启动{'实车' if live else '空跑'}导航 ({pcd})", job)
            self._send_json({"ok": ok, "message": msg} if ok else {"ok": False, "error": msg})
            return

        if path == "/api/hub/stop_all":
            def job():
                rc0, out0 = run_gos(["stop"], timeout=45)
                if rc0 != 0:
                    return False, out0
                rc1, out1 = nos_planner_set("start")
                HUB.active_mode_hint = "idle"
                return (rc0 == 0 and rc1 == 0), f"[GOS stop]\n{out0}\n[NOS start]\n{out1}"

            ok, msg = HUB.start_job("停止全部任务并恢复原厂模式", job)
            self._send_json({"ok": ok, "message": msg} if ok else {"ok": False, "error": msg})
            return

        if path == "/api/hub/diag":
            kind = str(body.get("kind") or "sensor")
            def job():
                if kind == "chassis":
                    rc, out = run_gos(["check-chassis", "5"], timeout=30)
                    return rc == 0, out
                rc, out = run_gos(["check", "5"], timeout=30)
                return rc == 0, out
            ok, msg = HUB.start_job("底盘状态体检" if kind == "chassis" else "S1 传感器体检", job)
            self._send_json({"ok": ok, "message": msg} if ok else {"ok": False, "error": msg})
            return

        self._send_json({"ok": False, "error": f"Not found: {path}"}, HTTPStatus.NOT_FOUND)


def main():
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    print(f"[M20 Hub] Listening on http://0.0.0.0:{PORT}", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
