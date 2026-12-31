"""Exercise the real hub handlers on loopback with no robot, Docker or SSH."""
import io
import json
import subprocess
import threading
from urllib import request, error

import pytest
import m20_web_supervisor as hub


@pytest.fixture
def console(tmp_path, monkeypatch):
    maps = tmp_path / "maps"
    maps.mkdir()
    (maps / "site.pcd").touch()
    monkeypatch.setattr(hub, "GOS_DATA", tmp_path)
    monkeypatch.setattr(hub, "GOS_MAPS", maps)
    monkeypatch.setattr(hub, "HUB", hub.HubState())
    monkeypatch.setattr(hub, "get_container_procs", lambda: [])
    calls = []

    def job(desc, fn):
        ok, output = fn()
        return ok, output

    def gos(args, **kwargs):
        calls.append(args)
        return 0, "ok"

    monkeypatch.setattr(hub.HUB, "start_job", job)
    monkeypatch.setattr(hub, "run_gos", gos)
    monkeypatch.setattr(hub, "nos_planner_set", lambda op: gos(["nos", op]))
    monkeypatch.setattr(hub, "nos_planner_status", lambda: "inactive")
    monkeypatch.setattr(hub, "check_editor_ready", lambda pcd, live: pcd == "site.pcd")
    server = hub.ThreadingHTTPServer(("127.0.0.1", 0), hub.Handler)
    thread = threading.Thread(target=server.serve_forever, args=(.01,), daemon=True)
    thread.start()

    def post(path, **data):
        url = f"http://127.0.0.1:{server.server_port}/api/hub/{path}"
        try:
            with request.urlopen(url, json.dumps(data).encode(), timeout=3) as resp:
                return resp.status, json.load(resp)["ok"]
        except error.HTTPError as exc:
            return exc.code, json.load(exc)["ok"]

    try:
        yield post, calls
    finally:
        server.shutdown()
        server.server_close()
        thread.join(2.)


def test_shared_bievr_job_and_rebuild_interlock(console, monkeypatch):
    post, calls = console
    current = dict(ok=True, phase="idle", available=True, id="job")
    def recorder(*args):
        if args!=("status",):
            calls.append(args)
        return current
    monkeypatch.setattr(hub,"bievr",recorder)
    assert post("mode1/start",map_name="new") == (200,True)
    assert calls[-1]==("start","new")
    current.update(phase="recording")
    assert post("mode2/start",pcd="site.pcd")== (409,False)
    assert post("mode1/stop")== (200,True)
    assert calls[-1]==("stop","job")
    current.update(phase="rebuilding")
    assert post("mode2/start",pcd="site.pcd",live=True)==(409,False)
    assert post("mode1/start",map_name="other")== (409,False)
    assert calls[-1]==("stop","job")


def test_default_preview_and_explicit_pose(console):
    post, calls = console
    assert post("mode2/start", pcd="site.pcd") == (200, True)
    assert calls == [["nav-dryrun", "--pcd", "site.pcd", "--gait", "flat", "--port", "8088", "--stair-up-vx", "0.40"]]
    assert post("mode2/start", pcd="site.pcd", live=True, init_pose="1,2,3,0,0,-90") == (200, True)
    assert calls[1:3] == [["nav-check-mode"],["nos", "stop"]]
    assert calls[3][0] == "nav-live" and calls[3][-1] == "1.0,2.0,3.0,0.0,0.0,-90.0"
    assert post("mode2/start", pcd="site.pcd") == (409, False)


def test_invalid_and_removed_actions_do_not_switch_modes(console, monkeypatch):
    post, calls = console
    assert post("mode1/start", map_name="site") == (409, False)
    assert post("mode1/stop") == (409, False)
    assert post("mode2/start", pcd="old.pcd") == (400, False)
    assert post("mode2/start", pcd="site.pcd", live="false") == (400, False)
    assert post("mode2/start", pcd="site.pcd", ascent="0.70") == (400, False)
    assert post("mode2/start", pcd="site.pcd", init_pose="0,0,nan,0,0,0") == (400, False)
    for path in ("fire/start", "charge/start"):
        assert post(path) == (404, False)
    monkeypatch.setattr(hub, "get_container_procs", lambda: ["super_lio_node"])
    assert post("mode2/start", pcd="site.pcd") == (409, False)
    assert not calls
    assert post("mode1/stop") == (200, True)
    assert calls == [["map-stop"]]


def test_manual_mode_does_not_stop_factory_planner(console,monkeypatch):
    post,calls = console
    monkeypatch.setattr(hub, "run_gos", lambda args,timeout: (1,"manual_override"))
    assert not post("mode2/start", pcd="site.pcd", live=True)[1]
    assert not calls


def test_two_planners_never_started_together(console, monkeypatch):
    post, calls = console
    monkeypatch.setattr(hub, "nos_planner_status", lambda: "active")
    assert not post("mode2/start", pcd="site.pcd", live=True)[1]
    assert calls == [["nav-check-mode"],["nos", "stop"]]
    monkeypatch.setattr(hub, "run_gos", lambda *args, **kwargs: (1, "failed"))
    assert not post("stop_all")[1]
    assert calls == [["nav-check-mode"],["nos", "stop"]]


def test_editor_matches_profile_map_and_actual_bridge(monkeypatch):
    state = dict(profile="mapping-nav", online=True, pcd_name="site.pcd",
                 live=dict(bridge_alive=True, bridge_status=dict(dryrun=True)))
    monkeypatch.setattr(request, "urlopen", lambda *a, **kw: io.BytesIO(json.dumps(state).encode()))
    assert not hub.check_editor_ready("site.pcd", False)  # stale editor
    state["pct_strategy"] = "wide"
    assert hub.check_editor_ready("site.pcd", False)
    assert not hub.check_editor_ready("site.pcd", True)
    assert not hub.check_editor_ready("old.pcd", False)
    state.pop("profile")
    assert not hub.check_editor_ready()


@pytest.mark.parametrize("stop_rc", [0, 1])
def test_nav_timeout_only_restores_nos_after_confirmed_stop(console, monkeypatch, stop_rc):
    post, calls = console

    def timed_out(args, timeout):
        calls.append(args)
        if args[0] == "nav-check-mode":
            return 0, "ok"
        if args[0] == "nav-live":
            raise subprocess.TimeoutExpired(args, timeout)
        return stop_rc, "stopping"

    monkeypatch.setattr(hub, "run_gos", timed_out)
    assert not post("mode2/start", pcd="site.pcd", live=True)[1]
    assert calls[:2] == [["nav-check-mode"],["nos", "stop"]] and calls[2][0] == "nav-live"
    assert calls[3:] == ([["stop"]] if stop_rc else [["stop"], ["nos", "start"]])
