"""Host-independent CPU plan tests plus a real Linux exec/affinity check."""

import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

import m20_cpu as policy


def test_diagnostics_current_cpu_and_filtered_logs(tmp_path,monkeypatch):
    reads=iter([{(12,"bievr_localize",3):10},{(12,"bievr_localize",3):15}])
    times=iter([20.,20.5])
    monkeypatch.setattr(policy,'snapshot',lambda:next(reads))
    monkeypatch.setattr(policy.time,'sleep',lambda s:None)
    monkeypatch.setattr(policy.time,'monotonic',lambda:next(times))
    monkeypatch.setattr(policy.os,'sysconf',lambda k:100)
    (tmp_path/'step1_nav.log').write_text('ddsi_udp_conn_write failed\nGET /api/live\nmap ready\n')
    d=policy.diagnostics(tmp_path)
    assert d['processes']==[dict(pid=12,name="bievr_localize",cpu=10)]
    assert d['logs']=={'step1_nav.log':['map ready']}


def test_standard_mask():
    for name in ("start_localizer.py", "bievr_localize"):
        assert policy.ROLES[policy.program(["python3", "/ws/" + name])] == "lio"
    assert policy.pools(set(range(8)), "split")["lio"] == {4, 5}
    plan = policy.pools({4, 5, 6, 7}, "split")
    assert plan == dict(lio={4, 5}, planner={6}, control={7},
                        aux={4, 5, 6}, sense={4, 5, 6})
    assert policy.program(["/usr/bin/python3", "/src/map_route_editor.py"]) == "map_route_editor.py"
    assert policy.program(["/opt/ros/bin/ros2", "bag", "record"]) == "ros2 bag record"
    assert policy.program(["bash", "-c", "ros2 bag record"]) not in policy.ROLES


def test_restricted_and_non_contiguous_masks():
    for mask in ({2, 4}, {1, 2, 5, 6}, set(range(8))):
        for mode in ("split", "shared", "off"):
            plan = policy.pools(mask, mode)
            assert all(cpus and cpus <= mask for cpus in plan.values())
            if mode != "split" or len(mask) < 4:
                assert all(cpus == mask for cpus in plan.values())
            else:
                assert all(cpus.isdisjoint(plan["control"]) for role, cpus in plan.items()
                           if role != "control")
    assert policy.pools(set(range(8)), "split")["aux"] == {0, 1, 2, 3}
    with pytest.raises(ValueError):
        policy.pools({4, 5, 6, 7}, "typo")


@pytest.mark.skipif(not hasattr(os, "sched_getaffinity"), reason="Linux only")
@pytest.mark.parametrize("mode", ["split", "shared", "off"])
def test_exec_inherits_affinity_and_thread_limit(tmp_path, mode):
    probe = tmp_path / "m20_imu_relay.py"
    probe.write_text("import os, json, threading\n"
                     "def probe(): print(json.dumps([sorted(os.sched_getaffinity(0)), "
                     "os.getenv('OPENBLAS_NUM_THREADS')]))\n"
                     "threading.Thread(target=probe).start()\n")
    output = subprocess.check_output(
        [sys.executable, policy.__file__, sys.executable, str(probe)],
        env=dict(os.environ, M20_CPU_PROFILE=mode, OPENBLAS_NUM_THREADS="3"), text=True)
    mask, limit = json.loads(output.splitlines()[-1])
    assert mask == sorted(policy.pools(os.sched_getaffinity(0), mode)["control"])
    assert limit == ("3" if mode == "off" else "1")


def test_standby_requires_explicit_map():
    script = Path(__file__).with_name("m20_gos.sh")
    # No ROS startup or Docker access is permitted by this test.
    functions = script.read_text().split('SUBCMD="', 1)[0]
    stubs = """
ensure_container() { exit 9; }
run_in_container() { exit 9; }
cmd_nav
"""
    result = subprocess.run(["bash"], input=functions + stubs, capture_output=True, text=True)
    assert result.returncode == 2 and "explicit field map" in result.stderr


@pytest.mark.parametrize("mode", ["split", "shared", "off"])
def test_editor_only_borrows_planner_from_inherited_mask(tmp_path, mode):
    probe = tmp_path / "map_route_editor.py"
    probe.write_text("import os\nprint(os.getenv('M20_IDLE_PLAN_CPU', '-'))\n")
    out = subprocess.check_output(
        [sys.executable, policy.__file__, sys.executable, str(probe)], text=True,
        env=dict(os.environ, M20_CPU_PROFILE=mode, M20_IDLE_PLAN_CPU="999"))
    allowed = os.sched_getaffinity(0)
    expected = str(sorted(allowed)[-2]) if mode == "split" and len(allowed)>=8 else "-"
    assert out.splitlines()[-1] == expected
