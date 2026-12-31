"""Repeatable CPU-only editor timings and inputs for sim_mode3_route.py --with-bridge."""

import argparse
import json
from pathlib import Path
from statistics import median
import sys
import time
import tempfile
import threading
from types import SimpleNamespace
from urllib import request

import numpy as np
import yaml

DEPLOY = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(DEPLOY / "src/planner/plan_manage/scripts"))
import map_route_editor as editor  # noqa: E402


def benchmark():
    points = editor.load_pcd_points(DEPLOY / "data/examples/stairs/sim_switchback.pcd")
    cache = editor.PlanningCache(points)
    cases = {
        "flat": [[-.6,0.,0.], [.6,0.,0.]],
        "up": [[-.6,0.,0.], [-.6,1.6,3.]],
        "down": [[-.6,1.6,3.], [-.6,0.,0.]],
    }
    for name, legs in cases.items():
        times = []
        for _ in range(6):
            started = time.perf_counter()
            res = editor.plan_pct(cache, legs)
            times.append(1000 * (time.perf_counter()-started))
        if not res["ok"]:
            raise ValueError(res["error"])
        veto = editor.execution_route_error(cache, res["waypoints"])
        print(f"{name} first {times[0]:.2f} ms, warm median {median(times[1:]):.2f} ms, "
              f"map check {veto or 'passed'}")


def benchmark_http():
    """Loopback HTTP and actual handler checks, with a fake final ROS publisher."""
    with tempfile.TemporaryDirectory() as directory:
        sent = []
        live = dict(robot_pose=dict(x=0., y=-.48, z=0.), odom_alive=True, bridge_alive=True,
                    planner_subscribers=1, bridge_status=dict(guard_reason="", dryrun=True))
        link = SimpleNamespace(get_live_state=lambda: live,
                               publish_path=lambda pts, **kw: sent.append(pts) or 1,
                               confirm_profile=lambda pts,z,bh: not live["bridge_status"].update(
                                   pct_profile_id=editor.profile_id(pts,z,bh)))
        app = editor.EditorAppState(maps_dir=directory, routes_dir=directory, ros_bridge=link)
        write_fixtures(Path(directory))
        app.load_pcd(str(Path(directory)/"hall.pcd"))
        srv = editor.create_http_server(app, host="127.0.0.1", port=0)
        thread = threading.Thread(target=srv.serve_forever, daemon=True)
        thread.start()

        def post(path, body):
            url = f"http://127.0.0.1:{srv.server_port}/api/{path}"
            with request.urlopen(request.Request(url, json.dumps(body).encode(),
                                                 {"Content-Type": "application/json"}), timeout=3) as response:
                data = json.load(response)
            if not data["ok"]:
                raise ValueError(data["error"])
            return data

        try:
            latencies = []
            for _ in range(11):
                t = time.perf_counter()
                plan = post("plan_pct", dict(points=[[0.,-.48,-.5],[4.,-.48,-.5]]))
                latencies.append((time.perf_counter()-t)*1000)
            t = time.perf_counter()
            post("publish_path", dict(waypoints=plan["waypoints"]))
            submit = 1000*(time.perf_counter()-t)
            assert len(sent) == 1 and len(sent[0]) == len(plan["waypoints"])
            print(f"HTTP goal first {latencies[0]:.2f} ms, warm median {median(latencies[1:]):.2f} ms, "
                  f"publish {submit:.2f} ms, {len(sent[0])} points")
        finally:
            srv.shutdown()
            srv.server_close()
            thread.join()


def write_fixtures(out, roof=None):
    out.mkdir(parents=True, exist_ok=True)
    x, y = np.meshgrid(np.arange(-2, 9, .08), np.arange(-2, 7, .08))
    floor = np.c_[x.ravel(), y.ravel(), np.full(x.size, -.5)]
    x, z = np.meshgrid(np.arange(-2, 9, .06), np.arange(-.5, 1.3, .06))
    walls = [np.c_[x.ravel(), np.full(x.size, a), z.ravel()] for a in (-1.7, 6.5)]
    points = np.vstack([floor, *walls]).astype("<f4")
    if roof is not None:
        beam = floor[(floor[:,0] > .65) & (floor[:,0] < 1.85)].copy()
        beam[:,2] += roof
        points = np.vstack([points,beam]).astype("<f4")
    header = ("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA binary\n")
    (out / "hall.pcd").write_bytes(header.encode() + points.tobytes())
    # Two flights with a switchback and a landing. This is a geometry
    # fixture, not a model of wheel contact or a calibrated stair gait.
    x, y = np.meshgrid(np.arange(-2., 3.6, .075), np.arange(-.9, 2.71, .075))
    k = np.clip(np.floor(x / .30 + .5), 0, 8)
    z = -.5 + .105 * np.where(y < .90, k, 16 - k)
    keep = (x >= 2.4) | (np.abs(y - .90) > .12)
    stairs = np.c_[x[keep], y[keep], z[keep]].astype("<f4")
    (out / "switchback.pcd").write_bytes(header.replace(str(len(points)), str(len(stairs))).encode()
                                          + stairs.tobytes())
    up = [(-1., 0., -.5)] + [(i*.60, 0., -.5 + .21*i) for i in range(5)]
    up += [(2.65, 0., .34), (2.65, .90, .34), (2.65, 1.8, .34)]
    up += [(2.4-i*.6, 1.8, .34+i*.21) for i in range(5)] + [(-1., 1.8, 1.18)]
    cases = {
        "switchback": up,
        "down": up[::-1],
        "pole": [(x, 0., -.5) for x in range(7)],
        "hall": [(x, 0., -.5) for x in range(5)] + [(4., y, -.5) for y in range(1, 5)],
        "straight": [(x, -.48, -.5 - .016*x) for x in range(5)],
    }
    for name, pts in cases.items():
        params = dict(frame_id="world", waypoints=np.array(pts).ravel().tolist())
        payload = {"reference_path_publisher": {"ros__parameters": params}}
        (out / (name + ".yaml")).write_text(yaml.safe_dump(payload))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixtures", type=Path, help="Write lightweight ROS sim fixtures to this directory")
    args = parser.parse_args()
    benchmark()
    benchmark_http()
    if args.fixtures:
        write_fixtures(args.fixtures)
