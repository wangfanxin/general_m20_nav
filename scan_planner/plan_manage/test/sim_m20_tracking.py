"""ROS 2 dry run of the M20 flat tracker on a smooth S bend or a retrace.

Source the desktop workspace first. Use the real controller and velocity
bridge. Never publish a hardware command. Geometry is generated in a tempdir.
"""
import argparse
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace

import numpy as np
import yaml


def fixture(folder, retrace):
    x, y = np.meshgrid(np.arange(-2., 14., .08), np.arange(-2., 2., .08))
    floor = np.c_[x.ravel(), y.ravel(), np.full(x.size, -.5)]
    x, z = np.meshgrid(np.arange(-2., 14., .08), np.arange(-.5, 1., .08))
    walls = [np.c_[x.ravel(), np.full(x.size, w), z.ravel()] for w in (-2., 2.)]
    points = np.vstack([floor, *walls]).astype("<f4")
    header = ("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA binary\n")
    (folder/"hall.pcd").write_bytes(header.encode()+points.tobytes())
    if retrace:
        # The goal is on the outbound leg. Proximity at the start cannot
        # complete the route, and the outgoing heading changes by 180 deg.
        xx = np.r_[np.linspace(1., 5., 17), np.linspace(4.75, 1.5, 14)]
        yy = np.zeros_like(xx)
    else:
        xx = 1.5 + np.arange(41)*.2
        yy = .40*np.sin(2*np.pi*np.arange(41)/30.)
    pts = np.c_[xx, yy, np.full(len(xx), -.5)]
    (folder/"path.yaml").write_text(yaml.safe_dump(
        {"reference_path_publisher": {"ros__parameters":
         {"frame_id": "world", "waypoints": pts.ravel().tolist()}}}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--retrace", action="store_true")
    args = parser.parse_args()
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.setdefault("ROS_DOMAIN_ID", "151")
    from sim_mode3_route import run_ros2_mode3_simulation

    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        fixture(root, args.retrace)
        settings = SimpleNamespace(pcd=str(root/"hall.pcd"), route=str(root/"path.yaml"),
                                   zones_json="", body_height=.50, max_vx=.55, max_vy=.35,
                                   max_vyaw=.55, planning_horizon=2.4, z_up=.10, max_time=48.,
                                   with_bridge=True, clear_door_radius=0.)
        result, history, *_ = run_ros2_mode3_simulation(settings, log_dir=folder)
    if not result["ok"] or not history:
        raise SystemExit(f"Did not reach goal: {result}")
    yaw_tv = float(np.abs(np.diff([p["vyaw"] for p in history])).sum())
    p95 = float(np.quantile([p["err_xy"] for p in history], .95))
    print(json.dumps(dict(xy_p95_m=p95, yaw_rate_variation=yaw_tv,
                          freezes=result["execution_freeze_count"],
                          goal_error=result["final_goal_err_3d_m"])))
    if args.retrace:
        yaw = np.unwrap([p["yaw"] for p in history])
        if max(p["x"] for p in history) < 4.55 or result["progress_pct"] < 95.:
            raise SystemExit("Skipped the turnaround or matched the wrong leg")
        if np.abs(np.diff(yaw)).sum() > 1.5*np.pi:
            raise SystemExit("Extra rotation on the return leg")
    # Coarse regression bounds. The simulation samples history about every
    # 0.2 s. Small scheduling variations should not fail a healthy run.
    if not args.retrace and (p95 > .085 or yaw_tv > 4.):
        raise SystemExit("Excessive lateral error or steering oscillation")


if __name__ == "__main__":
    main()
