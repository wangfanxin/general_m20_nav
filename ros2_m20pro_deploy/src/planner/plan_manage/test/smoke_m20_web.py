"""PC-only smoke test for headless Step 1 with synthetic stationary sensors."""

import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from urllib import error, request

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Int64
from sensor_msgs.msg import PointCloud2, PointField

from benchmark_m20_routes import write_fixtures


def main():
    # Use only a separate local ROS graph. Never inherit the robot's domain or discovery server.
    os.environ.update(ROS_DOMAIN_ID="187", ROS_LOCALHOST_ONLY="1",
                      ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
    for key in ("ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS", "FASTRTPS_DEFAULT_PROFILES_FILE",
                "FASTDDS_DEFAULT_PROFILES_FILE"):
        os.environ.pop(key, None)
    rclpy.init()
    node = rclpy.create_node("test_m20_web")
    if any(n != node.get_name() for n in node.get_node_names()):
        raise RuntimeError("Use an isolated PC with a free domain 187")
    pub = node.create_publisher(Odometry, "/lio/odom", 1)
    cancel = node.create_publisher(Int64, "/m20/cancel_through", 10)
    lidar = node.create_publisher(PointCloud2, "/LIDAR/POINTS", 1)
    commands, frames = [], []
    node.create_subscription(Twist, "/cmd_vel_dryrun", lambda m: commands.append(m.linear.x), 10)
    node.create_subscription(PointCloud2, "/grid_map/occupancy", lambda _: frames.append(time.monotonic()),
                             rclpy.qos.qos_profile_sensor_data)
    pose = Odometry()
    pose.header.frame_id = "world"
    pose.child_frame_id = "base_link"
    pose.pose.pose.orientation.w = 1.0
    cloud = PointCloud2(height=1, width=1, point_step=12, row_step=12,
                        is_dense=True, data=struct.pack("<fff", 0., -1.7, 0.))
    cloud.header.frame_id = "base_link"
    cloud.fields = [PointField(name=c, offset=i*4, datatype=PointField.FLOAT32, count=1)
                    for i, c in enumerate("xyz")]
    low = "--low-roof" in sys.argv
    if low:
        from drdds.msg import MotionInfo
        motion = node.create_publisher(MotionInfo, "/MOTION_INFO", 1)
        info = MotionInfo()
        info.data.motion_state.state = 17
        info.data.gait.gait = 0x3002
        # The overhead return is inside the braking sweep for 0.55 m/s.
        cloud.data = struct.pack("<fff", .73, 0., .20)

    def feed():
        pose.header.stamp = cloud.header.stamp = node.get_clock().now().to_msg()
        if low:
            motion.publish(info)
        pub.publish(pose)
        lidar.publish(cloud)

    node.create_timer(.1, feed)
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]

    def api(endpoint, payload=None):
        data = json.dumps(payload).encode() if payload is not None else None
        req = request.Request(f"http://127.0.0.1:{port}/api/{endpoint}", data,
                              headers={"Content-Type": "application/json"})
        try:
            with request.urlopen(req, timeout=60 if endpoint=="plan_pct" else 6) as response:
                return json.load(response)
        except error.HTTPError as exc:
            raise RuntimeError(exc.read().decode()) from exc

    root = Path(__file__).resolve().parents[4]
    with tempfile.TemporaryDirectory() as temp:
        out = Path(temp)
        write_fixtures(out, roof=.70 if low else None)
        env = os.environ.copy()
        env.pop("M20_CLEARANCE_FILE", None)
        if low:
            config = out / "synthetic.json"
            config.write_text(json.dumps(dict(peak_height_m=.58,peak_above_base_m=.08,
                                              margin_m=.08,verified_walking=True)))
            env["M20_CLEARANCE_FILE"] = str(config)
        args = ["ros2", "launch", "scan_planner", "step1_navigation.launch.py",
                "mode:=real", "enable_rviz:=false", "localization_backend:=external",
                "enable_imu_relay:=false", "bridge_dryrun:=true", f"editor_port:={port}",
                f"pcd_map_file:={out}/hall.pcd", f"routes_dir:={out}",
                "launch-prefix:=python3 scripts/m20_cpu.py"]
        spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        log = out / "step1.log"
        with log.open("w") as stream:
            proc = subprocess.Popen(args, cwd=root, env=env, stdout=stream, stderr=subprocess.STDOUT,
                                    start_new_session=True)
        try:
            spin.start()
            start = time.monotonic()
            while True:
                time.sleep(.15)
                if time.monotonic() - start > 12 or proc.poll() is not None:
                    raise RuntimeError("Web or ROS startup failed")
                try:
                    live = api("state")["live"]
                except error.URLError:
                    continue
                status = live.get("bridge_status") or {}
                if (live["planner_subscribers"] and live["odom_alive"] and
                        status.get("dryrun") is True and status.get("guard_reason") == ""):
                    break
            # The ascent option must survive the real launch chain while
            # this flat corridor retains its ordinary speed limit.
            assert status["stair_up_vx"] == .40 and status["limits"][0] == .55, status
            assert not status["stair_confirmed"] and not status["stair_flights"], status
            if node.count_publishers("/NAV_CMD") or node.count_publishers("/GAIT"):
                raise RuntimeError("Unexpected live publisher")
            preview = api("pointcloud_3d?solid=1")
            assert preview["ok"] and 0 < len(preview["cells"]) <= 3 * 60000
            assert preview["size"] >= .14
            outlined = api("floor_preview?floor=floor_1")
            assert outlined["ok"] and outlined["ground"] and outlined["walls"], outlined
            assert not api("floor_preview?floor=removed")["ok"]
            plan = api("plan_pct", {"points": [[0, 0, -.5], [3, 0, -.5]]})
            assert plan["ok"], plan
            if low:
                stats = plan["validation"]["stats"]
                assert stats["required_height_m"] == .66 and stats["roof_min_m"] == .70, stats
            diag = out / "plan-check.log"
            with diag.open("w") as log_file:
                check = subprocess.Popen([sys.executable, "src/planner/plan_manage/scripts/m20_field_diag.py",
                                          "--mode", "plan", "--duration", "7.0", "--require-bspline"],
                                         cwd=root, stdout=log_file, stderr=subprocess.STDOUT)
            # The reader itself must see the publisher. A third node's graph
            # can list both endpoints before they have discovered one another.
            try:
                deadline = time.monotonic() + 6.
                while time.monotonic() < deadline and check.poll() is None:
                    if "[SPLINE_LISTENER]" in diag.read_text():
                        break
                    time.sleep(.05)
                else:
                    raise RuntimeError(f"Diagnostic did not match spline: {diag.read_text()}")
                sent = api("publish_path", {"waypoints": plan["waypoints"]})
                assert sent["ok"] and sent["subscribers"], sent
                # No HTTP client remains connected. Check new commands through ROS
                # after the browser has been absent for several command timeouts.
                time.sleep(1.5)
                mark = len(commands)
                time.sleep(1.)
                assert max(commands[mark:], default=0.) > 0., "No dryrun progress with client absent"
                check.wait(timeout=9.)
            finally:
                if check.poll() is None:
                    check.terminate()
                    check.wait(timeout=3.)
            report = diag.read_text()
            assert check.returncode == 0 and "PASSED" in report, report
            live = api("state")["live"]
            assert live["bspline_pts"] and max(commands, default=0.) > 0, live
            if low:
                assert max(commands) > .40, "Ceiling still blocks the braking sweep"
                print("Simulated 70 cm ceiling with 66 cm walking envelope passed")
            assert len(frames) >= 5, frames
            hz = (len(frames) - 1) / (frames[-1] - frames[0])
            assert 2.5 < hz < 5.5, hz
            assert api("estop", {"active": True})["ok"]
            time.sleep(.75)
            assert max(map(abs, commands[-3:])) == 0 and api("state")["live"]["bridge_status"]["editor_estop"]
            cancel.publish(Int64(data=node.get_clock().now().nanoseconds))
            deadline = time.monotonic()+3.
            while api("state")["live"]["route_status"] != "CONTROL_LOST":
                assert time.monotonic() < deadline, "SCAN did not cancel active route"
                time.sleep(.1)
            print("SCAN accepted cancellation and reported CONTROL_LOST")
            print(f"Web -> Mode 3 -> dryrun OK, plan={plan['planning_ms']} ms, "
                  f"max vx={max(commands):.3f}, visualization={hz:.2f} Hz, "
                  "floor outlines, solid preview, client-free progress and E-stop confirmed")
        except Exception:
            print(log.read_text()[-2400:], file=sys.stderr)
            raise
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=8.)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
            rclpy.shutdown()
            spin.join(timeout=2.)
            node.destroy_node()


if __name__ == "__main__":
    main()
