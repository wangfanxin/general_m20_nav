"""Run the SSH command path with a stubbed container. Never contact a robot."""
import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]


def test_standby_launch_and_stop(tmp_path):
    functions = (ROOT/"deploy/gos/m20_gos.sh").read_text().split('SUBCMD="', 1)[0]
    stubs = """
require_mapping_idle() { :; }
ensure_imu_relay() { echo relay; }
run_in_container() { echo "$1"; }
cmd_nav --pcd my_map.pcd --gait basic --port 8088
"""
    output = subprocess.check_output(["bash"], input=functions+stubs, text=True,
                                     env=dict(os.environ, M20_WS_HOST_DIR=str(tmp_path)))
    assert output.index("start_localizer.py --verify") < output.index("Sending graceful SIGINT") < output.index("nohup ros2 launch")
    assert "M20_CHASSIS_STANDBY=1" in output
    assert "navigation.launch.py pcd_map_file:=/ws/data/maps/my_map.pcd" in output
    assert "deploy/gos/m20_cpu.py" in output
    assert "reference_path_file" not in output


def test_basic_launch_files():
    for name in ("deploy/desktop/console.sh", "deploy/desktop/install.sh", "deploy/gos/m20_gos.sh",
                 "deploy/gos/build.sh", "deploy/gos/apply.sh", "slam/build.sh", "slam/gos.sh",
                 "pct/preprocess/build_gos.sh", "pct/preprocess/build_planner.sh"):
        subprocess.run(["bash", "-n", str(ROOT/name)], check=True)
