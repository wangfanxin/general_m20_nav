"""Unit tests for Lynx M20 Pro Mode 3 navigation pipeline utilities.

Covers:
  - twist_to_nav_cmd_bridge.py: gait deadzones, deadzone lifting/clamping, rate limit, MotionInfo parsing
  - route_recorder.py: float formatting, body_height subtraction, flat-Z lock, YAML generation & reversal
  - validate_route.py: valid routes, schema/frame/NaN/duplicate checks, slope & elevation reversal warnings
  - odom_to_tf.py: world -> base_link TF construction, quaternion normalization, invalid input rejection
  - save_map.py: step0_mapping.yaml validation threshold loading
"""

import importlib.util
import math
import json
import threading
from urllib import request, error

import numpy as np
import os
import types

import pytest
import yaml


PLAN_MANAGE_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SCRIPTS_DIR = os.path.join(PLAN_MANAGE_DIR, "scripts")
CONFIG_DIR = os.path.join(PLAN_MANAGE_DIR, "config")


def _load_module(name, filename):
    path = os.path.join(SCRIPTS_DIR, filename)
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


BRIDGE = _load_module("twist_to_nav_cmd_bridge", "twist_to_nav_cmd_bridge.py")
RECORDER = _load_module("route_recorder", "route_recorder.py")
VALIDATOR = _load_module("validate_route", "validate_route.py")
ODOM_TF = _load_module("odom_to_tf", "odom_to_tf.py")
SAVE_MAP = _load_module("save_map", "save_map.py")
REF_PUB = _load_module("reference_path_publisher", "reference_path_publisher.py")
IMU_RELAY = _load_module("m20_imu_relay", "m20_imu_relay.py")
STAIR_PLANNER = _load_module("stairwell_planner", "stairwell_planner.py")
MAP_EDITOR = _load_module("map_route_editor", "map_route_editor.py")
FIELD_DIAG = _load_module("m20_field_diag", "m20_field_diag.py")


# ------------------------------------------------------------------------------
# twist_to_nav_cmd_bridge tests
# ------------------------------------------------------------------------------
def test_select_gait_deadzones_official_m20_values():
    assert BRIDGE.select_gait_deadzones(BRIDGE.GAIT_AGILE_FLAT) == (0.15, 0.25, 0.35)
    assert BRIDGE.select_gait_deadzones(BRIDGE.GAIT_AGILE_STAIR) == (0.15, 0.30, 0.40)
    assert BRIDGE.select_gait_deadzones(None, default_gait="flat") == (0.15, 0.25, 0.35)
    assert BRIDGE.select_gait_deadzones(None, default_gait="stair") == (0.15, 0.30, 0.40)


def test_apply_deadzone_lift_zero_clamp_and_nan():
    # Below stop_epsilon -> 0.0
    assert BRIDGE.apply_deadzone(0.02, 0.15, 0.03, 0.45, mode="lift") == 0.0
    assert BRIDGE.apply_deadzone(-0.02, 0.15, 0.03, 0.45, mode="lift") == 0.0
    # Inside deadzone -> lifted to deadzone with sign preserved
    assert BRIDGE.apply_deadzone(0.08, 0.15, 0.03, 0.45, mode="lift") == pytest.approx(0.15)
    assert BRIDGE.apply_deadzone(-0.08, 0.30, 0.03, 0.35, mode="lift") == pytest.approx(-0.30)
    # Zero mode suppresses sub-deadzone commands
    assert BRIDGE.apply_deadzone(0.08, 0.15, 0.03, 0.45, mode="zero") == 0.0
    # Clamping above max_abs
    assert BRIDGE.apply_deadzone(1.20, 0.15, 0.03, 0.45, mode="lift") == pytest.approx(0.45)
    assert BRIDGE.apply_deadzone(-1.20, 0.40, 0.05, 0.65, mode="lift") == pytest.approx(-0.65)
    # NaN / Inf safety
    assert BRIDGE.apply_deadzone(float("nan"), 0.15, 0.03, 0.45) == 0.0
    assert BRIDGE.apply_deadzone(float("inf"), 0.15, 0.03, 0.45) == 0.0


def test_apply_rate_limit():
    assert BRIDGE.apply_rate_limit(0.0, 0.45, 1.0, 0.1) == pytest.approx(0.10)
    assert BRIDGE.apply_rate_limit(0.40, 0.45, 1.0, 0.1) == pytest.approx(0.45)
    assert BRIDGE.apply_rate_limit(0.20, -0.30, 1.0, 0.1) == pytest.approx(0.10)
    assert BRIDGE.apply_rate_limit(0.20, float("nan"), 1.0, 0.1) == 0.0


def test_extract_motion_info_state_gait():
    msg = types.SimpleNamespace(
        data=types.SimpleNamespace(
            motion_state=types.SimpleNamespace(state=17),
            gait=types.SimpleNamespace(gait=0x3003),
        )
    )
    assert BRIDGE._extract_motion_info_state_gait(msg) == (17, 0x3003)

    flat_msg = types.SimpleNamespace(
        data=types.SimpleNamespace(state=2, gait=0x3002)
    )
    assert BRIDGE._extract_motion_info_state_gait(flat_msg) == (2, 0x3002)


# ------------------------------------------------------------------------------
# route_recorder tests
# ------------------------------------------------------------------------------
def test_route_recorder_body_height_and_float_yaml_roundtrip(tmp_path):
    # Integer values must still contain a decimal point so ROS 2 parses DOUBLE_ARRAY
    assert RECORDER.format_float(0.0) == "0.0"
    assert RECORDER.format_float(-0.0) == "0.0"
    assert RECORDER.format_float(3.0) == "3.0"
    assert RECORDER.format_float(1.25) == "1.25"

    p1 = RECORDER.body_pose_to_ground_point(0.0, 0.0, 0.45, body_height=0.45)
    p2 = RECORDER.body_pose_to_ground_point(2.0, 0.0, 0.47, body_height=0.45, flat_z=0.0)
    p3 = RECORDER.body_pose_to_ground_point(4.0, 0.0, 1.35, body_height=0.45)
    assert p1 == pytest.approx((0.0, 0.0, 0.0))
    assert p2 == pytest.approx((2.0, 0.0, 0.0))
    assert p3 == pytest.approx((4.0, 0.0, 0.90))
    assert RECORDER.body_pose_to_ground_point(float("nan"), 0.0, 0.45, 0.45) is None

    yaml_text = RECORDER.build_reference_path_yaml([p1, p2, p3], frame_id="world", body_height=0.45)
    parsed = yaml.safe_load(yaml_text)
    raw_wps = parsed["reference_path_publisher"]["ros__parameters"]["waypoints"]
    assert all(isinstance(v, float) for v in raw_wps)
    parsed_pts = REF_PUB.parse_waypoints(raw_wps)
    assert len(parsed_pts) == 3
    for got, exp in zip(parsed_pts, [p1, p2, p3]):
        assert got == pytest.approx(exp, abs=1e-4)

    fwd_path = tmp_path / "route_1f_2f.yaml"
    rev_path = tmp_path / "route_2f_1f.yaml"
    RECORDER.atomic_write(str(fwd_path), yaml_text)
    count = RECORDER.reverse_route_file(str(fwd_path), str(rev_path))
    assert count == 3

    rev_parsed = yaml.safe_load(rev_path.read_text(encoding="utf-8"))
    rev_wps = rev_parsed["reference_path_publisher"]["ros__parameters"]["waypoints"]
    assert all(isinstance(v, float) for v in rev_wps)
    rev_pts = REF_PUB.parse_waypoints(rev_wps)
    assert len(rev_pts) == 3
    for got, exp in zip(rev_pts, [p3, p2, p1]):
        assert got == pytest.approx(exp, abs=1e-4)


# ------------------------------------------------------------------------------
# validate_route tests
# ------------------------------------------------------------------------------
def test_validate_route_accepts_shipped_configs():
    for fname in ("reference_path.map.yaml", "route_1f_2f.example.yaml"):
        passed, errors, _warnings, stats = VALIDATOR.validate_route(
            os.path.join(CONFIG_DIR, fname), expected_frame="world"
        )
        assert passed, f"{fname} failed: {errors}"
        assert stats["num_points"] >= 2


def test_validate_route_detects_errors_and_warnings(tmp_path):
    bad_frame = tmp_path / "bad_frame.yaml"
    bad_frame.write_text(
        RECORDER.build_reference_path_yaml([(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)], frame_id="map"),
        encoding="utf-8",
    )
    passed, errors, _, _ = VALIDATOR.validate_route(str(bad_frame), expected_frame="world")
    assert not passed
    assert any("frame_id" in e for e in errors)

    dup_route = tmp_path / "dup.yaml"
    dup_route.write_text(
        RECORDER.build_reference_path_yaml([(0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]),
        encoding="utf-8",
    )
    passed, errors, _, _ = VALIDATOR.validate_route(str(dup_route), expected_frame="world")
    assert not passed
    assert any("Duplicate" in e for e in errors)

    steep_rev = tmp_path / "steep_rev.yaml"
    steep_rev.write_text(
        RECORDER.build_reference_path_yaml(
            [(0.0, 0.0, 0.0), (0.5, 0.0, 0.6), (1.5, 0.0, 0.4), (3.0, 0.0, 1.2)]
        ),
        encoding="utf-8",
    )
    passed, errors, warnings, stats = VALIDATOR.validate_route(str(steep_rev), expected_frame="world")
    assert passed and not errors
    assert stats["z_reversals"] == 1
    assert any("slope" in w for w in warnings)
    assert any("reverses elevation" in w for w in warnings)


# ------------------------------------------------------------------------------
# odom_to_tf tests
# ------------------------------------------------------------------------------
def test_build_tf_from_odom_normalizes_and_rejects_invalid():
    from nav_msgs.msg import Odometry

    odom = Odometry()
    odom.header.frame_id = "world"
    odom.pose.pose.position.x = 1.2
    odom.pose.pose.position.y = -0.4
    odom.pose.pose.position.z = 0.45
    odom.pose.pose.orientation.z = 0.0
    odom.pose.pose.orientation.w = 2.0  # unnormalized

    tf_msg = ODOM_TF.build_tf_from_odom(odom, "world", "base_link")
    assert tf_msg is not None
    assert tf_msg.header.frame_id == "world"
    assert tf_msg.child_frame_id == "base_link"
    assert tf_msg.transform.translation.x == pytest.approx(1.2)
    assert tf_msg.transform.translation.z == pytest.approx(0.45)
    assert tf_msg.transform.rotation.w == pytest.approx(1.0)

    # Zero quaternion rejected
    odom.pose.pose.orientation.w = 0.0
    assert ODOM_TF.build_tf_from_odom(odom, "world", "base_link") is None

    # NaN position rejected
    odom.pose.pose.orientation.w = 1.0
    odom.pose.pose.position.x = math.nan
    assert ODOM_TF.build_tf_from_odom(odom, "world", "base_link") is None


# ------------------------------------------------------------------------------
# save_map config loading test
# ------------------------------------------------------------------------------
def test_save_map_loads_step0_yaml_thresholds():
    defaults = SAVE_MAP.load_step0_validation_defaults(
        os.path.join(CONFIG_DIR, "step0_mapping.yaml")
    )
    assert defaults["min_points"] == 5000
    assert defaults["min_z_span"] == pytest.approx(1.0)
    assert defaults["max_nan_ratio"] == pytest.approx(0.05)
    assert defaults["default_pcd"].endswith("building_1f_2f.pcd")


# ------------------------------------------------------------------------------
# GOS cross-version DDS relay & real-robot config tests
# ------------------------------------------------------------------------------
def test_m20_imu_relay_qos_helpers():
    from rclpy.qos import ReliabilityPolicy

    assert IMU_RELAY.normalize_reliability("best_effort") == "best_effort"
    assert IMU_RELAY.normalize_reliability("BE") == "best_effort"
    assert IMU_RELAY.normalize_reliability("reliable") == "reliable"
    with pytest.raises(ValueError):
        IMU_RELAY.normalize_reliability("unknown")

    assert IMU_RELAY.clamp_queue_depth(200) == 200
    assert IMU_RELAY.clamp_queue_depth(5000) == 2000
    with pytest.raises(ValueError):
        IMU_RELAY.clamp_queue_depth(0)

    qos_be = IMU_RELAY.build_qos_profile(depth=200, reliability="best_effort")
    assert qos_be.depth == 200
    assert qos_be.reliability == ReliabilityPolicy.BEST_EFFORT

    qos_rel = IMU_RELAY.build_qos_profile(depth=50, reliability="reliable")
    assert qos_rel.depth == 50
    assert qos_rel.reliability == ReliabilityPolicy.RELIABLE


def test_gos_onboard_dds_and_mapping_configs():
    import xml.etree.ElementTree as ET

    repo_root = os.path.abspath(os.path.join(PLAN_MANAGE_DIR, "..", "..", ".."))
    dds_xml = os.path.join(repo_root, "docker", "cyclonedds_m20.xml")
    assert os.path.isfile(dds_xml)
    tree = ET.parse(dds_xml)
    root = tree.getroot()
    assert root.tag.endswith("CycloneDDS")
    xml_text = open(dds_xml, "r", encoding="utf-8").read()
    assert "10.21.31.104" in xml_text
    assert "8MB" in xml_text

    gos_ctl = os.path.join(repo_root, "scripts", "m20_gos.sh")
    assert os.path.isfile(gos_ctl)

    m20_map_yaml = os.path.join(
        repo_root, "src", "localization", "super_lio", "config", "m20_mapping.yaml"
    )
    map_cfg = yaml.safe_load(open(m20_map_yaml, "r", encoding="utf-8"))
    assert map_cfg["/**"]["ros__parameters"]["lio.map.ds_size"] == pytest.approx(0.10)

    step0_cfg = yaml.safe_load(open(os.path.join(CONFIG_DIR, "step0_mapping.yaml"), "r", encoding="utf-8"))
    s0 = step0_cfg["step0_mapping"]
    assert s0["real_enable_imu_relay"] is True
    assert s0["real_topics"]["raw_imu"] == "/IMU"
    assert s0["real_topics"]["imu"] == "/m20/imu"
    assert s0["real_topics"]["slam_odom"] == "/lio/odom"
    assert s0["output"]["bag_mode"] == "lite"

    m20_reloc_yaml = os.path.join(
        repo_root, "src", "localization", "super_lio", "config", "m20_relocation.yaml"
    )
    reloc_cfg = yaml.safe_load(open(m20_reloc_yaml, "r", encoding="utf-8"))["/**"]["ros__parameters"]
    assert reloc_cfg["lio.ros.max_lidar_buffer"] == 2
    assert reloc_cfg["lio.hash_map.vox_resolution"] == pytest.approx(0.30)
    assert reloc_cfg["lio.output.map"] is False

    step1_cfg = yaml.safe_load(open(os.path.join(CONFIG_DIR, "step1_navigation.yaml"), "r", encoding="utf-8"))
    s1_real = step1_cfg["step1_navigation"]["real_robot"]
    assert s1_real["enable_imu_relay"] is True
    assert s1_real["bridge_rmw"] == "rmw_fastrtps_cpp"
    assert s1_real["topics"]["imu"] == "/m20/imu"
    assert s1_real["default_gait"] == "basic"
    assert s1_real["auto_set_gait"] is True
    assert s1_real["enable_map_editor"] is True
    assert s1_real["body_height"] == pytest.approx(0.50)
    assert s1_real["safety_limits"]["max_vx"] == pytest.approx(0.55)
    assert s1_real["safety_limits"]["max_vy"] == pytest.approx(0.35)
    assert s1_real["safety_limits"]["max_vyaw"] == pytest.approx(0.55)
    assert s1_real["safety_limits"]["heading_error_threshold"] == pytest.approx(0.35)
    assert s1_real["safety_limits"]["allow_reverse"] is False
    assert s1_real["safety_limits"]["max_vx_reverse"] == pytest.approx(0.50)

    bridge_cfg = yaml.safe_load(
        open(os.path.join(CONFIG_DIR, "nav_cmd_bridge.yaml"), "r", encoding="utf-8")
    )["twist_to_nav_cmd_bridge"]["ros__parameters"]
    assert bridge_cfg["default_gait"] == "basic"
    assert bridge_cfg["target_gait"] == "basic"
    assert bridge_cfg["zone_adaptive_mode"] is True
    assert bridge_cfg["auto_set_gait"] is True
    assert bridge_cfg["max_vx"] == pytest.approx(0.55)
    assert bridge_cfg["max_vy"] == pytest.approx(0.35)
    assert bridge_cfg["max_vyaw"] == pytest.approx(0.55)
    assert bridge_cfg["stair_max_vx"] == pytest.approx(0.15)
    assert bridge_cfg["stop_epsilon_y"] >= 0.22
    assert bridge_cfg["stop_epsilon_yaw"] >= 0.20
    assert bridge_cfg["odom_max_jump_m"] <= 0.50
    assert bridge_cfg["odom_max_stamp_lag_sec"] <= 1.0

    planner_m20_cfg = yaml.safe_load(
        open(os.path.join(CONFIG_DIR, "planner_m20.yaml"), "r", encoding="utf-8")
    )["scan_planner_node"]["ros__parameters"]
    assert planner_m20_cfg["manager.max_vel"] == pytest.approx(0.55)
    assert planner_m20_cfg["fsm.flat_follow_odom_z"] is False
    assert planner_m20_cfg["optimization.max_vel"] == pytest.approx(0.55)
    assert planner_m20_cfg["fsm.thresh_replan"] <= 0.50
    assert planner_m20_cfg["grid_map.sliding_map_size_x"] <= 6.5
    assert planner_m20_cfg["grid_map.p_hit"] >= 0.85
    assert planner_m20_cfg["grid_map.hit_memory_sec"] == 1.0
    assert bridge_cfg["side_memory_sec"] == 4.0
    assert bridge_cfg["isolated_hold_sec"] == .8
    assert planner_m20_cfg["grid_map.fading_time_sec"] == 4.0
    speed = math.hypot(bridge_cfg["max_vx"], bridge_cfg["max_vy"])
    reach = math.hypot(.49, .33) + speed * (
        bridge_cfg["reaction_sec"] + bridge_cfg["cloud_timeout_sec"]
        + max(speed / (2 * bridge_cfg["brake_decel"]), bridge_cfg["max_vyaw"] / 2))
    assert planner_m20_cfg["grid_map.fading_keep_radius"] >= reach
    assert planner_m20_cfg["fsm.collision_replan_sec"] == 3.2
    assert planner_m20_cfg["fsm.emergency_time"] == 1.0

    def logit(key):
        prob = planner_m20_cfg["grid_map.p_" + key]
        return math.log(prob / (1 - prob))
    hit = logit("min") + logit("hit")
    assert hit + logit("miss") > logit("occ") > hit + 2 * logit("miss")
    assert logit("max") + 2 * logit("miss") > logit("occ") > logit("max") + 3 * logit("miss")
    assert bridge_cfg["publish_rate_hz"] == 10.0
    assert planner_m20_cfg["grid_map.p_max"] <= 0.94

    cloud_filter_cfg = yaml.safe_load(
        open(os.path.join(CONFIG_DIR, "m20_cloud_filter.yaml"), "r", encoding="utf-8")
    )["base_link_cloud_filter"]["ros__parameters"]
    assert 0.0 < cloud_filter_cfg["voxel_leaf_size"] <= 0.08
    assert cloud_filter_cfg["far_ray_clamp_range"] > 5.0
    assert cloud_filter_cfg["pub_queue_depth"] <= 3

    import inspect
    occ_default = inspect.signature(MAP_EDITOR.Ros2EditorBridge.__init__).parameters["occ_inflate_topic"].default
    assert occ_default == "/grid_map/occupancy"


# ------------------------------------------------------------------------------
# Mode 3 stair gait auto-switching state machine tests
# ------------------------------------------------------------------------------
def test_gait_switch_state_machine_official_sequence():
    assert BRIDGE.parse_gait_code("stair") == BRIDGE.GAIT_AGILE_STAIR
    assert BRIDGE.parse_gait_code("0x3003") == BRIDGE.GAIT_AGILE_STAIR
    assert BRIDGE.parse_gait_code("flat") == BRIDGE.GAIT_AGILE_FLAT

    sm = BRIDGE.GaitSwitchStateMachine(
        target_gait="stair", enabled=True, reset_via_basic=True, retry_interval_sec=1.0
    )

    # 1. Dryrun never publishes /GAIT and passes through
    assert sm.step(0.0, motion_state=17, active_gait=0x3002, is_stationary=True, dryrun=True) == (None, True)

    # 2. Non-RL or moving robot cannot switch gait and holds zero
    assert sm.step(1.0, motion_state=1, active_gait=0x3002, is_stationary=True, dryrun=False) == (None, False)
    assert sm.step(1.1, motion_state=17, active_gait=0x3002, is_stationary=False, dryrun=False) == (None, False)

    # 3. RL + stationary from flat (0x3002) -> first resets to basic (0x1001)
    assert sm.step(2.0, motion_state=17, active_gait=0x3002, is_stationary=True, dryrun=False) == (
        BRIDGE.GAIT_STANDARD_BASIC,
        False,
    )
    # Within retry interval -> does not spam
    assert sm.step(2.4, motion_state=17, active_gait=0x3002, is_stationary=True, dryrun=False) == (None, False)

    # 4. Once /MOTION_INFO confirms 0x1001 -> immediately requests 0x3003 (agile-stair)
    assert sm.step(2.5, motion_state=17, active_gait=0x1001, is_stationary=True, dryrun=False) == (
        BRIDGE.GAIT_AGILE_STAIR,
        False,
    )

    # 5. Once /MOTION_INFO confirms 0x3003 -> ready for /NAV_CMD!
    assert sm.step(2.6, motion_state=17, active_gait=0x3003, is_stationary=True, dryrun=False) == (None, True)
    assert sm.confirmed is True

    # 6. If robot was already in 0x3003 on startup -> immediately ready with no switch
    sm2 = BRIDGE.GaitSwitchStateMachine(target_gait="stair", enabled=True, reset_via_basic=True)
    assert sm2.step(0.0, motion_state=17, active_gait=0x3003, is_stationary=True, dryrun=False) == (None, True)


def test_extract_motion_info_velocities():
    msg = types.SimpleNamespace(
        data=types.SimpleNamespace(vel_x=0.12, vel_y=-0.02, vel_yaw=0.05)
    )
    assert BRIDGE._extract_motion_info_velocities(msg) == pytest.approx((0.12, -0.02, 0.05))


# ------------------------------------------------------------------------------
# Web Map Route & Goal Editor (offline + online core) tests
# ------------------------------------------------------------------------------
def _build_synthetic_two_floor_cloud():
    import numpy as np

    pts = []
    # 1F floor at z = -0.45 m: x in [0, 8], y in [-3, 3]
    xs, ys = np.meshgrid(np.arange(0.0, 8.05, 0.15), np.arange(-3.0, 3.05, 0.15))
    z1 = np.full(xs.size, -0.45, dtype=np.float32)
    pts.append(np.column_stack((xs.ravel(), ys.ravel(), z1)))

    # Interior divider wall on 1F at x = 4.0, y in [-3.0, 1.0], z in [-0.1, 0.9] (doorway open at y in [1.0, 3.0])
    wy, wz = np.meshgrid(np.arange(-3.0, 1.05, 0.10), np.arange(-0.1, 0.95, 0.15))
    wx = np.full(wy.size, 4.0, dtype=np.float32)
    pts.append(np.column_stack((wx, wy.ravel(), wz.ravel())))

    # 2F floor at z = +2.55 m: x in [0, 8], y in [-3, 3]
    z2 = np.full(xs.size, 2.55, dtype=np.float32)
    pts.append(np.column_stack((xs.ravel(), ys.ravel(), z2)))

    return np.vstack(pts).astype(np.float32)


def test_map_editor_layers_ground_z_astar_and_cross_floor():
    cloud = _build_synthetic_two_floor_cloud()

    # 1. Auto-detect 1F (-0.45 m) and 2F (+2.55 m) layers
    layers = MAP_EDITOR.detect_z_layers(cloud)
    floor_layers = [l for l in layers if l["id"].startswith("floor_")]
    assert len(floor_layers) == 2
    assert floor_layers[0]["z_floor"] == pytest.approx(-0.45, abs=0.12)
    assert floor_layers[1]["z_floor"] == pytest.approx(2.55, abs=0.12)

    # 2. Ground Z and wall clearance probe on 1F
    open_probe = MAP_EDITOR.estimate_ground_z_and_clearance(cloud, 1.5, 0.0, z_min=-0.8, z_max=1.1)
    assert open_probe["z"] == pytest.approx(-0.45, abs=0.05)
    assert open_probe["clearance_m"] >= 0.8

    near_wall = MAP_EDITOR.estimate_ground_z_and_clearance(cloud, 3.85, -1.0, z_min=-0.8, z_max=1.1)
    assert near_wall["clearance_m"] < 0.35
    assert any("离墙" in w for w in near_wall["warnings"])

    cache = MAP_EDITOR.PlanningCache(cloud)
    start, goal = (1., -1., -.45), (7., -1., -.45)
    route = MAP_EDITOR.plan_pct(cache, [start, goal])["waypoints"]
    assert max(y for x,y,z in route) > 1.
    assert not MAP_EDITOR.execution_route_error(cache, route)
    # No skeleton or inferred storey is allowed to bridge two disjoint sheets.
    with pytest.raises(ValueError):
        MAP_EDITOR.plan_pct(cache, [start, (1., -1., 2.55)])
    with pytest.raises(ValueError):
        MAP_EDITOR.plan_pct(cache, [start, (1., -1.)])


def test_map_editor_offline_http_api_roundtrip(tmp_path):
    import json
    import threading
    import urllib.request

    # Write a tiny ASCII PCD for offline server test
    pcd_file = tmp_path / "mini.pcd"
    lines = [
        "# .PCD v0.7",
        "VERSION 0.7",
        "FIELDS x y z",
        "SIZE 4 4 4",
        "TYPE F F F",
        "COUNT 1 1 1",
    ]
    pts = []
    for ix in range(0, 21):
        for iy in range(-10, 11):
            pts.append((ix * 0.2, iy * 0.2, -0.45))
    lines.extend([f"WIDTH {len(pts)}", "HEIGHT 1", f"POINTS {len(pts)}", "DATA ascii"])
    lines.extend(f"{x:.3f} {y:.3f} {z:.3f}" for x, y, z in pts)
    pcd_file.write_text("\n".join(lines) + "\n", encoding="utf-8")

    routes_dir = tmp_path / "routes"
    app_state = MAP_EDITOR.EditorAppState(
        pcd_path=str(pcd_file),
        maps_dir=str(tmp_path),
        routes_dir=str(routes_dir),
        body_height=0.45,
        ros_bridge=None,
    )
    server = MAP_EDITOR.create_http_server(app_state, host="127.0.0.1", port=0)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        base = f"http://127.0.0.1:{port}"
        html = urllib.request.urlopen(f"{base}/").read().decode("utf-8")
        assert "Mode 3" in html

        st = json.loads(urllib.request.urlopen(f"{base}/api/state").read().decode("utf-8"))
        assert st["online"] is False
        assert st["num_points"] == len(pts)

        req_plan = urllib.request.Request(
            f"{base}/api/plan_pct",
            data=json.dumps(
                {"points": [[0.4, 0.0, -0.45], [3.2, .4, -.45]]}
            ).encode("utf-8"),
            headers={"Content-Type": "application/json"},
        )
        plan_resp = json.loads(urllib.request.urlopen(req_plan).read().decode("utf-8"))
        assert plan_resp["ok"] is True
        assert len(plan_resp["waypoints"]) >= 3

        req_save = urllib.request.Request(
            f"{base}/api/save_route",
            data=json.dumps(
                {"filename": "offline_test.yaml", "waypoints": plan_resp["waypoints"], "also_reverse": True}
            ).encode("utf-8"),
            headers={"Content-Type": "application/json"},
        )
        save_resp = json.loads(urllib.request.urlopen(req_save).read().decode("utf-8"))
        assert save_resp["ok"] is True
        assert os.path.isfile(save_resp["path"])
        assert os.path.isfile(save_resp["rev_path"])
        passed, errs, _, _ = VALIDATOR.validate_route(save_resp["path"], expected_frame="world")
        assert passed, f"Saved route failed validation: {errs}"
        marked = dict(filename="stops.yaml", waypoints=plan_resp["waypoints"], via=[1], checkpoints=[1])
        req_save = urllib.request.Request(f"{base}/api/save_route", data=json.dumps(marked).encode(),
                                          headers={"Content-Type":"application/json"})
        stored = json.load(urllib.request.urlopen(req_save))
        reloaded = MAP_EDITOR.parse_route_yaml_text(stored["yaml_text"])
        assert reloaded["via"] == reloaded["checkpoints"] == [1]
    finally:
        server.shutdown()
        server.server_close()


# ------------------------------------------------------------------------------
# Multi-floor splitting, stairwell bounding zone & 3D voxelized-inflation A* tests
# ------------------------------------------------------------------------------
def _build_synthetic_stairwell_cloud(overhang=False):
    """Construct a clean 2-floor building with a U-turn concrete stairwell + walls + central divider."""
    import numpy as np

    pts = []
    # 1F floor at z = 0.0: ends at the start of the ramp unless testing a 25 cm overhang
    xs, ys = np.meshgrid(np.arange(-2.0, 1.55 if overhang else 1.02, 0.12), np.arange(-1.0, 2.65, 0.12))
    pts.append(np.column_stack((xs.ravel(), ys.ravel(), np.zeros(xs.size))))

    # 2F floor at z = 3.0: ends at the start of the ramp unless testing a 25 cm overhang
    pts.append(np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 3.0))))

    # 2F ceiling at z = 6.2 (must be rejected as ceiling by floor detector!)
    pts.append(np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 6.2))))

    # Lower stair flight: x in [1.0, 4.0], y in [-0.6, 0.7], z ramps 0.0 -> 1.5
    lx, ly = np.meshgrid(np.arange(1.0, 4.05, 0.10), np.arange(-0.6, 0.72, 0.10))
    lz = 1.5 * (lx - 1.0) / 3.0
    pts.append(np.column_stack((lx.ravel(), ly.ravel(), lz.ravel())))

    # Half landing at z = 1.5: x in [4.0, 5.6], y in [-0.6, 2.2]
    mx, my = np.meshgrid(np.arange(4.0, 5.65, 0.10), np.arange(-0.6, 2.25, 0.10))
    pts.append(np.column_stack((mx.ravel(), my.ravel(), np.full(mx.size, 1.5))))

    # Upper stair flight: x in [1.0, 4.0], y in [0.9, 2.2], z ramps 1.5 -> 3.0 as x goes 4.0 -> 1.0
    ux, uy = np.meshgrid(np.arange(1.0, 4.05, 0.10), np.arange(0.9, 2.25, 0.10))
    uz = 1.5 + 1.5 * (4.0 - ux) / 3.0
    pts.append(np.column_stack((ux.ravel(), uy.ravel(), uz.ravel())))

    # Outer stairwell walls at y = -0.65 and y = 2.25, x in [-2.0, 5.7], z in [0.0, 6.2]
    wx, wz = np.meshgrid(np.arange(-2.0, 5.75, 0.15), np.arange(0.0, 6.25, 0.15))
    pts.append(np.column_stack((wx.ravel(), np.full(wx.size, -0.65), wz.ravel())))
    pts.append(np.column_stack((wx.ravel(), np.full(wx.size, 2.25), wz.ravel())))

    # Far end wall at x = 5.65, y in [-0.65, 2.25], z in [0.0, 6.2]
    ey, ez = np.meshgrid(np.arange(-0.65, 2.25, 0.15), np.arange(0.0, 6.25, 0.15))
    pts.append(np.column_stack((np.full(ey.size, 5.65), ey.ravel(), ez.ravel())))

    # Central divider wall between flights: x in [1.0, 4.0], y = 0.80, z in [0.0, 4.5]
    dx, dz = np.meshgrid(np.arange(1.0, 4.05, 0.12), np.arange(0.0, 4.55, 0.12))
    pts.append(np.column_stack((dx.ravel(), np.full(dx.size, 0.80), dz.ravel())))

    return np.vstack(pts).astype(np.float32)


def test_pct_cannot_jump_to_overhanging_slab():
    cloud = _build_synthetic_stairwell_cloud(overhang=True)
    with pytest.raises(ValueError):
        MAP_EDITOR.plan_pct(MAP_EDITOR.PlanningCache(cloud), [(-.6,0.,0.),(-.6,1.6,3.)])


def test_pct_connected_stairs_with_no_floor_input():
    cloud = _build_synthetic_stairwell_cloud()
    floors, stories, _landings = STAIR_PLANNER.detect_floors_and_heights(cloud)
    assert len(floors) == 2
    assert floors[0]["z_floor"] == pytest.approx(0.0, abs=0.12)
    assert floors[1]["z_floor"] == pytest.approx(3.0, abs=0.12)
    assert len(stories) == 1
    assert stories[0]["delta_h_m"] == pytest.approx(3.0, abs=0.15)

    cache = MAP_EDITOR.PlanningCache(cloud)
    a, b = (-.6, 0., 0.), (-.6, 1.6, 3.)
    for clicks in ([a, b], [b, a], [a, b, a]):
        out = MAP_EDITOR.plan_pct(cache, clicks)
        assert out["ok"] and out["validation"]["passed"]
        path = out["waypoints"]
        assert not MAP_EDITOR.execution_route_error(cache, path)
        assert max(x for x, y, z in path) > 4.
        assert all(any(math.dist(p,q) < .001 for p in path) for q in clicks)
        assert out["validation"]["stats"]["gait_sections"] == 2*(len(clicks)-1)
        assert out["com_waypoints"][0][2] == pytest.approx(clicks[0][2]+.50)


def test_bridge_stairwell_zone_adaptive_profile_and_gait_switch():
    zones = [
        {
            "id": "stair_1_2",
            "name": "楼梯间 1F→2F",
            "x_min": 0.5,
            "x_max": 6.5,
            "y_min": -0.8,
            "y_max": 2.4,
            "z_min": -0.6,
            "z_max": 4.2,
        }
    ]
    # Outside stairwell -> flat profile
    prof_flat = BRIDGE.evaluate_zone_motion_profile(
        robot_xyz=(-2.0, 0.0, 0.0),
        stairwell_zones=zones,
        flat_limits=(0.45, 0.40, 0.65),
        stair_limits=(0.38, 0.35, 0.55),
        flat_gait=BRIDGE.GAIT_AGILE_FLAT,
    )
    assert prof_flat["in_stairwell"] is False
    assert prof_flat["profile"] == "flat"
    assert prof_flat["target_gait"] == BRIDGE.GAIT_AGILE_FLAT
    assert prof_flat["limits"] == pytest.approx((0.45, 0.40, 0.65))

    # Inside stairwell (including 0.25m pre-entry margin at x=0.35) -> enforces 0x3003 & stair limits
    prof_stair = BRIDGE.evaluate_zone_motion_profile(
        robot_xyz=(0.35, 0.1, 0.0),
        stairwell_zones=zones,
        flat_limits=(0.45, 0.40, 0.65),
        stair_limits=(0.38, 0.35, 0.55),
        flat_gait=BRIDGE.GAIT_AGILE_FLAT,
    )
    assert prof_stair["in_stairwell"] is True
    assert prof_stair["profile"] == "stairwell"
    assert prof_stair["active_zone_id"] == "stair_1_2"
    assert prof_stair["target_gait"] == BRIDGE.GAIT_AGILE_STAIR
    assert prof_stair["limits"] == pytest.approx((0.38, 0.35, 0.55))

    # Dynamic gait switch state machine reacts when target_gait changes from flat -> stair
    sm = BRIDGE.GaitSwitchStateMachine(target_gait="flat", enabled=True, reset_via_basic=True)
    assert sm.step(0.0, motion_state=17, active_gait=BRIDGE.GAIT_AGILE_FLAT, is_stationary=True) == (None, True)
    sm.set_target_gait(BRIDGE.GAIT_AGILE_STAIR)
    assert sm.confirmed is False
    assert sm.step(1.0, motion_state=17, active_gait=BRIDGE.GAIT_AGILE_FLAT, is_stationary=True) == (
        BRIDGE.GAIT_STANDARD_BASIC,
        False,
    )
    assert sm.step(1.2, motion_state=17, active_gait=BRIDGE.GAIT_STANDARD_BASIC, is_stationary=True) == (
        BRIDGE.GAIT_AGILE_STAIR,
        False,
    )
    assert sm.step(1.4, motion_state=17, active_gait=BRIDGE.GAIT_AGILE_STAIR, is_stationary=True) == (None, True)


def test_bridge_profile_preview_and_field_diag_gates():
    bridge = object.__new__(BRIDGE.TwistToNavCmdBridge)
    bridge.map_frame, bridge.stair_body_height = "world", .5
    bridge.zone_adaptive_mode = True
    bridge.stairwell_zones = ["active"]
    route = [(0.,0.,0.), (2.,0.,1.), (3.,0.,1.)]
    msg = types.SimpleNamespace(data=json.dumps(dict(frame_id="world", points=route)))
    bridge._profile_callback(msg)
    assert bridge.pct_profile_id == MAP_EDITOR.profile_id(route, MAP_EDITOR.gait_zones(route,.5), .5)
    assert bridge.stairwell_zones == ["active"]
    bridge.zone_adaptive_mode = False
    bridge._profile_callback(msg)
    assert not bridge.pct_profile_id

    # Chassis pre-flight gate checks
    ok, reasons = FIELD_DIAG.evaluate_chassis_gate(motion_info_count=10, motion_state=17, hard_estop=False)
    assert ok and not reasons
    ok_bad, reasons_bad = FIELD_DIAG.evaluate_chassis_gate(motion_info_count=10, motion_state=1, hard_estop=False)
    assert not ok_bad and any("RL(17)" in r for r in reasons_bad)
    ok_hes, reasons_hes = FIELD_DIAG.evaluate_chassis_gate(motion_info_count=10, motion_state=17, hard_estop=True)
    assert not ok_hes and any("急停" in r for r in reasons_hes)

    # Planning pipeline gate checks
    ok_p, reasons_p = FIELD_DIAG.evaluate_plan_gate(
        odom_count=50,
        max_odom_jump_m=0.05,
        cloud_count=20,
        cloud_frame="base_link",
        bspline_count=4,
        cmd_vel_count=50,
        require_bspline=True,
    )
    assert ok_p and not reasons_p
    ok_fail, reasons_fail = FIELD_DIAG.evaluate_plan_gate(
        odom_count=50,
        max_odom_jump_m=0.50,
        cloud_count=20,
        cloud_frame="lidar_link",
        bspline_count=0,
        cmd_vel_count=0,
        require_bspline=True,
    )
    assert not ok_fail
    assert len(reasons_fail) == 4


def test_reloc_ground_cluster_and_stationary_drift_interlock():
    import numpy as np

    # 1. Wide Voronoi band [6.69..12.44] containing lower-floor ceiling sliver at z~7.0m
    #    AND true sloped upper-floor corridor (floor z~10.2m + walls up to 12.2m)
    lower_ceiling = np.column_stack([
        np.random.default_rng(1).uniform(23.2, 23.7, 25),
        np.random.default_rng(2).uniform(-53.3, -52.8, 25),
        np.random.default_rng(3).uniform(6.75, 7.15, 25),
    ])
    upper_floor = np.column_stack([
        np.random.default_rng(4).uniform(23.2, 23.7, 45),
        np.random.default_rng(5).uniform(-53.3, -52.8, 45),
        np.random.default_rng(6).uniform(10.15, 10.30, 45),
    ])
    upper_walls = np.column_stack([
        np.random.default_rng(7).uniform(23.2, 23.7, 40),
        np.random.default_rng(8).uniform(-53.3, -52.8, 40),
        np.random.default_rng(9).uniform(10.40, 12.10, 40),
    ])
    pts = np.vstack([lower_ceiling, upper_floor, upper_walls]).astype(np.float32)

    probe = MAP_EDITOR.estimate_ground_z_and_clearance(
        pts, x=23.46, y=-53.05, z_min=6.69, z_max=12.44, z_hint=8.94, flat_lock_z=None
    )
    # Must pick true upper floor (~10.20m), NOT lower-floor ceiling (~6.99m)!
    assert probe["z"] == pytest.approx(10.20, abs=0.15)

    # 2. Stationary drift interlock blocks launch when cmd_out==0 but odom drifts
    drifting, msg = MAP_EDITOR._check_pose_drift(
        {
            "odom_alive": True,
            "odom_speed_mps": 0.34,
            "odom_drift_1s_m": 0.05,
            "bridge_status": {"cmd_out": [0.0, 0.0, 0.0]},
        }
    )
    assert drifting is True and "漂移" in msg

    # Moving robot with non-zero cmd_out must NOT false-trigger drift alarm
    moving, _ = MAP_EDITOR._check_pose_drift(
        {
            "odom_alive": True,
            "odom_speed_mps": 0.65,
            "odom_drift_1s_m": 0.60,
            "bridge_status": {"cmd_out": [0.65, 0.0, 0.0]},
        }
    )
    assert moving is False

    # Calm stationary robot passes cleanly
    calm, _ = MAP_EDITOR._check_pose_drift(
        {
            "odom_alive": True,
            "odom_speed_mps": 0.02,
            "odom_drift_1s_m": 0.01,
            "bridge_status": {"cmd_out": [0.0, 0.0, 0.0]},
        }
    )
    assert calm is False


def test_bridge_odom_safety_watchdog():
    # 1. Fresh live odom passes
    ok, reason = BRIDGE.evaluate_odom_safety(
        now_mono=10.2,
        latest_odom_mono=10.1,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=True,
        has_active_motion=True,
    )
    assert ok is True and reason == ""

    # 2. Stale /lio/odom (>0.60s) kills motion
    ok_stale, reason_stale = BRIDGE.evaluate_odom_safety(
        now_mono=10.9,
        latest_odom_mono=10.1,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=True,
        has_active_motion=True,
    )
    assert ok_stale is False and "odom_timeout" in reason_stale

    # 3. Sudden odom jump fault always trips kill-switch
    ok_jump, reason_jump = BRIDGE.evaluate_odom_safety(
        now_mono=10.2,
        latest_odom_mono=10.1,
        timeout_sec=0.60,
        jump_fault=True,
        require_live_odom=False,
        has_active_motion=False,
    )
    assert ok_jump is False and reason_jump == "odom_jump_fault"

    # 4. No odom yet: allowed while stationary idle, blocked once motion is commanded
    ok_idle, _ = BRIDGE.evaluate_odom_safety(
        now_mono=5.0,
        latest_odom_mono=0.0,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=True,
        has_active_motion=False,
    )
    assert ok_idle is True
    ok_no_odom, reason_no_odom = BRIDGE.evaluate_odom_safety(
        now_mono=5.0,
        latest_odom_mono=0.0,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=True,
        has_active_motion=True,
    )
    assert ok_no_odom is False and reason_no_odom == "no_odom"

    # 5. Dryrun (require_live_odom=False) does not block on timeout
    ok_dry, _ = BRIDGE.evaluate_odom_safety(
        now_mono=20.0,
        latest_odom_mono=1.0,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=False,
        has_active_motion=True,
    )
    assert ok_dry is True

    # 6. Stale /lio/odom queue backlog (e.g. 4.2s timestamp lag) trips immediately!
    ok_lag, reason_lag = BRIDGE.evaluate_odom_safety(
        now_mono=10.2,
        latest_odom_mono=10.1,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=True,
        has_active_motion=True,
        stamp_lag_sec=4.2,
        max_stamp_lag_sec=0.80,
    )
    assert ok_lag is False and "odom_stamp_lag" in reason_lag

    # Unsynced wall clock (>60s offset) does not false-trip; small lag (<0.8s) passes
    ok_small_lag, _ = BRIDGE.evaluate_odom_safety(
        now_mono=10.2,
        latest_odom_mono=10.1,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=True,
        has_active_motion=True,
        stamp_lag_sec=0.18,
        max_stamp_lag_sec=0.80,
    )
    assert ok_small_lag is True

    # Editor preflight also blocks launch when /lio/odom queue lag > 0.80s
    lag_blk, lag_msg = MAP_EDITOR._check_pose_drift(
        {"odom_alive": True, "odom_stamp_lag_sec": 3.5, "bridge_status": {"cmd_out": [0.0, 0.0, 0.0]}}
    )
    assert lag_blk is True and "延迟" in lag_msg


def test_route_start_proximity_hard_block():
    rp = {"x": 25.0, "y": -58.4, "z": 11.16}  # ground_z = 10.66 with body_height = 0.50

    # 1. Start anchored near robot passes cleanly
    blk, msg, dist, dz = MAP_EDITOR._check_route_start_proximity(
        rp, [[25.05, -58.42, 10.66], [23.0, -56.0, 10.66]], body_height=0.50
    )
    assert blk is False and msg == ""
    assert dist < 0.1 and dz == pytest.approx(0.0, abs=0.02)

    # 2. Wrong floor (start at 4F z=4.44 vs dog on 5F ground z=10.66) hard-blocks
    blk_z, msg_z, _, dz_z = MAP_EDITOR._check_route_start_proximity(
        rp, [[25.0, -58.4, 4.44], [24.0, -57.0, 4.44]], body_height=0.50
    )
    assert blk_z is True and "跨错楼层" in msg_z
    assert dz_z > 6.0

    # 3. Same floor but stale route starting 4.8m away hard-blocks
    blk_d, msg_d, dist_d, _ = MAP_EDITOR._check_route_start_proximity(
        rp, [[25.0, -53.6, 10.66], [25.0, -51.0, 10.66]], body_height=0.50
    )
    assert blk_d is True and "忘记清空旧路线" in msg_d
    assert dist_d == pytest.approx(4.8, abs=0.05)

    # 4. Missing robot pose or waypoints safely returns no-op
    assert MAP_EDITOR._check_route_start_proximity(None, [[0.0, 0.0, 0.0]], 0.50) == (False, "", None, None)
    assert MAP_EDITOR._check_route_start_proximity(rp, [], 0.50) == (False, "", None, None)


def test_occ_inflate_slice_keeps_both_sides_of_robot():
    import numpy as np

    # Two corridor walls spanning x in [-2.0, +4.4] around robot at rx=1.2 (both behind and ahead)
    xs_grid = np.arange(-2.0, 4.41, 0.12, dtype=np.float32)
    ys_walls = np.concatenate([
        np.arange(-2.6, -2.0, 0.12, dtype=np.float32),
        np.arange(-0.6, 0.0, 0.12, dtype=np.float32),
    ])
    gx, gy = np.meshgrid(xs_grid, ys_walls)
    xs = gx.ravel()
    ys = gy.ravel()
    zs = np.full_like(xs, 0.50)

    # Even with an aggressive cap (e.g., 300 < len(xs)), linspace must span both behind & ahead of robot
    out_xy = MAP_EDITOR._extract_occ_xy_slice(xs, ys, zs, rx=1.2, ry=-1.3, rz=0.50, max_pts=300)
    out_x = np.asarray(out_xy[0::2], dtype=np.float32)
    assert len(out_x) == 300
    assert float(out_x.min()) < 0.0  # behind robot preserved
    assert float(out_x.max()) > 4.0  # ahead of robot preserved (no +X vertical truncation)
    assert int(np.sum(out_x > 1.2)) > 100

    # Default cap (1200) retains all ~540 corridor cells without dropping any
    out_full = MAP_EDITOR._extract_occ_xy_slice(xs, ys, zs, rx=1.2, ry=-1.3, rz=0.50)
    assert len(out_full) // 2 == len(xs)

GUARD = _load_module("m20_collision_guard", "m20_collision_guard.py")
ZERO = (0., 0., 0.)
FORWARD = (0.55, 0., 0.)


def test_bridge_matches_cloud_before_odom_without_skipping_a_control_cycle():
    ns = types.SimpleNamespace
    b = object.__new__(BRIDGE.TwistToNavCmdBridge)
    b.guard = GUARD.CollisionGuard()
    b.pending_cloud = None
    b.in_stairwell = False
    b.active_gait = None
    b.get_clock = lambda: ns(now=lambda: ns(nanoseconds=2_100_000_000))
    msg = ns(header=ns(frame_id="base_link", stamp=ns(sec=2,nanosec=0)), width=1,height=1,
             point_step=12,is_bigendian=False,
             fields=[ns(name=n,offset=i*4,datatype=7) for i,n in enumerate("xyz")],
             data=np.array([[.65,0.,.20]],dtype="<f4").tobytes())
    b.guard.update_pose(ZERO,0.,(0.,0.,0.,1.),1.9)
    b._cloud_callback(msg)
    assert b.pending_cloud is not None
    b.guard.update_pose(ZERO,0.,(0.,0.,0.,1.),2.)
    b._flush_cloud()
    assert b.guard.cloud_synced and len(b.guard.frames)==1
    # No matching odometry by the next tick must retain full protection.
    msg.header.stamp.nanosec = 100_000_000
    b._cloud_callback(msg)
    b._flush_cloud()
    b.guard.flat_confirmed, b.guard.flat_top = True, .16
    assert not b.guard.cloud_synced and len(b.guard.frames)==2
    assert b.guard.check(BRIDGE.time.monotonic(),FORWARD,ZERO)=="obstacle"


def test_guard_packed_cloud():
    msg = types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id="base_link"), width=2, height=1,
        point_step=16, is_bigendian=False,
        fields=[types.SimpleNamespace(name=n, offset=i*4, datatype=7) for i, n in enumerate("xyz")],
        data=np.arange(8, dtype="<f4").tobytes())
    assert GUARD.cloud_xyz(msg).tolist() == [[0, 1, 2], [4, 5, 6]]
    msg.header.frame_id = "world"
    with pytest.raises(ValueError):
        GUARD.cloud_xyz(msg)
    assert BRIDGE._extract_motion_info_velocities(types.SimpleNamespace(data=object())) is None


@pytest.mark.parametrize("point, cmd, feedback, expected", [
    ((0.80, 0., 0.), FORWARD, ZERO, "obstacle"),
    ((0.80, 0., 0.), (0.1, 0., 0.), FORWARD, "obstacle"),
    ((-0.80, 0., 0.), FORWARD, ZERO, ""),
    ((-0.80, 0., 0.), (-0.55, 0., 0.), ZERO, "obstacle"),
    ((0.36, 0.36, 0.), (0., 0., 0.55), ZERO, "obstacle"),
    ((0.36, 0.36, 0.), FORWARD, ZERO, ""),
    ((0.20, 0., -0.5), FORWARD, ZERO, ""),
])
def test_guard_sweep(point, cmd, feedback, expected):
    guard = GUARD.CollisionGuard()
    guard.update_pose(ZERO, 0.)
    guard.observe(np.array([point]), 1., 1., 0.)
    assert guard.check(1., cmd, feedback) == expected


def test_guard_blind_side_memory_and_timeout():
    g = GUARD.CollisionGuard()
    g.update_pose(ZERO, 0.)
    g.observe(np.array([[0.68, 0.31, 0.]]), 1., 1., 0.)
    g.update_pose((0.25, 0., 0.), 0.)
    g.update_pose((0.50, 0., 0.), 0.)
    far = np.array([[3., 0., 0.]])
    g.observe(far, 2., 2., 0.)
    assert g.check(2., FORWARD, ZERO) == "obstacle"
    assert g.check(2.4, FORWARD, ZERO) == "cloud_timeout"
    g.observe(far, 3.2, 3.2, 0.)
    assert g.check(3.2, FORWARD, ZERO) == "obstacle"
    g.observe(far, 3., 3.3, 0.)
    assert g.health(3.3) == "cloud_not_advancing"
    g.observe(far, 3.4, 4., 0.60)
    assert g.health(4.) == "cloud_stamp"
    assert g.update_pose((0.50, 0., 0.), math.pi/2)
    assert g.health(4.) == "pose_jump" and not g.frames


@pytest.mark.parametrize("rate", [10, 20])
@pytest.mark.parametrize("hit", [(0.8, 0., 0.), (0.1, 0.31, 0.)])
def test_single_return_survives_four_seconds_at_different_cloud_rates(rate, hit):
    g = GUARD.CollisionGuard()
    g.update_pose(ZERO, 0.)
    g.observe(np.array([hit]), 1., 1., 0.)
    for i in range(1, 4*rate+1):
        t = 1. + i/rate
        g.observe(np.array([[3., 0., 0.]]), t, t, 0.)
    assert g.check(5., FORWARD, ZERO) == "obstacle"
    assert not g.check(5.01, FORWARD, ZERO)
    assert len(g.frames) <= 4*rate


def test_pct_cache_and_track_filter():
    cloud = _build_synthetic_two_floor_cloud()
    cache = MAP_EDITOR.PlanningCache(cloud)
    t = cache.pct()
    assert cache.pct() is t
    assert len(t.surfaces(1., 0.)) == 2
    assert len(t.surfaces(1., 0., surveyed=True)) == 1
    assert t.surfaces(1., 0., surveyed=True)[0][2] == pytest.approx(-.45)
    assert not t.surfaces(-1., 0.)
    assert not t.surfaces(4., -1., surveyed=True)
    for goal in ((np.nan, 0., -.45), (1., 0., 1.2), (0., 0., math.inf)):
        with pytest.raises(ValueError):
            t.plan([(1., 0., -.45), goal])


def test_track_audit_reports_disconnection_without_carving_a_path():
    x,y = np.mgrid[-1:6:.06,-1:1:.06]
    floor = np.c_[x.ravel(),y.ravel(),np.full(x.size,-.5)]
    wall = np.array([[2., y, .0] for y in np.arange(-1.,1.,.06)])
    track = np.array([[0.,0.,0.],[2.,0.,0.],[4.,0.,0.]])
    clear = MAP_EDITOR.PlanningCache(floor,track).track_coverage()
    assert clear["covered"] == clear["samples"] and not clear["gaps"]
    cache = MAP_EDITOR.PlanningCache(np.vstack((floor,wall)).astype("f"),track)
    before = cache.pct().raw
    report = cache.track_coverage()
    assert report["components"]==2 and report["with_body_hits"]>0
    assert report["gaps"][0]["ground"][0]==pytest.approx(2., abs=.13)
    assert cache.track_coverage() is report and before == cache.pct().raw
    with pytest.raises(ValueError,match="连通区域"):
        cache.pct().plan([(0.,0.,-.5),(4.,0.,-.5)])
    with pytest.raises(ValueError,match="录制轨迹"):
        MAP_EDITOR.PlanningCache(floor).track_coverage()


def test_pct_cannot_cut_diagonally_through_obstacles():
    x, y = np.mgrid[-2:2:.05, -2:2:.05]
    flat = np.c_[x.ravel(), y.ravel(), np.zeros(x.size)]
    walls = np.array([[0., y, .5] for y in np.arange(-2.,2.,.06)])
    with pytest.raises(ValueError):
        MAP_EDITOR.plan_pct(MAP_EDITOR.PlanningCache(np.vstack([flat,walls])),
                            [(-.8,-.8,0.),(.8,.8,0.)])


def test_http_no_bypass_for_imported_path(tmp_path):
    sent = []
    status = dict(guard_reason="", motion_state=17, dryrun=False,usage_mode=1,control_session="current")
    fake = types.SimpleNamespace(
        publish_path=lambda wps, **kw: sent.append(wps) or 1,
        confirm_profile=lambda wps,zones,bh,session,speeds=None: not status.update(
            pct_profile_id=MAP_EDITOR.profile_id(wps,zones,bh,speeds)),
        get_live_state=lambda: dict(robot_pose=dict(x=0., y=0., z=0.5), odom_alive=True,
                                    bridge_alive=True, planner_subscribers=1, bridge_status=status))
    app = MAP_EDITOR.EditorAppState(maps_dir=str(tmp_path), routes_dir=str(tmp_path))
    app.ros_bridge = fake
    x, y = np.mgrid[-1:3:0.1, -1:1:0.1]
    app.points = np.column_stack((x.ravel(), y.ravel(), x.ravel()*0))
    app.planning_cache = MAP_EDITOR.PlanningCache(app.points)
    srv = MAP_EDITOR.create_http_server(app, host="127.0.0.1", port=0)
    def submit(session="current"):
        url = f"http://127.0.0.1:{srv.server_port}/api/publish_path"
        data = json.dumps(dict(waypoints=[ZERO, [2., 0., 0.]], force=True,control_session=session)).encode()
        try:
            with request.urlopen(request.Request(url, data, {"Content-Type": "application/json"}), timeout=3) as r:
                return json.load(r)
        except error.HTTPError as exc:
            assert exc.code == 400
            return json.load(exc)
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    try:
        assert not submit("old")["ok"]
        status["usage_mode"] = 0
        assert not submit()["ok"]
        status["usage_mode"] = 1
        assert submit()["ok"]
        status["guard_reason"] = "cloud_timeout"
        assert not submit()["ok"]
        status["guard_reason"] = ""
        app.points = np.vstack([app.points, [1., 0., 0.50]])
        app.planning_cache = MAP_EDITOR.PlanningCache(app.points)
        assert not submit()["ok"]
        assert len(sent) == 1
    finally:
        srv.shutdown()
        srv.server_close()
        thread.join()


@pytest.mark.parametrize("angle", [0., math.radians(23)])
def test_structural_floor_keeps_world_frame_door_and_hole(angle):
    x, y = np.mgrid[-4:4:.065, -3:3:.065]
    used = (x*x+y*y) > .80
    deck = np.c_[x[used], y[used], np.zeros(used.sum())]
    x, z = np.mgrid[-4:4:.055, .1:2.2:.12]
    wall = np.c_[x.ravel(), np.full(x.size, 2.8), z.ravel()]
    wall = wall[np.abs(wall[:, 0]) > .6]
    table = deck[(deck[:,0] > -3) & (deck[:,0] < -2) & (abs(deck[:,1]) < .5)] + [0, 0, .8]
    pts = np.vstack([deck, wall, table, deck+[12, 10, 3], [80., 70., 0.], [np.nan, 0., 1.]])
    c, s = math.cos(angle), math.sin(angle)
    r = np.array([[c, -s], [s, c]])
    pts[:, :2] = pts[:, :2] @ r.T + [21., -8.]
    before = pts.copy()
    p = MAP_EDITOR.floor_preview(pts, 0.)
    assert len(p["ground"]) == 2 and p["objects"]
    assert len(p["walls"]) == 2
    for wall in p["walls"]:
        q = (np.array(wall)-[21., -8.]) @ r
        assert np.min(np.abs(q[:, 0])) > .4
        assert np.all(np.abs(q[:, 1]-2.8) < .25)
    assert MAP_EDITOR.floor_preview(pts, 10.)["ground"] == []
    np.testing.assert_equal(pts, before)


def test_floor_preview_follows_measured_wall_past_sparse_floor_only():
    x, y = np.mgrid[-3:3:.075, -2:1:.075]
    floor = np.c_[x.ravel(), y.ravel(), np.zeros(x.size)]
    x, z = np.mgrid[-3:5:.06, .3:2.2:.12]
    wall = np.c_[x.ravel(), np.full(x.size, 2.), z.ravel()]
    wall = wall[np.abs(wall[:, 0]) > .48]
    distant = wall + [0., 9., 0.]
    preview = MAP_EDITOR.floor_preview(np.vstack([floor, wall, distant]), 0.)
    walls = np.asarray(preview["walls"])
    assert len(walls) == 2
    assert walls[:, :, 0].max() > 4.65
    assert np.max(np.abs(walls[:, :, 1]-2.)) < .25
    assert np.min(np.abs(walls[:, :, 0])) > .30
    assert np.max(np.vstack(preview["ground"])[:, 1]) < 1.2


def test_solid_preview_budget_and_local_resolution():
    points = np.array([[0, 0, 0], [.01, .01, .01], [.12, .12, .12], [5., 5., 5.],
                       [np.nan, 1., 0.]])
    before = points.copy()
    assert MAP_EDITOR.preview_voxels([])["cells"] == []
    assert len(MAP_EDITOR.preview_voxels(points)["cells"]) == 6
    assert len(MAP_EDITOR.preview_voxels(points, limit=1)["cells"]) == 3
    app = object.__new__(MAP_EDITOR.EditorAppState)
    app.lock, app._cloud3d_cache = threading.Lock(), {}
    app.points, app.pcd_path = points, "scan.pcd"
    app.stairwell_zones = [dict(id="A", x_min=-1, x_max=1, y_min=-1, y_max=1, z_min=0, z_max=1)]
    overview = app.get_pointcloud_3d(solid=True)
    stairs = app.get_pointcloud_3d(solid=True, zone_id="A")
    assert overview["total_points"] == 4 and stairs["total_points"] == 3
    assert stairs["size"] == .10 and len(stairs["cells"]) == 6
    assert app.get_pointcloud_3d(solid=True) is overview
    app.stairwell_zones[0]["x_min"] = .9
    assert app.get_pointcloud_3d(solid=True, zone_id="A")["cells"] == []
    np.testing.assert_equal(points, before)


def test_visual_simulation_only_speeds_up_on_straight_ascent():
    sim = MAP_EDITOR.ClosedLoopRouteSimulator()
    sim._waypoints = [(0, 0, 0), (3, 0, 1.5), (4, 0, 1.5), (7, 0, 0)]
    sim._cum_s = [0., 3.35, 4.35, 7.70]
    sim._total_len = 7.70
    assert sim._preview_limit() == .55
    sim._in_stairwell = True
    for s, expected in ((.1, .15), (1., .40), (3., .15), (4., .15), (6., .15)):
        sim._s = s
        assert sim._preview_limit() == expected
    sim._s, sim._yaw = 1., .5
    assert sim._preview_limit() == .15


@pytest.mark.parametrize("step", [-60., 3600., 63072000.])
def test_clock_step_latches_stop_even_after_time_stabilizes(step):
    guard = BRIDGE.ClockStepGuard()
    assert not guard.update(0., 1700000000.)
    assert not guard.update(300., 1700000300.01)
    assert guard.update(300.1, 1700000300.1 + step)
    assert guard.update(300.2, 1700000300.2 + step)
    bridge = object.__new__(BRIDGE.TwistToNavCmdBridge)
    bridge.clock_guard = guard
    assert bridge._sensor_fault(300.2) == "clock_step_restart"


def test_aos_status_and_manual_takeover_latch():
    monitor = BRIDGE.ModeMonitor()
    assert monitor.reason(100.) == "aos_status_timeout"

    def status(items):
        monitor._receive({"PatrolDevice": {"Type": 1002, "Command": 6, "Items": items}}, 100.)

    status({"ControlUsageMode": "1"})
    assert not monitor.reason(101.)
    assert monitor.reason(102.1) == "aos_status_timeout"
    status({"BasicStatus": {"ControlUsageMode": 1, "Charge": "1"}})
    assert monitor.reason(101.) == "aos_not_idle"
    status({"BasicStatus": {"ControlUsageMode": 0}})
    bridge = object.__new__(BRIDGE.TwistToNavCmdBridge)
    bridge.mode_monitor = monitor
    bridge.estop_wait_new_path = False
    bridge.has_cmd = True
    bridge.current_out = bridge.latest_cmd = (.15, 0., 0.)
    assert bridge._compute_safe_command(101.) == (0., 0., 0.)
    assert bridge.guard_reason == "manual_override" and not bridge.has_cmd
    status({"BasicStatus": {"ControlUsageMode": 1, "Charge": 0}})
    assert not monitor.reason(101.)
    assert bridge.estop_wait_new_path
    status({"ControlUsageMode": True})
    assert monitor.reason(101.) == "aos_status_timeout"


def test_battery_reports_are_independent_of_authority():
    m=BRIDGE.ModeMonitor()
    m._receive(dict(PatrolDevice=dict(Type=1002,Command=5,Items=dict(
        BatteryStatus=dict(BatteryLevelLeft=81,BatteryLevelRight="76")))),100.)
    assert m.battery(103.)==(81,76)
    assert m.battery(109.)==(None,None)
    assert m.snapshot(100.)[2]==""


def test_authenticated_launch_switch_and_radio_loss(tmp_path):
    import time
    b=object.__new__(BRIDGE.TwistToNavCmdBridge)
    b.chassis=BRIDGE.ChassisSwitch(str(tmp_path))
    b.motion_info_mono=0.
    b.mode_monitor=BRIDGE.ModeMonitor()
    b.has_motion_info=True
    b.motion_state=17
    b.editor_estop_active=b.soft_estop_active=b.hard_estop_active=False
    b._is_robot_stationary=lambda:True
    b.route_session=b.control_session=""
    b.path_stamp_ns=42
    cancelled=[]
    b._cancel_control=lambda stamp:cancelled.append(stamp)
    try:
        assert not b._handoff("claim")
        now=b.motion_info_mono=time.monotonic()
        b.mode_monitor._update(1,0,now)
        assert b._control_gate(now)=="localization_only"
        old=b.mode_monitor.snapshot(now)[2]
        result=[]
        def request():
            result.append(BRIDGE.ChassisSwitch.request(b.chassis.id,"claim",str(tmp_path)))
        thread=threading.Thread(target=request)
        thread.start()
        while thread.is_alive():
            b.chassis.poll(b._handoff)
            thread.join(.01)
        assert result==[True] and b.control_session and b.control_session!=old
        assert not b._control_gate(time.monotonic())
        b.mode_monitor._update(0,0,now)
        b.mode_monitor._update(1,0,now)
        assert b._control_gate(now)=="localization_only"
        assert not b.chassis.armed and not b.control_session and cancelled==[42]
        assert b._handoff("claim") and b._handoff("release")
        assert b._control_gate(now)=="localization_only" and cancelled==[42,42]
    finally:
        b.chassis.close()


def test_manual_between_ticks_revokes_velocity_gait_and_delayed_path():
    now = BRIDGE.time.monotonic()
    m = BRIDGE.ModeMonitor()
    sent = []
    m._update(1,0,now)
    old = m.snapshot(now)[2]
    assert m.publish(old,lambda:sent.append("drive"))
    b = object.__new__(BRIDGE.TwistToNavCmdBridge)
    ns = types.SimpleNamespace
    b.mode_monitor = m
    b.control_session=b.route_session=old
    b.motion_state=17
    b.has_motion_info=True
    b.motion_info_mono=now
    b.editor_estop_active=b.soft_estop_active=b.hard_estop_active=False
    b.stair_body_height=.50
    b.stair_map=None
    b.map_frame="world"
    b.zone_adaptive_mode=True
    b.guard=GUARD.CollisionGuard()
    b.gait_sm=ns(reset_for_new_rl_session=lambda:sent.append("reset"))
    b.guard_pub=ns(publish=lambda v:sent.append(("hold",v.data)))
    b.cancel_pub=ns(publish=lambda v:sent.append(("cancel",v.data)))
    b.get_logger=lambda:ns(warning=lambda note:None,info=lambda note:None)
    b.get_clock=lambda:ns(now=lambda:ns(nanoseconds=12*10**9))
    b._path_seq=1
    b.spline_stamp_ns=b.path_stamp_ns=10**10
    b.current_out=b.latest_cmd=(.4,0.,0.)
    b.has_cmd=True
    b.odom_jump_fault=False
    m._update(0,0,now)
    assert not m.publish(old,lambda:sent.append("drive"),lambda:sent.append("zero"))
    m._update(1,0,now)
    assert not m.publish(old,lambda:sent.append("gait"))
    assert not b._control_gate(now)
    assert b.estop_wait_new_path and not b.has_cmd and b.control_interrupted
    assert sent==["drive","reset",("hold",True),("cancel",10**10)]
    assert not b.route_session and b.current_out==(0.,0.,0.)
    pts=[[0.,0.,0.],[1.,0.,0.]]
    def preflight(session):
        b._profile_callback(ns(data=json.dumps(dict(points=pts,frame_id="world",control_session=session))))
    path=ns(header=ns(frame_id="world",stamp=ns(sec=12,nanosec=0)),
            poses=[ns(pose=ns(position=ns(x=x,y=y,z=z))) for x,y,z in pts])
    preflight(old)
    b._initial_path_callback(path)
    assert not b.route_session and b.estop_wait_new_path
    preflight(b.control_session)
    path.header.stamp.nanosec=1
    b._initial_path_callback(path)
    assert b.route_session==m.snapshot(now)[2]!=old and not b.estop_wait_new_path
    assert b.awaiting_spline and not b.has_cmd
    m._update(1,0,now+1.2)
    assert b.route_session != m.snapshot(now+1.2)[2]


def test_bridge_requires_fresh_path_spline_and_command_after_stop():
    bridge = object.__new__(BRIDGE.TwistToNavCmdBridge)
    bridge.editor_estop_active = bridge.soft_estop_active = bridge.hard_estop_active = False
    bridge.path_stamp_ns = bridge.spline_stamp_ns = bridge._path_seq = 0
    bridge.awaiting_spline = bridge.estop_wait_new_path = bridge.has_cmd = True
    bridge.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=12*10**9))
    bridge.get_logger = lambda: types.SimpleNamespace(info=lambda text: None)
    def stamp(seconds):
        return types.SimpleNamespace(sec=seconds, nanosec=0)
    bridge.map_frame, bridge.stair_map, bridge.stairwell_zones = "world", None, []
    bridge.stair_body_height, bridge.stair_up_vx = .50, 0.
    bridge.guard = GUARD.CollisionGuard()
    ns = types.SimpleNamespace
    path = ns(header=ns(stamp=stamp(8), frame_id="world"),
              poses=[ns(pose=ns(position=ns(x=x, y=0., z=0.))) for x in (0., 1.)])
    bridge._initial_path_callback(path)
    assert bridge.estop_wait_new_path
    path.header.stamp = stamp(12)
    bridge._initial_path_callback(path)
    assert not bridge.estop_wait_new_path and bridge.awaiting_spline and not bridge.has_cmd
    spline = types.SimpleNamespace(start_time=stamp(11), pos_pts=[1], knots=[1], order=3)
    bridge._bspline_callback(spline)
    assert bridge.awaiting_spline
    bridge.has_cmd = True
    spline.start_time = stamp(12)
    bridge._bspline_callback(spline)
    assert not bridge.awaiting_spline and not bridge.has_cmd
    bridge.has_cmd = True
    bridge.latest_cmd = bridge.current_out = FORWARD
    stop = ns(start_time=stamp(13), pos_pts=[ns(x=1., y=0., z=0.)]*6, knots=[1], order=3)
    bridge._bspline_callback(stop)
    assert bridge.awaiting_spline and not bridge.has_cmd and bridge.current_out == ZERO
    bridge._bspline_callback(spline)
    assert bridge.awaiting_spline
    spline.start_time = stamp(14)
    bridge._bspline_callback(spline)
    assert not bridge.awaiting_spline and not bridge.has_cmd
    bridge.estop_wait_new_path = True
    bridge._initial_path_callback(path)
    assert bridge.estop_wait_new_path


def test_pct_same_xy_disambiguation_and_no_teleport():
    cache = MAP_EDITOR.PlanningCache(_build_synthetic_stairwell_cloud())
    taps = [(0., 0., 0.), (0., 0., 3.)]
    path = MAP_EDITOR.plan_pct(cache, taps)["waypoints"]
    assert max(x for x, y, z in path) > 4.
    assert MAP_EDITOR.execution_route_error(cache, taps)
    assert MAP_EDITOR.profile_id(taps, [], .5) != MAP_EDITOR.profile_id(taps[::-1], [], .5)


def test_previous_route_status_cannot_complete_new_route():
    bridge = object.__new__(MAP_EDITOR.Ros2EditorBridge)
    bridge._lock = threading.Lock()
    bridge._route_stamp = "200"
    bridge._patrol = None
    bridge._route_status = "PENDING"
    bridge._on_route_status(types.SimpleNamespace(data="100 REACHED"))
    assert bridge._route_status == "PENDING"
    bridge._on_route_status(types.SimpleNamespace(data="200 TRACKING"))
    assert bridge._route_status == "TRACKING"


def test_patrol_stops_wait_for_actual_arrival_and_explicit_resume():
    path = [(i/4,0.,0.) for i in range(13)]
    via, stops = MAP_EDITOR.route_marks(path, [path[0],path[4],path[8],path[12]], [1])
    assert (via,stops)==([4,8],[4])
    p = MAP_EDITOR.Patrol(path,via,stops,(.45,.25),'owner',.5,'map')
    p.arm('100')
    p.report("TRACKING",None)
    p.observe(dict(x=.52,y=0.,z=.5))
    assert p.index==2 and p.summary()['remaining']==2.48
    assert p.end==4 and p.details()['pending_stops']==[0]
    p.report("REACHED",dict(x=.998,y=0,z=.5))
    with pytest.raises(ValueError):
        p.resume('100','owner','map')
    p.feedback(dict(stationary=True,control_session='owner'))
    assert p.phase=='CHECKPOINT' and p.details()['targets']==[path[8],path[12]]
    for invalid in [('old','owner','map'),('100','other','map'),('100','owner','changed')]:
        with pytest.raises(ValueError):
            p.resume(*invalid)
    q=p.resume('100','owner','map')
    assert (q.start,q.end,q.speeds)==(4,12,(.45,.25))
    q.arm('200')
    q.report("REACHED",dict(x=2.2,y=0,z=.5))
    assert q.phase=='GOAL_MISSED'
    p.feedback(dict(stationary=True,control_session='owner',soft_estop=True))
    assert p.phase=='CONTROL_LOST'


def test_http_patrol_dispatches_one_leg_at_a_time(tmp_path):
    app = MAP_EDITOR.EditorAppState(maps_dir=str(tmp_path),routes_dir=str(tmp_path))
    x,y=np.mgrid[-1:3:.06,-1:1:.06]
    app.points=np.c_[x.ravel(), y.ravel(), np.zeros(x.size)]
    app.planning_cache=MAP_EDITOR.PlanningCache(app.points)
    status=dict(guard_reason="",motion_state=17,dryrun=False,usage_mode=1,
                control_session='token',stationary=True,chassis_claimed=True)
    pose=dict(x=0.,y=0.,z=.5)
    sent=[]
    bridge=object.__new__(MAP_EDITOR.Ros2EditorBridge)
    app.ros_bridge=bridge
    bridge._lock=threading.Lock()
    bridge._patrol=None
    bridge.get_live_state=lambda:dict(robot_pose=pose, odom_alive=True, bridge_alive=True,
                                      planner_subscribers=1,bridge_status=status)
    bridge.confirm_profile=lambda w,z,h,session,speeds: not status.update(
        pct_profile_id=MAP_EDITOR.profile_id(w,z,h,speeds))
    def publish(wps,patrol,**kwargs):
        sent.append(wps)
        patrol.arm(str(len(sent)))
        bridge._patrol=patrol
        return 1
    bridge.publish_path=publish
    server=MAP_EDITOR.create_http_server(app,host='127.0.0.1',port=0)
    thread=threading.Thread(target=server.serve_forever,daemon=True)
    thread.start()
    def post(action, **kw):
        url=f'http://127.0.0.1:{server.server_port}/api/'+action
        data=json.dumps(dict(control_session='token', **kw)).encode()
        with request.urlopen(request.Request(url,data,{'Content-Type':'application/json'}),timeout=4) as res:
            return json.load(res)
    try:
        path=[(i*.25,0.,0.) for i in range(9)]
        res=post('publish_path',waypoints=path,via=[4],checkpoints=[4],speeds=[.35,.20])
        assert res['published_points']==5 and sent==[path[:5]]
        pose['x']=1.
        bridge._patrol.report('REACHED',pose)
        bridge._patrol.feedback(status)
        assert bridge.patrol_details()['phase']=='CHECKPOINT' and len(sent)==1
        with pytest.raises(error.HTTPError):
            post('resume',stamp='old')
        assert post('resume',stamp='1',speeds=[.55,.40])['ok']
        assert sent==[path[:5],path[4:]] and bridge._patrol.speeds==(.35,.20)
        with pytest.raises(error.HTTPError):
            post('resume',stamp='1')
        assert len(sent)==2
    finally:
        server.shutdown()
        server.server_close()
        thread.join()


def test_patrol_pause_resume_and_speed_binding():
    path=[(0.,0.,0.),(.25,0.,0.),(.5,0.,0.),(.75,0.,0.)]
    patrol=MAP_EDITOR.Patrol(path,[2],[2],(.35,.25),'a',.5,'map')
    patrol.arm('43')
    patrol.report('TRACKING',None)
    patrol.observe(dict(x=.26,y=0,z=.5))
    patrol.phase='PAUSING'
    patrol.report('CONTROL_LOST',None)
    patrol.feedback(dict(stationary=True,control_session='a',paused_stamp='42'))
    assert patrol.phase=='PAUSING'
    patrol.feedback(dict(stationary=True,control_session='a',paused_stamp='43'))
    assert patrol.phase=='PAUSED'
    leg=patrol.resume('43','a','map')
    assert leg.start==1 and leg.end==2
    assert MAP_EDITOR.profile_id(path,[],.5,leg.speeds)!=MAP_EDITOR.profile_id(path,[],.5,(.35,.4))
    for invalid in ((.8,.2),(.45,.6),(.4,float('nan')),('bad',.25),[.2]):
        with pytest.raises(ValueError):
            MAP_EDITOR.cruise_limits(invalid)


def test_pause_cancels_only_selected_leg():
    node=object.__new__(BRIDGE.TwistToNavCmdBridge)
    node.path_stamp_ns=92
    node.route_session="token"
    node.mode_monitor=None
    node.paused_stamp=""
    sent=[]
    node._cancel_control=sent.append
    node._pause_callback(types.SimpleNamespace(data=91))
    assert not sent
    node._pause_callback(types.SimpleNamespace(data=92))
    assert sent==[92] and node.paused_stamp=="92"


def test_sim_checkpoint_requires_continue():
    import time
    sim=MAP_EDITOR.ClosedLoopRouteSimulator()
    def wait_until_stopped():
        for _ in range(200):
            state=sim.get_status()
            if not state['running']:
                return state
            time.sleep(.01)
        pytest.fail('simulation did not stop')
    try:
        sim.start([(0.,0.,0.),(.18,0.,0.),(.36,0.,0.)], checkpoints=[1])
        result=wait_until_stopped()
        assert result['motion_state']=='CHECKPOINT' and result['progress_s']==.18
        assert not result['finished'] and result['vx']==0
        sim.resume()
        assert wait_until_stopped()['finished']
        with pytest.raises(ValueError):
            sim.resume()
    finally:
        sim.stop(reset=True)


def test_pct_profile_detects_both_directions_and_rejects_vertical_jump():
    path = [(0., 0., 0.), (1., 0., 0.), (4., 0., 1.5), (5., 0., 1.5)]
    assert not MAP_EDITOR.gait_zones([(0.,0.,0.), (2.,0.,.03)],.5)
    for route in (path,path[::-1]):
        zones = MAP_EDITOR.gait_zones(route,.5)
        assert len(zones) == 1
        assert STAIR_PLANNER.find_active_stairwell_zone(2., 0., 1., zones)
        assert not STAIR_PLANNER.find_active_stairwell_zone(2., 0., 5., zones)
    with pytest.raises(ValueError):
        MAP_EDITOR.gait_zones([(0.,0.,0.), (0.,0.,1.)],.5)


def test_gait_uses_horizontal_ten_metre_relief_not_total_accumulation():
    zones = MAP_EDITOR.gait_zones
    for sign in (-1, 1):
        assert not zones([(0,0,0),(10,0,.50*sign)],.5)
        assert not zones([(0,0,0),(20,0,.8*sign)],.5)
        assert not zones([(0,0,0),(1.5,0,.38*sign)],.5)
        assert zones([(0,0,0),(10,0,.51*sign)],.5)
        # The path folds in XY. The elevation change must use horizontal arc.
        assert not zones([(0,0,0),(7,0,.28*sign),(7,7,.56*sign)],.5)
        path = [(0.,0.,0.), (10.,0.,0.), (13.,0.,1.2*sign), (17.,0.,1.2*sign)]
        sections = zones(path,.5)
        assert len(sections) == 1
        active = STAIR_PLANNER.find_active_stairwell_zone
        assert not active(4.,0.,.5,sections)
        assert active(9.6,0.,.5,sections)
        assert active(11.5,0.,.5+.60*sign,sections)
        assert not active(16.,0.,.5+1.2*sign,sections)
    # A summit within the window is visible even when its endpoints are level.
    assert zones([(0,0,0),(3,0,.9),(6,0,0)],.5)
    assert not zones([(i*.1,0.,.03*(-1)**i) for i in range(100)],.5)


def test_rough_pct_switches_without_net_rise_and_ignores_another_deck():
    x,y = np.mgrid[-1:9:.06,-1:1:.06]
    x,y = x.ravel(), y.ravel()
    z = .12*(((x>2.) & (x<2.55)) | ((x>3.) & (x<3.55)))
    pts = np.c_[x,y,z]
    cloud = np.vstack([pts, np.c_[x,y,np.full(len(x),3.)]]).astype("f")
    cache = MAP_EDITOR.PlanningCache(cloud)
    path = [(float(i),0.,0.) for i in range(8)]
    assert not MAP_EDITOR.gait_zones(path,.5)
    zones = MAP_EDITOR.gait_zones(path,.5,cache.pct())
    assert len(zones)==1 and zones[0]["kind"]=="rough"
    assert not MAP_EDITOR.gait_zones([(x,y,3.) for x,y,_ in path],.5,cache.pct())
    assert MAP_EDITOR.plan_pct(cache,[path[0],path[-1]])["validation"]["stats"]["terrain"][0]["kind"]=="rough"
    b = object.__new__(BRIDGE.TwistToNavCmdBridge)
    b.map_frame,b.stair_body_height,b.terrain,b.zone_adaptive_mode = "world",.5,cache.pct(),True
    b._profile_callback(types.SimpleNamespace(data=json.dumps(dict(frame_id="world",points=path))))
    assert b.pct_profile_id == MAP_EDITOR.profile_id(path,zones,.5)
    def at(x, previous_id=None):
        return BRIDGE.evaluate_zone_motion_profile((x,0.,.5), zones, (.55,.35,.55),
            (.15,.35,.55), BRIDGE.GAIT_AGILE_FLAT, previous_id=previous_id)
    assert at(0.)["target_gait"] == BRIDGE.GAIT_AGILE_FLAT
    assert at(1.8)["target_gait"] == BRIDGE.GAIT_AGILE_STAIR
    assert at(3.)["limits"][0] == .15
    assert at(6.)["target_gait"] == BRIDGE.GAIT_AGILE_FLAT
    near = zones[0]["x_max"]+.30
    assert not at(near)["in_stairwell"]
    assert at(near, zones[0]["id"])["in_stairwell"]
    # One isolated noisy column must not trigger an entire rough section.
    noisy = np.c_[x,y,.14*((abs(y)<.025)&(abs(x-3)<.3))]
    assert not MAP_EDITOR.gait_zones(path,.5,MAP_EDITOR.PlanningCache(noisy).pct())


def test_field_bridge_check_rejects_stale_blocked_and_missing_dryrun():
    data = dict(dryrun=True, guard_reason="")
    check = FIELD_DIAG.bridge_issues
    assert not check(data, .4, 5)
    assert check(data, 1.3, 5) and check(None, 0, 10)
    assert check(data, .4, 0) and check({}, 0, 10)
    assert check(dict(data, guard_reason="cloud_timeout"), .4, 5)
    assert check(dict(data, editor_estop=True), .4, 5)
    assert check(dict(data, dryrun=False), .4, 0)
    assert not check(dict(data, dryrun=False, motion_state=17), .4, 0)


def test_newer_peer_does_not_replace_field_data(tmp_path):
    field, peer = tmp_path / "field", tmp_path / "peer"
    field.mkdir()
    peer.mkdir()
    names = ["a.pcd", "a.stairwell_zones.json", "a.yaml"]
    for name in names:
        (field / name).write_text("field")
        os.utime(field / name, (1, 1))
        (peer / name).write_text("example")
    (peer / "b.pcd").write_text("new")
    app = MAP_EDITOR.EditorAppState.__new__(MAP_EDITOR.EditorAppState)
    app.maps_dir = app.routes_dir = str(field)
    app.map_search_dirs = app.route_search_dirs = [str(field), str(peer)]
    assert app.sync_maps_from_peers() == {"copied_maps": ["b.pcd"], "copied_routes": []}
    assert all((field / name).read_text() == "field" for name in names)
    assert (field / "b.pcd").read_text() == "new"


def test_narrow_floor_retry_preserves_wall_and_support_checks(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import scene

    def plan(data, start, goal):
        try:
            path = MAP_EDITOR.plan_pct(MAP_EDITOR.PlanningCache(data), [start,goal])["waypoints"]
            return [p[:2] for p in path], ""
        except ValueError as exc:
            return [], str(exc)

    for phase in (.002, .017, .032, .075):
        for kind in ("straight", "offset", "door"):
            cloud, _, start, goal, _ = scene(kind, 1., phase)
            path, error = plan(cloud, start, (*goal, -.5))
            assert not error and path[0] == pytest.approx(start[:2]) and path[-1] == pytest.approx(goal)
    for kind in ("straight", "door"):
        cloud, _, start, goal, _ = scene(kind, .48, .017)
        assert plan(cloud, start, (*goal, -.5))[1]
        # Nominal planning is narrower than the independent swept guard.
        cloud, _, start, goal, _ = scene(kind, .60, .017)
        result = MAP_EDITOR.plan_pct(MAP_EDITOR.PlanningCache(cloud), [start, (*goal, -.5)])
        stats = result["validation"]["stats"]
        assert stats["plan_half_width_m"] == .25
        assert stats["guard_half_width_m"] == .33
        assert stats["near_guard"] and "实时保护" in result["validation"]["warnings"][0]
        guard = GUARD.CollisionGuard()
        assert guard._swept(np.array([.4]), np.array([.32]), FORWARD, .1)
    cloud, _, start, goal, _ = scene("offset", 1., .017)
    # Removing floor support and closing the entire width must both veto.
    no_support = cloud[(cloud[:, 0] < 1.) | (cloud[:, 0] > 2.) | (cloud[:, 2] > -.4)]
    assert plan(no_support, start, (*goal, -.5))[1]
    wall = np.array([[1.5, y, 0.] for y in np.arange(-.5, .55, .04)])
    assert plan(np.vstack((cloud, wall)), start, (*goal, -.5))[1]


def test_rotation_sweeps_the_side_wall_before_a_quarter_turn(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import separation

    wall = (-2., .50, 2., 2.)
    assert separation(0., 0., math.radians(15.), wall) > .05
    assert separation(0., .10, 0., wall) > .06
    assert separation(0., .10, math.radians(10.), wall) < 0.
    assert separation(0., 0., math.radians(45.), wall) < 0.


def test_spline_probe_humble_and_reader_matching():
    probe = types.SimpleNamespace(spline_sub=object(),
                                  count_publishers=lambda topic: int(topic == "/planning/bspline"))
    assert FIELD_DIAG._spline_publisher_visible(probe)
    probe.count_publishers = lambda _: 0
    assert not FIELD_DIAG._spline_publisher_visible(probe)
    probe.spline_sub = types.SimpleNamespace(get_publisher_count=lambda: 1)
    assert FIELD_DIAG._spline_publisher_visible(probe)
    probe.count_publishers = lambda _: 1
    probe.spline_sub.get_publisher_count = lambda: 0
    assert not FIELD_DIAG._spline_publisher_visible(probe)


def test_pct_elbow_clearance_and_endpoints(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import oriented_scene, plan

    for width in (1., 1.15, 1.35):
        for right, degrees in ((False, 0), (True, 30), (False, 135), (True, 270)):
            points, _, a, b, _ = oriented_scene("corner", width, .017, degrees, right)
            route, error = plan(points, a, b)
            assert route and not error
            cache = MAP_EDITOR.PlanningCache(points)
            out = MAP_EDITOR.plan_pct(cache, [a, (*b, -.5)])
            assert out["validation"]["passed"] and not MAP_EDITOR.execution_route_error(cache, route)
            np.testing.assert_allclose(route, out["waypoints"], atol=.0002)
            np.testing.assert_allclose(route[0], a, atol=.0001)
            np.testing.assert_allclose(route[-1][:2], b, atol=.0001)
            edges = np.diff(np.asarray(route)[:, :2], axis=0)
            # All interior vertices are original PCT surface samples. No XY fillet.
            xy = np.asarray(route)[1:-1, :2]/.12
            np.testing.assert_allclose(xy, np.rint(xy), atol=1.e-4)
            assert not cache.pct().supported(route)
            assert np.max(np.linalg.norm(edges, axis=1)) <= .761


def test_bend_does_not_override_required_points_or_close_a_blocked_leg(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import scene, plan

    points, _, a, b, _ = scene("corner", 1., .017)
    pin = (1., .017, -.5)
    result = MAP_EDITOR.plan_pct(MAP_EDITOR.PlanningCache(points), [a,pin,(*b,-.5)])
    assert result["ok"] and any(math.dist(w, pin) < 1e-5 for w in result["waypoints"])
    wall = np.array([[x, .85, 0.] for x in np.arange(1.5, 2.51, .025)])
    assert plan(np.vstack([points, wall]), a, b)[1]
    floor_hole = (points[:, 1] > .6) & (points[:, 1] < 1.5) & (points[:, 2] < -.4)
    assert plan(points[~floor_hole], a, b)[1]


def test_editor_follows_oblique_turns_in_both_directions(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import plan

    # Two 1 m strips meet on the angle bisector. Keep the same arm lengths
    # and wall offsets while changing only the turn angle and its sign.
    for angle in (55, 60, 70, 75, 85, 95, 105, 110, 120):
        for sign in (-1, 1):
            theta = math.radians(sign * angle)
            v = np.array([math.cos(theta), math.sin(theta)])
            normal = np.array([-v[1], v[0]])
            cloud = []
            for h in [-.5, *np.arange(-.475, .5, .05), .5]:
                wall = abs(h) == .5
                count = 100 if wall else 65
                joint = np.array([-h * math.tan(theta/2), h])
                xy = np.vstack([np.linspace([-3., h], joint, count),
                                np.linspace(joint, 3.*v + h*normal, count)])
                cloud.append(np.c_[xy, np.full(len(xy), 0. if wall else -.5)])
            path, error = plan(np.vstack(cloud).astype(np.float32), (-2., 0., -.5), tuple(2.*v))
            assert path and not error, (angle, sign, error)
            edges = np.diff(np.asarray(path)[:, :2], axis=0)
            cache = MAP_EDITOR.PlanningCache(np.vstack(cloud))
            assert not MAP_EDITOR.execution_route_error(cache, path)
            assert not cache.pct().supported(path)
            assert np.max(np.linalg.norm(edges, axis=1)) <= .761
            np.testing.assert_allclose(path[-1][:2], 2.*v, atol=.0001)


def test_coupled_turns_keep_endpoints_and_avoid_the_divider(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import oriented_scene, plan, separation

    for kind, span, degrees, right in (
            ("chicane", .5, 0, False), ("chicane", 1.05, 45, True), ("chicane", 2.5, 15, True),
            ("hairpin", 1.05, 5, False), ("hairpin", 1.4, 75, True), ("hairpin", 3., 0, True)):
        points, walls, start, end, yaw = oriented_scene(kind, 1., .017, degrees, right, middle=span)
        path, error = plan(points, start, end)
        assert path and not error
        np.testing.assert_allclose(path[0], start, atol=.0001)
        np.testing.assert_allclose(path[-1][:2], end, atol=.0001)
        c, s = math.cos(yaw), math.sin(yaw)
        xy = np.asarray(path)[:, :2] @ [[c, -s], [s, c]]
        assert not MAP_EDITOR.PlanningCache(points).pct().supported(path)
        # Sweep the full guard rectangle over the SCAN rounded centerline.
        # An individual 12 cm grid hop does not prescribe chassis yaw.
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
        t = np.linspace(0., arc[-1], math.ceil(arc[-1]/.04)+1)
        window = np.minimum(np.minimum(t, .49), arc[-1]-t)
        u = t[:, None] + window[:, None]*np.linspace(-1., 1., 17)
        line = np.stack([np.interp(u, arc, q) for q in xy.T], axis=-1).mean(axis=1)
        edges = np.gradient(line, axis=0)
        headings = np.unwrap(np.arctan2(edges[:, 1], edges[:, 0]))
        assert np.max(np.abs(np.diff(headings))) < .27
        for a, b, theta in zip(line, line[1:], headings):
            assert min(separation(x, y, theta, wall) for x, y in np.linspace(a, b, 8)
                       for wall in walls) > 0.


def test_return_bend_cannot_bridge_a_wall_or_unsupported_floor(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import scene, plan

    points, _, a, b, _ = scene("hairpin", 1., .017, middle=1.6)
    wall = np.array([[x, .82, .0] for x in np.arange(1.5, 2.51, .025)])
    assert plan(np.vstack((points, wall)), a, b)[1]
    hole = (points[:, 1] > .40) & (points[:, 1] < 1.22) & (points[:, 2] < -.4)
    assert plan(points[~hole], a, b)[1]


def test_landing_has_turn_clearance_and_grade_monotone_in_both_directions(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_landing import route_for, stair_scene

    for depth in (1.2, 1.6, 2.):
        points, _, zone = stair_scene(depth, steps=True)
        for down in (False, True):
            route, err = route_for(points, zone, down)
            assert route and not err
            x, y, z = np.asarray(route).T
            assert np.all(np.diff(z) * (-1 if down else 1) >= -1e-5)
            # PCT minimizes cost, so a deep landing need not be traversed
            # to its exact midpoint. Keep clearance to the divider and end wall.
            assert 4.45 <= x.max() <= 4.+depth-.45
            between = (y > .10) & (y < 1.50)
            assert between.any() and np.all(x[between] > 4.)
            assert np.allclose(z[between], 1.5, atol=.03)


def test_landing_cannot_bridge_a_wall_or_unsupported_floor(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_landing import route_for, stair_scene

    points, _, zone = stair_scene(1.6, steps=True)
    wall = np.array([[x, .8, z] for x in np.arange(4., 5.61, .04) for z in np.arange(1.5, 2.9, .04)])
    hole = ((points[:, 1] > .32) & (points[:, 1] < 1.28) &
            (points[:, 0] >= 4.) & (points[:, 2] <= 1.6))
    for scene in (np.vstack((points, wall)), points[~hole]):
        for down in (False, True):
            path, error = route_for(scene, zone, down)
            assert error and not path


def test_stair_correction_never_invents_rotation_or_overrides_braking():
    guard = GUARD.CollisionGuard()
    guard.update_pose(ZERO, 0.)
    target = (.15, 0., .4)
    ramp = (.05, 0., .15)
    guard.observe(np.array([[.545, 0., 0.]]), 1., 1., 0.)
    assert guard.check(1., target, ZERO, True) == "obstacle"
    only = BRIDGE.stair_heading_only
    assert only(guard, 1., target, ramp, ZERO, ZERO) == (0., 0., .15)
    assert only(guard, 1., target, ramp, FORWARD, ZERO) is None
    assert only(guard, 1., target, ramp, ZERO, FORWARD) is None
    assert only(guard, 1., target, (.04, 0., -.15), ZERO, ZERO) is None
    assert only(guard, 1., (.15, 0., 0.), ramp, ZERO, ZERO) is None
    assert only(guard, 1., (.15, .3, .4), ramp, ZERO, ZERO) is None
    assert only(guard, 1.5, target, ramp, ZERO, ZERO) is None
    # A point outside the current footprint but inside a rotating corner.
    guard.observe(np.array([[.51, -.25, 0.]]), 2., 2., 0.)
    assert only(guard, 2., target, ramp, ZERO, ZERO) is None


@pytest.fixture
def tread_scene():
    from sim_m20_landing import stair_scene
    from m20_stair_terrain import build_flights
    points, _, zone = stair_scene(1.2, steps=True)
    route = [(1., 0., 0.), (4., 0., 1.5), (4., 1.6, 1.5), (1., 1.6, 3.)]
    g = GUARD.CollisionGuard()
    g.zone_id = zone["id"]
    g.flights = build_flights(points, route, [zone], .50)
    assert len(g.flights) == 2
    return g, points, zone, route


def test_stair_prior_requires_surveyed_width_and_continuity(tread_scene):
    from m20_stair_terrain import build_flights
    g, points, zone, route = tread_scene
    for cloud in (None, points[np.abs(points[:, 1]) < .10],
                  points[np.abs(points[:, 0]-2.) > .30], points + [0., 0., .30]):
        assert not build_flights(cloud, route, [zone], .50)
    assert not build_flights(points, route[::-1], [zone], .50)
    assert not build_flights(points, route, [zone, zone], .50)
    assert not build_flights(points, route, [], .50)


def _stair_sensor_pose(roll, pitch, yaw):
    # Independent rotation reference for the stock ARM64 image (NumPy, no SciPy).
    # Fixed-axis xyz: R = Rz(yaw) Ry(pitch) Rx(roll). ROS quaternion order is xyzw.
    cr, cp, cy = np.cos((roll, pitch, yaw))
    sr, sp, sy = np.sin((roll, pitch, yaw))
    matrix = (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
              @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
              @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))
    half = np.array([roll, pitch, yaw]) / 2
    cr, cp, cy = np.cos(half)
    sr, sp, sy = np.sin(half)
    return matrix, (sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy,
                    cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy)


def stair_scan(g, points, t=1., lag=0., yaw=0., pitch=-.42, roll=.09):
    # Construct a scan as seen by a tilted chassis, including both wheel tracks.
    matrix, quaternion = _stair_sensor_pose(roll, pitch, yaw)
    pos = np.array([1.8, 0., .90])
    g.update_pose(tuple(pos), yaw, quaternion, t-lag)
    local = (points-pos) @ matrix
    g.observe(local, t, t, 0.)


def test_stair_compensates_pitch_and_roll_and_requires_current_route(tread_scene):
    g, points, _, _ = tread_scene
    stair_scan(g, points)
    assert g.up_limit(1., .70, .15) == .70
    assert g.matches > 20 and not g.extra_hits and g.stays_centered()
    assert g.check(1., (.70, 0., 0.), ZERO, True) == ""
    assert g.check(1., (.70, 0., 0.), ZERO, False) == "obstacle"
    assert g.up_limit(1.2, .70, .15) == .15
    g.zone_id = "other"
    assert g.up_limit(1., .70, .15) == .15
    assert g.check(1., (.70, 0., 0.), ZERO, True) == "obstacle"
    g.flights = []
    assert g.check(1., (.70, 0., 0.), ZERO, True) == "obstacle"


@pytest.mark.parametrize("mode", ["missing", "late", "edge", "short", "turn", "biased"])
def test_stair_no_boost_on_weak_or_inconsistent_returns(tread_scene, mode):
    g, p, _, _ = tread_scene
    if mode == "missing":
        g.flights = []
    if mode == "edge":
        p = p[p[:, 1] > .05]
    if mode == "short":
        p = p[p[:, 0] < 2.58]
    if mode == "biased":
        p = p + [0., 0., .18]
    stair_scan(g, p, lag=.09 if mode == "late" else 0., yaw=.40 if mode == "turn" else 0.)
    assert g.up_limit(1., .70, .15) == .15


@pytest.mark.parametrize("hit", [(2.50, .01, .93), (2.60, .06, 1.30), (2.60, .02, .87)])
def test_stair_unmapped_objects_survive_matching_and_memory(tread_scene, hit):
    g, points, _, _ = tread_scene
    stair_scan(g, np.vstack([points, hit]))
    assert g.extra_hits == 1
    assert g.check(1., (.70, 0., 0.), ZERO, True) == "obstacle"
    stair_scan(g, points, 5.)
    assert g.check(5., (.15, 0., 0.), (.70, 0., 0.), True) == "obstacle"
    assert g.check(5.01, (.70, 0., 0.), ZERO, True) == ""

def test_pct_persistent_cache_identity_and_corruption(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path))
    cloud = _build_synthetic_two_floor_cloud()
    first = MAP_EDITOR.PlanningCache(cloud).pct()
    assert not first.cache_hit
    files = list(tmp_path.rglob("*.pct"))
    assert len(files) == 1
    second = MAP_EDITOR.PlanningCache(cloud.copy()).pct()
    assert second.cache_hit and first.raw == second.raw
    files[0].write_bytes(b"interrupted")
    assert not MAP_EDITOR.PlanningCache(cloud).pct().cache_hit
    assert not MAP_EDITOR.PlanningCache(cloud[:-1]).pct().cache_hit


def _passage(roof_z, half_width=3., slope=0.):
    x,y = np.mgrid[-3:3.01:.06,-2:2.01:.06]
    floor = np.c_[x.ravel(),y.ravel(),(slope*x-.5).ravel()]
    lintel = floor[(abs(floor[:,0]) < .8) & (abs(floor[:,1]) < half_width)].copy()
    lintel[:,2] += roof_z
    return np.vstack([floor,lintel]).astype("f")


@pytest.mark.parametrize("gap", [.40, .57, .65, .66, .70, .81])
def test_pct_flat_roof_requires_full_envelope(gap):
    cache = MAP_EDITOR.PlanningCache(_passage(gap), envelope=MAP_EDITOR.DESKTOP)
    taps = [(-2.,0.,-.5),(2.,0.,-.5)]
    if gap <= .65:
        with pytest.raises(ValueError):
            MAP_EDITOR.plan_pct(cache, taps)
        return
    route = MAP_EDITOR.plan_pct(cache,taps)
    assert route["validation"]["stats"]["roof_min_m"] == pytest.approx(gap)
    assert np.allclose(np.asarray(route["com_waypoints"])[:,2],0.)
    assert np.allclose(np.asarray(route["waypoints"])[:,2],-.50)


def test_pct_headroom_soft_cost_and_no_profile_leak(tmp_path, monkeypatch):
    from m20_pct import UNCALIBRATED
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path))
    taps = [(-2.,0.,-.5),(2.,0.,-.5)]
    cloud = _passage(.70)
    sim = MAP_EDITOR.PlanningCache(cloud,envelope=MAP_EDITOR.DESKTOP)
    path = MAP_EDITOR.plan_pct(sim,taps)["waypoints"]
    unverified = MAP_EDITOR.PlanningCache(cloud,envelope=UNCALIBRATED)
    assert not unverified.pct().cache_hit
    with pytest.raises(ValueError):
        MAP_EDITOR.plan_pct(unverified,taps)
    assert MAP_EDITOR.execution_route_error(unverified,path)
    side = MAP_EDITOR.PlanningCache(_passage(.68,.60),envelope=MAP_EDITOR.DESKTOP)
    detour = MAP_EDITOR.plan_pct(side,taps)["waypoints"]
    assert max(abs(q[1]) for q in detour) > .60
    grade = MAP_EDITOR.PlanningCache(_passage(.70,slope=.20),envelope=MAP_EDITOR.DESKTOP)
    assert MAP_EDITOR.execution_route_error(grade,[(-1.,0.,-.70),(1.,0.,-.30)])


def test_low_lintel_on_flat_approach_to_stairs_remains_blocked():
    x,y = np.mgrid[-1:3:.08,-1:1:.08]
    floor = np.c_[x.ravel(),y.ravel(),np.clip(.5*x,0.,1.).ravel()]
    cloud = np.vstack([floor,[-.32,0.,.70]]).astype("f")
    cache = MAP_EDITOR.PlanningCache(cloud,envelope=MAP_EDITOR.DESKTOP)
    start = [(-1.,0.,0.),(0.,0.,0.)]
    assert not MAP_EDITOR.execution_route_error(cache,start)
    assert "楼梯步态" in MAP_EDITOR.execution_route_error(cache,start+[(2.,0.,1.)])


def test_pct_raw_profile_veto_survives_height_smoothing(monkeypatch):
    cache = MAP_EDITOR.PlanningCache(_passage(.70),envelope=MAP_EDITOR.DESKTOP)
    level = [(-1.,0.,-.50),(1.,0.,-.50)]
    high = [(-1.,0.,-.445),(1.,0.,-.445)]
    monkeypatch.setattr(cache.pct(), "profiles", lambda points:(high,level))
    with pytest.raises(ValueError,match="机身通道"):
        MAP_EDITOR.plan_pct(cache, level)
    monkeypatch.setattr(cache.pct(), "profiles", lambda points:(level,high))
    assert MAP_EDITOR.plan_pct(cache,level)["waypoints"] == level


def test_pct_local_estimate_flat_ramp_and_layers():
    x,y = np.mgrid[-3:3.01:.06,-2:2.01:.06]
    for slope in (0., .04, .15):
        for seed in range(5):
            noise = np.random.default_rng(seed).normal(0,.012,x.shape)
            ground = np.c_[x.ravel(),y.ravel(),(slope*x+noise).ravel()]
            both = np.vstack([ground,ground+[0.,0.,3.]]).astype('f')
            cache = MAP_EDITOR.PlanningCache(both)
            for z in (0.,3.):
                taps = [(-2.,0.,z-2*slope),(2.,0.,z+2*slope)]
                before,filtered = cache.pct().profiles(taps)
                plan = MAP_EDITOR.plan_pct(cache,taps)
                result = plan["waypoints"]
                # The original measured and locally filtered profiles must
                # agree in XY. A second search can choose a new flat path.
                assert np.allclose(np.array(before)[:,:2],np.array(filtered)[:,:2])
                assert np.allclose(np.array(result)[[0,-1],:2],np.array(taps)[:,:2])
                fit = plan["validation"]["stats"]["flat_search"]
                if slope:
                    assert fit["passes"]==1 and not fit["planes"]
                    assert np.allclose(np.array(before)[:,:2],np.array(result)[:,:2])
                else:
                    assert 2<=fit["passes"]<=3 and len(fit["planes"])==1
                    assert np.allclose(np.array(result)[:,1],0.)
                assert np.max(abs(np.array(filtered)[:,2]-np.array(before)[:,2])) < .061
                assert abs(result[-1][2]-result[0][2]-4*slope) < .04
                if slope == 0.:
                    assert np.std(np.array(result)[:,2]) < .008
                    assert not MAP_EDITOR.gait_zones(result,.50)


def test_machine_half_widths(tmp_path, monkeypatch):
    from m20_pct import _half_widths
    config = tmp_path/"footprint.json"
    monkeypatch.setenv("M20_FOOTPRINT_FILE", str(config))
    widths = dict(measured_half_width_m=.16, plan_half_width_m=.18, guard_half_width_m=.22)
    config.write_text(json.dumps(widths))
    assert _half_widths() == (.18, .22)
    for bad in (dict(measured_half_width_m=.21), dict(guard_half_width_m=.17),
                dict(plan_half_width_m=.17), dict(plan_half_width_m=math.nan)):
        config.write_text(json.dumps({**widths, **bad}))
        with pytest.raises(ValueError):
            _half_widths()


def test_m20_envelope_requires_local_verification(tmp_path,monkeypatch):
    from m20_pct import machine_envelope, UNCALIBRATED
    config = tmp_path/"walking.json"
    monkeypatch.setenv("M20_CLEARANCE_FILE", str(config))
    measured = dict(verified_walking=True, peak_height_m=.60, peak_above_base_m=.12, margin_m=.08)
    try:
        machine_envelope.cache_clear()
        config.write_text(json.dumps(measured))
        profile = machine_envelope()
        assert profile.minimum == .70 and profile.above_base == pytest.approx(.20)
        assert profile.source == "measured"
        for bad in (dict(verified_walking=False),dict(peak_height_m=.50),dict(margin_m=-.01),
                    dict(peak_above_base_m=.35),dict(peak_height_m=math.nan)):
            machine_envelope.cache_clear()
            config.write_text(json.dumps({**measured,**bad}))
            with pytest.raises(ValueError):
                machine_envelope()
        monkeypatch.delenv("M20_CLEARANCE_FILE")
        assert machine_envelope() == UNCALIBRATED
    finally:
        machine_envelope.cache_clear()


def test_guard_ceiling_only_with_verified_level_flat_gait():
    g = GUARD.CollisionGuard()
    g.update_pose(ZERO,0.,(0.,0.,0.,1.),1.)
    g.observe(np.array([[.65,0.,.21]]),1.,1.,0.)
    assert g.check(1.,FORWARD,ZERO) == "obstacle"
    g.flat_top = .16
    assert g.check(1.,FORWARD,ZERO) == "obstacle"
    g.flat_confirmed = True
    assert not g.check(1.,FORWARD,ZERO)
    assert g.check(1.,FORWARD,ZERO,True) == "obstacle"
    g.update_pose(ZERO,0.,(0.,math.sin(.07),0.,math.cos(.07)),1.1)
    assert g.check(1.1,FORWARD,ZERO) == "obstacle"
    g.update_pose(ZERO,0.,(0.,0.,0.,1.),1.2)
    g.observe(np.array([[.65,0.,.11]]),1.2,1.2,0.)
    assert g.check(1.2,FORWARD,ZERO) == "obstacle"


def test_settling_waits_for_real_samples_and_restarts_on_stair_exit():
    gate = BRIDGE.GaitSettling()
    def see(t, target=0x1001, match=True, stopped=True, height=.565, z=-.05, vz=.01, sample=None):
        stamp = t if sample is None else sample
        return gate.step(t, target, match, stopped, stamp, height, stamp, z, vz)
    assert see(0.) == "gait_settling"
    for i in range(1,9):
        assert see(i*.1, sample=0.) == "gait_settling"
    for i in range(9,14):
        assert see(i*.1) == "gait_settling"
    assert see(1.4, vz=-.45) == "gait_settling"
    for i in range(15,20):
        assert see(i*.1) == "gait_settling"
    assert see(2.,height=.52) == "gait_settling"
    for i in range(21,26):
        assert see(i*.1, height=.52) == "gait_settling"
    assert see(2.61, height=.52) == ""
    assert see(3., stopped=False) == ""
    assert see(3.1,0x3003,False) == "gait_switching"
    for i in range(32,40):
        see(i*.1,0x3003,height=.44)
    assert gate.ready
    assert see(4.) == "gait_settling"
    assert see(11.,height=None) == "gait_timeout"


def test_bridge_discards_old_twists_until_stable_and_latches_actual_cloud_loss():
    b = object.__new__(BRIDGE.TwistToNavCmdBridge)
    b.__dict__.update(yaml.safe_load(open(os.path.join(CONFIG_DIR,"nav_cmd_bridge.yaml")))["twist_to_nav_cmd_bridge"]["ros__parameters"])
    ns=types.SimpleNamespace
    b.get_logger=lambda:ns(info=lambda *a,**k:None,warning=lambda *a,**k:None,error=lambda *a,**k:None)
    b.clock_guard=ns(fault=False)
    b.gait_sm=BRIDGE.GaitSwitchStateMachine(b.target_gait)
    b.settling=BRIDGE.GaitSettling()
    b.active_gait=0x3002
    b.motion_state=17
    b.reported_height=.44
    b.mode_monitor=None
    b.guard=BRIDGE.CollisionGuard()
    b.guard.update_pose((0.,0.,0.),0.)
    b.dryrun=b.estop_wait_new_path=b.odom_jump_fault=b.awaiting_spline=False
    b.hard_estop_active=b.soft_estop_active=b.editor_estop_active=False
    b.in_stairwell=b._was_nonzero_cmd=False
    b.flat_zone_gait_code=BRIDGE.parse_gait_code(b.flat_zone_gait)
    b.stairwell_zones=[]
    b.active_stairwell_zone_id=""
    b.stair_zone_margin_z=.35
    b.has_motion_info=b.require_live_odom=True
    b.latest_odom_xyz=b.measured_vel=(0.,0.,0.)
    b.odom_vz=b.latest_odom_stamp_lag=b.last_tick_mono=0.
    b.current_out=(.3,0.,0.)
    requests=[]
    b._publish_gait=requests.append
    def tick(t, cloud=True, cmd=True):
        b.motion_info_mono=b.latest_odom_mono=t
        if cloud:
            b.guard.observe(np.array([[1.6,.0,.0]]),t,t,0.)
        if cmd:
            b.latest_cmd=(.35,0.,0.)
            b.has_cmd=True
            b.last_cmd_mono=t
        return b._compute_safe_command(t)
    assert tick(.1)==(0.,0.,0.) and not requests
    assert tick(.2)==(0.,0.,0.) and requests==[0x1001]
    assert b.guard_reason=="gait_switching"
    b.active_gait=0x1001
    b.reported_height=.56
    for i in range(3,9):
        assert tick(i/10.)==(0.,0.,0.) and b.guard_reason=="gait_settling"
    assert tick(.91)==(0.,0.,0.) and b.settling.ready
    assert tick(1.,cmd=False)==(0.,0.,0.)
    assert tick(1.1)[0]>0.
    b._was_nonzero_cmd=True
    assert tick(1.5,cloud=False)==(0.,0.,0.)
    assert b.estop_wait_new_path and b.odom_fault_reason=="cloud_timeout"
    assert tick(1.6)==(0.,0.,0.) and b.estop_wait_new_path


def test_guard_hit_reports_capture_and_current_body_offset():
    g = GUARD.CollisionGuard()
    g.update_pose(ZERO, 0.)
    g.observe(np.array([[.5, .01, -.34], [.80, .10, -.11]]), 1., 1.05, .05)
    assert g.check(1.05, (.01, 0., 0.), FORWARD) == "obstacle"
    assert g.last_hit == dict(x=.8, y=.1, z=-.11, age_s=.05, latest=True, source="measured")
    g.update_pose((.18, 0., 0.), 0.)
    g.observe(np.array([[1., .9, 0.]]), 2., 2., 0.)
    assert g.check(2., FORWARD, ZERO) == "obstacle"
    assert g.last_hit == dict(x=.62, y=.1, z=-.11, age_s=1., latest=False, source="command")
    assert g.check(2.4, FORWARD, ZERO) == "cloud_timeout" and g.last_hit is None
    g.observe(np.array([[1., .9, 0.]]), 5.1, 5.1, 0.)
    assert not g.check(5.1, FORWARD, ZERO) and g.last_hit is None


def test_guard_extra_stair_hit_and_empty_raw():
    g = GUARD.CollisionGuard()
    g.update_pose(ZERO, 0.)
    g.observe(np.array([[3., 0., 0.]]), 1., 1., 0.)
    g.frames[-1] = (*g.frames[-1][:4], np.array([[.56, .12, -.38]]))
    assert g.check(1., FORWARD, ZERO, True) == "obstacle"
    assert g.last_hit["source"] == "stair_gap" and g.last_hit["x"] == .56
    assert g.check(1., FORWARD, ZERO) == "obstacle"
    assert g.last_hit["source"] == "command" and g.last_hit["z"] == -.38


def test_planning_cpu_keeps_live_control_separate(monkeypatch):
    monkeypatch.setenv("M20_IDLE_PLAN_CPU", "6")
    calls = []
    monkeypatch.setattr(os, "sched_getaffinity", lambda pid: {0, 1}, raising=False)
    monkeypatch.setattr(os, "sched_setaffinity", lambda pid, cpus: calls.append((pid,cpus)), raising=False)
    b = dict(chassis_claimed=False, waiting_for_route=False, cmd_out=[0.]*3)
    live = dict(bridge_alive=True, bridge_status=b, patrol=None)
    app = types.SimpleNamespace(dispatch_lock=threading.Lock(),
                                ros_bridge=types.SimpleNamespace(get_live_state=lambda: live))
    cache = types.SimpleNamespace(onboard=True)
    with pytest.raises(RuntimeError):
        with MAP_EDITOR.planning_cpu(app, cache):
            assert app.dispatch_lock.locked()
            raise RuntimeError("test")
    assert not app.dispatch_lock.locked() and calls == [(0, {6}), (0, {0, 1})]
    calls.clear()
    b.update(chassis_claimed=True, waiting_for_route=True)
    with MAP_EDITOR.planning_cpu(app, cache):
        assert calls == [(0, {6})]
    calls.clear()
    for phase in ("TRACKING", "PAUSED", "PENDING", "UNCONFIRMED", "CHECKPOINT"):
        live["patrol"] = dict(phase=phase)
        with MAP_EDITOR.planning_cpu(app, cache):
            assert not calls
    live.update(patrol=None, bridge_alive=False)
    with MAP_EDITOR.planning_cpu(app, cache):
        assert not calls
    live.update(bridge_alive=True)
    b.update(cmd_out=[.1,0.,0.])
    with MAP_EDITOR.planning_cpu(app, cache):
        assert not calls
    cache.onboard = False
    with MAP_EDITOR.planning_cpu(app, cache):
        assert not app.dispatch_lock.locked() and not calls


def test_batch_surface_check_matches_scalar_on_overlap_and_gap():
    t = MAP_EDITOR.Tomogram.__new__(MAP_EDITOR.Tomogram)
    t.cells = np.array([[x, y, z, 0, label] for y in (-1, 0, 1) for x in range(-10, 501)
                        for z, label in ((0., 1 if x < 465 else 2), (.24, 3), (2., 4))], dtype='f')
    t.xyz = t.cells[:, :3].copy()
    t.xyz[:, :2] *= MAP_EDITOR.RES
    t.row_y = np.ascontiguousarray(t.cells[:, 1], dtype=np.float64)
    t.columns = (t.cells[:, 1].astype(np.int64) << 20) + t.cells[:, 0].astype(np.int64)

    def scalar(path):
        common = None
        for k, (a, b) in enumerate(zip(path,path[1:]), 1):
            for x, y, z in np.linspace(a, b, 1 + math.ceil(math.dist(a, b)/.10)):
                ids, _ = t._near(x, y, .135)
                labels = set(t.cells[ids[np.abs(t.xyz[ids, 2]-z) <= .16], 4])
                common = labels if common is None else common & labels
                if not common:
                    return f"段 {k} 在 ({x:.2f}, {y:.2f}) 附近缺少连续可通行表面"
        return ""
    for z in (0., .12, .24, 2., -.2):
        path = [[-.5,0.,z], [54.,0.,z], [59.,.1,z]]
        assert t.supported(path) == scalar(path)
    path = [[0.,0.,0.], [0.,0.,0.], [0.,.3,0.]]
    assert t.supported(path) == scalar(path)


def _guard_sample(guard, t, points, heads=(False,), synced=True, at=ZERO):
    guard.update_pose(at, 0., (0., 0., 0., 1.), t if synced else None)
    guard.observe(np.array(points), t, t, 0., None if heads is None else np.array(heads))


@pytest.mark.parametrize("rear", [False, True])
def test_isolated_return_requires_positive_clearance_and_rearms(rear):
    g = GUARD.CollisionGuard()
    sign = -1 if rear else 1
    velocity = (.55*sign, 0., 0.)
    hit = [(sign*.72, 0., -.013)]
    _guard_sample(g, 1., hit, [rear])
    assert g.check(1., velocity, ZERO) == "obstacle"
    for i in range(1, 10):
        t = 1. + .1*i
        _guard_sample(g, t, [(sign*1.4, 0., -.013)], [rear])
        assert g.check(t, velocity, ZERO) == ("obstacle" if i < 8 else "")
    assert g.cleared_count == 1
    assert g.check(t, velocity, ZERO, stair=True) == "obstacle"
    _guard_sample(g, 2., hit, [rear])
    assert g.check(2., velocity, ZERO) == "obstacle"
    assert g.last_hit["latest"]
    g.update_pose((1., 0., 0.), 0.)
    assert not g.frames and not g._head_by_frame and not g._cleared


@pytest.mark.parametrize("reason", ["surface", "repeat", "blind", "rear_ray", "no_ring",
                                    "unsynced", "two_votes", "short_ray", "disabled",
                                    "unmatched_hit", "outside_beam", "stair_zone"])
def test_ambiguous_hits_remain_in_guard_memory(reason):
    g = GUARD.CollisionGuard(isolated_hold=0. if reason == "disabled" else .8)
    hit = [(.72, 0., -.013)]
    if reason == "surface":
        hit.append((.72, .06, -.013))
    _guard_sample(g, 1., hit, [False]*len(hit), reason != "unmatched_hit")
    assert g.check(1., FORWARD, ZERO) == "obstacle"
    if reason == "stair_zone":
        g.zone_id = "landing"
    for i in range(1, 14):
        t = 1. + .1*i
        heads = None if reason == "no_ring" else [reason == "rear_ray"]
        point = (1.40, 0., -.013)
        if reason == "blind" or (reason == "two_votes" and i < 12):
            point = (1.40, .6, -.013)
        if reason == "outside_beam":
            point = (1.40, .1, -.013)
        if reason == "repeat" and i == 3:
            point = (.73, .03, -.013)
        if reason == "short_ray":
            point = (.79, 0., -.013)
        _guard_sample(g, t, [point], heads, reason != "unsynced")
        assert g.check(t, FORWARD, ZERO) == "obstacle"
    assert g.cleared_count == 0


def test_head_ids_only_for_known_xyzirt_layout():
    ns = types.SimpleNamespace
    msg = ns(point_step=26, width=3, is_bigendian=False, data=bytearray(78),
             fields=[ns(name="ring", offset=16, datatype=4, count=1),
                     ns(name="timestamp", offset=18, datatype=8, count=1)])
    rings = np.ndarray((3,), "<u2", msg.data, 16, (26,))
    rings[:] = [0, 95, 96]
    assert GUARD.scan_heads(msg).tolist() == [False, False, True]
    rings[-1] = 192
    assert GUARD.scan_heads(msg) is None
    msg.point_step = 12
    assert GUARD.scan_heads(msg) is None


def test_late_pose_can_verify_flat_scan_without_delaying_stop_or_refreshing_it():
    g = GUARD.CollisionGuard()
    g.update_pose(ZERO, 0., (0., 0., 0., 1.), .90)
    for i in range(10):
        t = 1. + .1*i
        points = np.array([(.72 if i == 0 else 1.4, 0., -.013)])
        g.observe(points, t, t, 0., np.array([False]))
        assert not g.cloud_synced
        if i == 0:
            assert g.check(t, FORWARD, ZERO) == "obstacle"
        g.update_pose(ZERO, 0., (0., 0., 0., 1.), t)
        assert g.cloud_synced and len(g.frames) == i+1
        assert g.frames[-1][0] == t
        assert g.check(t, FORWARD, ZERO) == ("obstacle" if i < 8 else "")
    assert g.cleared_count == 1
    assert g.health(t+.40) == "cloud_timeout"


@pytest.mark.parametrize("gait,stairs,forward,expected", [
    (BRIDGE.GAIT_STANDARD_BASIC, False, .55, .1),
    (BRIDGE.GAIT_AGILE_FLAT, False, .15, .1),
    (BRIDGE.GAIT_STANDARD_BASIC, True, .4, 0.),
    (BRIDGE.GAIT_AGILE_STAIR, False, .4, 0.),
    (BRIDGE.GAIT_STANDARD_BASIC, False, 0., 0.),
    (None, False, .55, 0.),
])
def test_moving_corrections_preserve_proportion_only_on_flat(gait, stairs, forward, expected):
    args = (.50, .22, .55, "lift", .04, forward, gait, stairs)
    assert BRIDGE.tracking_axis(.1, *args) == expected
    assert BRIDGE.tracking_axis(-.1, *args) == -expected
    assert BRIDGE.tracking_axis(.01, *args) == 0.
    assert BRIDGE.tracking_axis(.23, *args) == (.23 if expected else .50)
    assert BRIDGE.tracking_axis(.8, *args) == .55
    assert BRIDGE.tracking_axis(float("nan"), *args) == 0.


def test_rear_clearance_accepts_distant_wall_but_never_a_clamped_beam():
    for distance in (3.5, 5.3):
        g = GUARD.CollisionGuard()
        _guard_sample(g, 1., [(-.48, 0., -.013)], [True])
        spin = (0., 0., .55)
        assert g.check(1., spin, ZERO) == "obstacle"
        for i in range(1, 11):
            _guard_sample(g, 1.+i*.1, [(-distance, 0., -.013)], [True])
        assert g.check(2., spin, ZERO) == ("" if distance < 5.2 else "obstacle")
