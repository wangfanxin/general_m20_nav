"""Live M20 navigation. BIEVR owns odometry and the editor owns mission start."""

import os
import subprocess
import sys
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value):
    return str(value).lower() in ("1", "true", "yes", "on")


def _resolve_writable_dir(preferred, fallback):
    try:
        os.makedirs(preferred, exist_ok=True)
        return preferred
    except OSError:
        os.makedirs(fallback, exist_ok=True)
        return fallback


def _setup(context):
    scan_share = get_package_share_directory("scan_planner")

    planner_yaml = os.path.join(scan_share, "config", "planner.yaml")
    planner_m20_yaml = os.path.join(scan_share, "config", "planner_m20.yaml")
    controllers_yaml = os.path.join(scan_share, "config", "controllers.yaml")
    cloud_filter_yaml = os.path.join(scan_share, "config", "m20_cloud_filter.yaml")
    nav_bridge_yaml = os.path.join(scan_share, "config", "nav_cmd_bridge.yaml")
    step1_yaml_path = os.path.join(scan_share, "config", "step1_navigation.yaml")

    with open(step1_yaml_path, "r", encoding="utf-8") as handle:
        cfg = yaml.safe_load(handle).get("step1_navigation", {})

    real_cfg = cfg["real_robot"]
    use_sim_time = _as_bool(LaunchConfiguration("use_sim_time").perform(context))
    navi_mode = int(real_cfg["navi_mode"])
    pcd_map_file = LaunchConfiguration("pcd_map_file").perform(context)
    if not os.path.isfile(pcd_map_file):
        raise RuntimeError("Select an existing BIEVR PCD with pcd_map_file")
    body_height = float(LaunchConfiguration("body_height").perform(context) or real_cfg["body_height"])
    map_frame_id = real_cfg.get("planner_frame_id", "world")
    common = {"use_sim_time": use_sim_time}
    actions = []
    marker = os.path.splitext(pcd_map_file)[0] + ".localization.json"
    planner_param_files = [planner_yaml]
    if os.path.isfile(planner_m20_yaml):
        planner_param_files.append(planner_m20_yaml)
    # Resolve the same per-machine footprint as the editor and the bridge.
    sys.path.insert(0, os.path.normpath(os.path.join(scan_share, "../../lib/scan_planner")))
    try:
        from m20_pct import PLAN_HALF_WIDTH
    finally:
        sys.path.pop(0)
    planner_param_files.append({"grid_map.double_cylinder_radius": PLAN_HALF_WIDTH})

    topics = real_cfg.get("topics", {})
    root = os.environ.get("M20_BIEVR_HOME", "/ws/m20-bievr")
    with open(os.path.join(root, "mapper", "m20.yaml"), encoding="utf8") as cfg:
        calib = yaml.safe_load(cfg)
    angles = [calib[key] for key in ("front_tilt_deg", "rear_tilt_deg")]
    if not all(len(a)==2 for a in angles):
        raise ValueError("Missing M20 head calibration")
    sync_params = {"sync_dual_heads": True,
                   "lidar_to_imu_ms": float(calib["lidar_to_imu_ms"]),
                   "head_tilt_deg": [float(x) for a in angles for x in a]}
    m20_lidar = topics.get("m20_merged_lidar", "/LIDAR/POINTS")
    filtered_lidar = topics.get("filtered_lidar", "/m20/lidar/points_filtered")
    raw_imu_topic = topics.get("raw_imu", "/IMU")
    imu_relay_arg = LaunchConfiguration("enable_imu_relay").perform(context)
    enable_imu_relay = (
        _as_bool(imu_relay_arg)
        if imu_relay_arg != ""
        else bool(real_cfg.get("enable_imu_relay", True))
    )
    imu_topic = LaunchConfiguration("imu_topic").perform(context) or topics.get(
        "imu", "/m20/imu"
    )
    bridge_rmw_arg = LaunchConfiguration("bridge_rmw").perform(context)
    bridge_rmw = (
        ""
        if bridge_rmw_arg == "inherit"
        else (bridge_rmw_arg or str(real_cfg.get("bridge_rmw", "rmw_fastrtps_cpp")))
    )
    body_pose_topic = topics.get("body_pose", "/lio/odom")
    sensor_pose_topic = topics.get("sensor_pose", body_pose_topic)

    filter_arg = LaunchConfiguration("enable_base_link_cloud_filter").perform(context)
    enable_cloud_filter = (
        _as_bool(filter_arg)
        if filter_arg != ""
        else bool(real_cfg.get("enable_base_link_cloud_filter", True))
    )
    bridge_arg = LaunchConfiguration("enable_nav_cmd_bridge").perform(context)
    enable_bridge = (
        _as_bool(bridge_arg)
        if bridge_arg != ""
        else bool(real_cfg.get("enable_nav_cmd_bridge", True))
    )
    dryrun_arg = LaunchConfiguration("bridge_dryrun").perform(context)
    bridge_dryrun = (
        _as_bool(dryrun_arg)
        if dryrun_arg != ""
        else bool(real_cfg.get("bridge_dryrun", True))
    )
    default_gait = (
        LaunchConfiguration("default_gait").perform(context)
        or str(real_cfg.get("default_gait", "basic"))
    )
    auto_gait_arg = LaunchConfiguration("auto_set_gait").perform(context)
    auto_set_gait = (
        _as_bool(auto_gait_arg)
        if auto_gait_arg != ""
        else bool(real_cfg.get("auto_set_gait", True))
    )
    editor_arg = LaunchConfiguration("enable_map_editor").perform(context)
    enable_map_editor = (
        _as_bool(editor_arg)
        if editor_arg != ""
        else bool(real_cfg.get("enable_map_editor", True))
    )
    editor_port = int(
        LaunchConfiguration("editor_port").perform(context)
        or real_cfg.get("editor_port", 8088)
    )
    routes_dir_arg = LaunchConfiguration("routes_dir").perform(context) or "/ws/data/routes"
    ws_root = os.path.abspath(os.path.join(scan_share, "..", "..", "..", ".."))
    fallback_routes_dir = (
        os.path.join(ws_root, "data", "routes")
        if os.path.isdir(os.path.join(ws_root, "data"))
        else "/tmp/scan_planner_routes"
    )
    routes_dir = _resolve_writable_dir(routes_dir_arg, fallback_routes_dir)
    init_pose = LaunchConfiguration("init_pose").perform(context).strip()
    lio_cloud_topic = m20_lidar
    if enable_cloud_filter:
        planner_cloud_topic = filtered_lidar
        actions.append(
            Node(
                package="scan_planner",
                executable="base_link_cloud_filter_node",
                name="base_link_cloud_filter",
                output="screen",
                parameters=[
                    cloud_filter_yaml,
                    sync_params,
                    {
                        "use_sim_time": use_sim_time,
                        "input_topic": m20_lidar,
                        "output_topic": filtered_lidar,
                        "target_frame": "base_link",
                    },
                ],
            )
        )
    else:
        planner_cloud_topic = m20_lidar

    # 强制 base_link 约定，防止 planner.yaml 覆盖回 true
    cloud_is_world = False
    need_extrinsic = False

    cmd_vel_topic = (
        LaunchConfiguration("cmd_vel_topic").perform(context)
        or topics.get("cmd_vel", "/cmd_vel")
    )
    safety = real_cfg.get("safety_limits", {})
    max_vx = float(safety.get("max_vx", 0.80))
    ascent_arg = LaunchConfiguration("stair_up_vx").perform(context)
    stair_up_vx = float(ascent_arg) if ascent_arg else (0.40 if enable_bridge else 0.)
    if stair_up_vx != 0. and not .15 <= stair_up_vx <= .70:
        raise ValueError("stair_up_vx must be 0 or 0.15..0.70 m/s")
    if stair_up_vx and not enable_bridge:
        raise ValueError("stair_up_vx requires the M20 safety bridge")
    max_vx_reverse = float(safety.get("max_vx_reverse", max_vx))
    max_vy = float(safety.get("max_vy", 0.40))
    max_vyaw = float(safety.get("max_vyaw", 0.65))
    heading_error_threshold = float(safety.get("heading_error_threshold", 0.35))
    allow_reverse = bool(safety.get("allow_reverse", False))
    controller_overrides = {
        **common,
        "max_vx": max(max_vx, stair_up_vx),
        "stair_up_vx": stair_up_vx,
        "max_vx_reverse": max_vx_reverse,
        "max_vy": max_vy,
        "max_vyaw": max_vyaw,
        "heading_error_threshold": heading_error_threshold,
        "allow_reverse": allow_reverse,
        "m20_tracking": True,
        "max_tracking_lag": 0.14,
        "finish_dist": 0.10,
    }

    # GOS 跨版本 DDS IMU 转发：以 FastDDS 接收 AOS /IMU 并转发至本机 /m20/imu
    if enable_imu_relay and imu_topic != raw_imu_topic:
        actions.append(
            Node(
                package="scan_planner",
                executable="m20_imu_relay.py",
                name="m20_imu_relay",
                output="screen",
                additional_env={"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"},
                parameters=[
                    {
                        "input_topic": raw_imu_topic,
                        "output_topic": imu_topic,
                        "queue_depth": 200,
                        "reliability": "best_effort",
                    }
                ],
            )
        )

    # A gravity-map marker binds a specific prior to its calibration.
    # No fallback or second odom publisher on a failed verification.
    if not enable_cloud_filter or use_sim_time or lio_cloud_topic != m20_lidar or body_pose_topic != "/lio/odom":
        raise RuntimeError("BIEVR requires the merged M20 scan and a live /lio/odom clock")
    starter = os.path.join(root, "mapper", "start_localizer.py")
    if not os.path.isfile(starter) or not os.path.isfile(marker):
        raise RuntimeError("BIEVR localizer or prior map marker is missing")
    # Reject a mismatched prior before the launch service starts any
    # planner or bridge. The localizer repeats this check before exec.
    subprocess.run(["python3", starter, "--verify", os.path.abspath(pcd_map_file)],
                   check=True, timeout=20)
    actions.append(LogInfo(msg="[Step 1] BIEVR gravity localization, waiting for map lock"))
    actions.append(ExecuteProcess(
        cmd=["python3", starter, os.path.abspath(pcd_map_file),
             init_pose or "0,0,0,0,0,0", lio_cloud_topic, imu_topic],
        name="bievr_localize", output="screen"))
    if bool(real_cfg.get("enable_odom_to_tf", True)):
        actions.append(
            Node(
                package="scan_planner",
                executable="odom_to_tf.py",
                name="odom_to_tf",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "odom_topic": body_pose_topic,
                        "parent_frame": map_frame_id,
                        "child_frame": "base_link",
                    }
                ],
            )
        )

    # Twist -> /NAV_CMD 底盘协议桥接节点（默认 dryrun=true；live 时按楼梯标定区选择步态）
    if enable_bridge:
        bridge_env = {"RMW_IMPLEMENTATION": bridge_rmw} if bridge_rmw else None
        actions.append(
            Node(
                package="scan_planner",
                executable="twist_to_nav_cmd_bridge.py",
                name="twist_to_nav_cmd_bridge",
                output="screen",
                additional_env=bridge_env,
                parameters=[
                    nav_bridge_yaml,
                    {
                        "use_sim_time": use_sim_time,
                        "cmd_vel_topic": cmd_vel_topic,
                        "cloud_topic": planner_cloud_topic,
                        "odom_topic": body_pose_topic,
                        "dryrun": bridge_dryrun,
                        "default_gait": default_gait,
                        "target_gait": default_gait,
                        "flat_zone_gait": default_gait,
                        "auto_set_gait": auto_set_gait,
                        "stair_map_file": pcd_map_file,
                        "stair_map_frame": map_frame_id,
                        "stair_body_height": body_height,
                        "stair_up_vx": stair_up_vx,
                        "max_vx": max_vx,
                        "max_vy": max_vy,
                        "max_vyaw": max_vyaw,
                    },
                ],
            )
        )

    # Web 俯视地图选点编辑器（浏览器打开 http://10.21.31.104:<port> 选 x,y 下发 /initial_path 与急停）
    if enable_map_editor:
        editor_args = [
            "--pcd",
            pcd_map_file,
            "--maps-dir",
            os.path.dirname(os.path.abspath(pcd_map_file)),
            "--routes-dir",
            routes_dir,
            "--body-height",
            f"{body_height:.4f}",
            "--frame-id",
            map_frame_id,
            "--odom",
            body_pose_topic,
            "--port",
            str(editor_port),
        ]
        actions.append(
            Node(
                package="scan_planner",
                executable="map_route_editor.py",
                name="map_route_editor",
                output="screen",
                arguments=editor_args,
            )
        )
    # --------------------------------------------------------------------------
    # 3. 核心 SCAN-Planner 规划与避障节点
    # --------------------------------------------------------------------------
    actions.append(
        Node(
            package="scan_planner",
            executable="scan_planner_node",
            name="scan_planner_node",
            output="screen",
            parameters=planner_param_files
            + [
                {
                    **common,
                    "fsm.navi_mode": navi_mode,
                    "fsm.stair_up_vx": stair_up_vx,
                    "fsm.bend_yaw_limit": max_vyaw,
                    "grid_map.frame_id": map_frame_id,
                    "grid_map.sensor_type": "lidar",
                    "grid_map.body_height": body_height,
                    # Only the visualization clouds. Keep TF, occupancy and safety timers intact.
                    "grid_map.visualization_stride": 5,
                    "grid_map.cloud_is_world": cloud_is_world,
                    "grid_map.need_extrinsic": need_extrinsic,
                }
            ],
            remappings=[
                ("body_pose", body_pose_topic),
                ("sensor_pose", sensor_pose_topic),
                ("cloud", planner_cloud_topic),
                ("move_base_simple/goal", "/move_base_simple/goal"),
                ("initial_path", "/initial_path"),
            ],
        )
    )

    actions.append(
        Node(
            package="scan_planner",
            executable="closed_loop_controller",
            name="closed_loop_controller",
            output="screen",
            parameters=[controllers_yaml, controller_overrides],
            remappings=[
                ("body_pose", body_pose_topic),
                ("cmd_vel", cmd_vel_topic),
            ],
        )
    )
    return actions

def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("pcd_map_file", description="BIEVR 实测地图路径"),
            DeclareLaunchArgument("body_height", default_value="",
                                  description="机身原点离地高度(m)，与路线录制一致 (M20 默认 0.50)"),
            DeclareLaunchArgument("init_pose", default_value="",
                                  description="BIEVR 重定位初始位姿 'x,y,z,roll_deg,pitch_deg,yaw_deg'（非原点起跑时必填）"),
            DeclareLaunchArgument("cmd_vel_topic", default_value="",
                                  description="覆盖控制器速度话题 (默认真机 /cmd_vel)"),
            DeclareLaunchArgument("enable_base_link_cloud_filter", default_value="",
                                  description="是否启用 base_link 自遮挡裁剪节点 (真机默认 true)"),
            DeclareLaunchArgument("enable_nav_cmd_bridge", default_value="",
                                  description="是否启用 Twist->/NAV_CMD 桥接节点 (真机默认 true)"),
            DeclareLaunchArgument("enable_imu_relay", default_value="",
                                  description="真机是否自动拉起 FastDDS /IMU -> /m20/imu 转发 (默认 true)"),
            DeclareLaunchArgument("imu_topic", default_value="",
                                  description="覆盖 BIEVR 重定位订阅的 IMU 话题 (默认 /m20/imu)"),
            DeclareLaunchArgument("bridge_rmw", default_value="",
                                  description="桥接节点 RMW 实现 (真机默认 rmw_fastrtps_cpp 对接 AOS; inherit 沿用主栈)"),
            DeclareLaunchArgument("bridge_dryrun", default_value="",
                                  description="桥接空跑开关 (true=仅发 /cmd_vel_dryrun, false=实发 /NAV_CMD)"),
            DeclareLaunchArgument("default_gait", default_value="",
                                  description="默认 basic (0x1001)，可选 stair (0x3003 敏捷楼梯) 或 flat (0x3002 敏捷平地)"),
            DeclareLaunchArgument("auto_set_gait", default_value="",
                                  description="实车非 dryrun 下进入 RL 静止时是否自动发 /GAIT 切至目标步态 (默认 true)"),
            DeclareLaunchArgument("enable_map_editor", default_value="",
                                  description="是否启动 Web 地图选点编辑器 (真机默认 true)"),
            DeclareLaunchArgument("editor_port", default_value="",
                                  description="Web 地图选点编辑器监听端口 (默认 8088)"),
            DeclareLaunchArgument("routes_dir", default_value="",
                                  description="Mode 3 路线 YAML 目录 (默认 /ws/data/routes)"),
            DeclareLaunchArgument("stair_up_vx", default_value="",
                                  description="Verified straight ascent target, default 0.40 with bridge, 0 disables"),
            DeclareLaunchArgument("use_sim_time", default_value="false",
                                  description="是否使用仿真时钟 /clock"),
            OpaqueFunction(function=_setup),
        ]
    )
