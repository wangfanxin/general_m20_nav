#!/usr/bin/env python3
"""山猫 M20 Pro 底盘控制协议桥接节点：Twist (/cmd_vel) -> drdds/msg/NavCmd (/NAV_CMD)。

Chassis velocity protocol bridge for DeepRobotics Lynx M20 Pro:
  Subscribes to planar `geometry_msgs/msg/Twist` (`/cmd_vel`) from `closed_loop_controller`
  and publishes `drdds/msg/NavCmd` (`/NAV_CMD`) at a fixed 10-20 Hz rate.

核心特性 / Key Features:
  - 默认 10 Hz 发布，输入超时（默认 0.40 s < 官方 500 ms）自动归零。
  - 官方步态自动切换与死区适配（《运动控制(ROS2)》V1.1.7+）:
      敏捷-平地 0x3002: |vx|>=0.15, |vy|>=0.25, |vyaw|>=0.35
      敏捷-楼梯 0x3003: |vx|>=0.15, |vy|>=0.30, |vyaw|>=0.40
    支持订阅 /MOTION_INFO 自动识别当前步态；当 `auto_set_gait=true` 且处于非 dryrun、
    RL(17) 静止状态时，自动向 `/GAIT` (`drdds/msg/Gait`) 下发目标步态（默认基础 0x1001，自动识别的梯段和颠簸区 0x3003），
    并在 `/MOTION_INFO` 反馈确认切入目标步态前保持零速输出。
  - 分轴死区起振阈值 (`stop_epsilon_x/y/yaw`) + 限幅 + 变化率限制 + NaN/Inf 防护。
  - 软/硬急停与编辑器急停监听：订阅 /MOTION_INFO、/MOTION_STATE、/HES_STATUS 及
    `/m20/editor_estop`，异常或非 RL(17) 时立即归零，并发布 `/m20/bridge_status` 供前端观测。
  - 空跑开关 (`dryrun=true`)：仅发布至 `/cmd_vel_dryrun`，绝不向 `/NAV_CMD` 或 `/GAIT` 下发指令。
"""

import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry, Path
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, Int64, String

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
if os.path.isdir(os.path.join(_ROOT, "m20", "runtime")):
    sys.path[:0] = [_ROOT, os.path.join(_ROOT, "UI", "server"), os.path.join(_ROOT, "pct")]


from m20_basic_client import ChassisSwitch, ModeMonitor  # noqa: E402
from m20_pct import Tomogram, cruise_limits, gait_zones, machine_envelope, profile_id  # noqa: E402
from m20_stair_terrain import build_flights  # noqa: E402
from m20_collision_guard import CollisionGuard, cloud_xyz, scan_heads  # noqa: E402
from stairwell_planner import find_active_stairwell_zone, zone_bounds  # noqa: E402

try:
    from drdds.msg import Gait, MotionInfo, MotionState, NavCmd, StdMsgInt32
    DRDDS_AVAILABLE = True
except ImportError:
    Gait = None
    MotionInfo = None
    MotionState = None
    NavCmd = None
    StdMsgInt32 = None
    DRDDS_AVAILABLE = False


# 山猫 M20 Pro 官方步态编码与运动状态常量
GAIT_STANDARD_BASIC = 0x1001
GAIT_STANDARD_STAIR = 0x1003
GAIT_AGILE_FLAT = 0x3002
GAIT_AGILE_STAIR = 0x3003

GAIT_NAMES = {
    GAIT_STANDARD_BASIC: "standard_basic(0x1001)",
    GAIT_STANDARD_STAIR: "standard_stair(0x1003)",
    GAIT_AGILE_FLAT: "agile_flat(0x3002)",
    GAIT_AGILE_STAIR: "agile_stair(0x3003)",
}

STATE_IDLE = 0
STATE_STAND = 1
STATE_SOFT_ESTOP = 2
STATE_DAMPING = 3
STATE_LIE_DOWN = 4
STATE_RL_CONTROL = 17

# 官方 V1.1.7+ 各步态有效速度死区 (m/s, m/s, rad/s)
GAIT_DEADZONES = {
    GAIT_STANDARD_BASIC: (0.20, 0.35, 0.50),
    GAIT_STANDARD_STAIR: (0.15, 0.30, 0.40),
    GAIT_AGILE_FLAT: (0.15, 0.25, 0.35),
    GAIT_AGILE_STAIR: (0.15, 0.30, 0.40),
}


def parse_gait_code(value, default=GAIT_AGILE_STAIR):
    """将步态别名或编码（如 'stair', '0x3003', 12291）解析为官方十六进制步态码。"""
    if value is None:
        return default
    if isinstance(value, int):
        return value if value in GAIT_DEADZONES else default
    text = str(value).strip().lower()
    aliases = {
        "basic": GAIT_STANDARD_BASIC,
        "standard_basic": GAIT_STANDARD_BASIC,
        "0x1001": GAIT_STANDARD_BASIC,
        "4097": GAIT_STANDARD_BASIC,
        "standard_stair": GAIT_STANDARD_STAIR,
        "0x1003": GAIT_STANDARD_STAIR,
        "4099": GAIT_STANDARD_STAIR,
        "flat": GAIT_AGILE_FLAT,
        "agile_flat": GAIT_AGILE_FLAT,
        "0x3002": GAIT_AGILE_FLAT,
        "12290": GAIT_AGILE_FLAT,
        "stair": GAIT_AGILE_STAIR,
        "stairs": GAIT_AGILE_STAIR,
        "agile_stair": GAIT_AGILE_STAIR,
        "0x3003": GAIT_AGILE_STAIR,
        "12291": GAIT_AGILE_STAIR,
    }
    if text in aliases:
        return aliases[text]
    try:
        parsed = int(text, 0)
        return parsed if parsed in GAIT_DEADZONES else default
    except ValueError:
        return default


def select_gait_deadzones(gait_code, default_gait="stair"):
    """根据当前步态码返回 (dz_x, dz_y, dz_yaw)；未知时按 default_gait 回退。"""
    if gait_code in GAIT_DEADZONES:
        return GAIT_DEADZONES[gait_code]
    return GAIT_DEADZONES[parse_gait_code(default_gait, GAIT_AGILE_STAIR)]


class GaitSettling:
    """Wait for independent, fresh motion and odometry updates while holding zero."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.target = None
        self.started = None
        self.ready = False
        self.clear_samples()

    def clear_samples(self):
        self.first = self.last = None
        self.height = self.z = None

    def step(self, now, target, matched, stationary, feedback, height, odom, z, vz):
        if self.target != target or (self.ready and not matched):
            self.reset()
            self.target, self.started = target, now
        if self.ready:
            return ""
        if now-self.started > 6.:
            return "gait_timeout"
        if not matched:
            self.clear_samples()
            return "gait_switching"
        if (not stationary or height is None or not math.isfinite(height) or height <= 0.
                or not math.isfinite(z) or not math.isfinite(vz) or abs(vz) > .15
                or not 0. <= now-feedback <= .25 or not 0. <= now-odom <= .25):
            self.clear_samples()
            return "gait_settling"
        if (self.first is None or now-self.last > .25 or abs(height-self.height) > .015
                or abs(z-self.z) > .025):
            self.first = (now, feedback, odom)
            self.height, self.z = height, z
        self.last = now
        # A timer alone or a single repeated status must never arm motion.
        if now-self.first[0] < .6 or feedback-self.first[1] < .45 or odom-self.first[2] < .45:
            return "gait_settling"
        self.ready = True
        return ""


class GaitSwitchStateMachine:
    """山猫 M20 Pro 官方 /GAIT 步态自动切换状态机（仅在 RL(17) 且静止时切换）。

    遵循《运动控制(ROS2)》4.2 节要求：
      1. 仅在 RL 控制状态 (state=17) 且机器人静止时发布 /GAIT；
      2. 若已处于目标步态（如敏捷-楼梯 0x3003），直接确认就绪、不重复切换；
      3. 可选 reset_via_basic=True 时先切 0x1001 确认后再切目标步态；
      4. 在 /MOTION_INFO 反馈确认前，指示桥接保持零速度输出。
    """

    def __init__(
        self,
        target_gait=GAIT_AGILE_STAIR,
        enabled=True,
        reset_via_basic=True,
        retry_interval_sec=1.0,
    ):
        self.target_gait = parse_gait_code(target_gait, GAIT_AGILE_STAIR)
        self.enabled = bool(enabled)
        self.reset_via_basic = bool(reset_via_basic)
        self.retry_interval_sec = max(0.2, float(retry_interval_sec))
        self.basic_reset_done = False
        self.last_send_mono = -1e9
        self.last_sent_gait = None
        self.confirmed = False

    def reset_for_new_rl_session(self):
        """重新进入 RL 控制状态时重置内部确认标记。"""
        self.basic_reset_done = False
        self.confirmed = False
        self.last_sent_gait = None

    def set_target_gait(self, new_target_gait):
        """动态更新目标步态（例如进入楼梯间包围盒时强制切换至敏捷-楼梯 0x3003）。"""
        code = parse_gait_code(new_target_gait, GAIT_AGILE_STAIR)
        if code != self.target_gait:
            self.target_gait = code
            self.basic_reset_done = False
            self.confirmed = False
            self.last_sent_gait = None

    def step(
        self,
        now_mono,
        motion_state,
        active_gait,
        is_stationary,
        dryrun=False,
    ):
        """评估当前状态，返回 (gait_to_publish: int | None, ready_for_nav: bool)。"""
        if not self.enabled:
            self.confirmed = True
            return None, True

        if dryrun:
            return None, True

        if active_gait == self.target_gait:
            self.confirmed = True
            self.basic_reset_done = True
            return None, True

        self.confirmed = False

        # 仅在确认进入 RL(17) 且静止时允许发 /GAIT
        if motion_state != STATE_RL_CONTROL:
            return None, False
        if not is_stationary:
            return None, False

        # 判断本步需要下发的步态码
        if self.reset_via_basic and self.target_gait != GAIT_STANDARD_BASIC:
            if active_gait == GAIT_STANDARD_BASIC:
                self.basic_reset_done = True
            desired = self.target_gait if self.basic_reset_done else GAIT_STANDARD_BASIC
        else:
            desired = self.target_gait

        if (
            self.last_sent_gait != desired
            or (now_mono - self.last_send_mono) >= self.retry_interval_sec
        ):
            self.last_send_mono = now_mono
            self.last_sent_gait = desired
            return desired, False

        return None, False


def evaluate_zone_motion_profile(
    robot_xyz,
    stairwell_zones,
    flat_limits,
    stair_limits,
    flat_gait=GAIT_AGILE_STAIR,
    margin_xy=0.25,
    margin_z=0.35,
    previous_id=None,
):
    """根据当前位姿与楼梯间三维坐标框，评估是否进入楼梯区并返回对应的目标步态与限速。"""
    if robot_xyz is not None and stairwell_zones:
        active = find_active_stairwell_zone(
            robot_xyz[0],
            robot_xyz[1],
            robot_xyz[2],
            stairwell_zones,
            margin_xy=margin_xy,
            margin_z=margin_z,
            previous_id=previous_id,
        )
        if active is not None:
            return {
                "in_stairwell": True,
                "active_zone_id": active.get("id", ""),
                "active_zone_name": active.get("name", ""),
                "profile": "stairwell",
                "target_gait": GAIT_AGILE_STAIR,
                "limits": tuple(float(v) for v in stair_limits),
            }
    return {
        "in_stairwell": False,
        "active_zone_id": "",
        "active_zone_name": "",
        "profile": "flat",
        "target_gait": parse_gait_code(flat_gait, GAIT_AGILE_STAIR),
        "limits": tuple(float(v) for v in flat_limits),
    }


def evaluate_odom_safety(
    now_mono,
    latest_odom_mono,
    timeout_sec,
    jump_fault,
    require_live_odom=True,
    has_active_motion=False,
    stamp_lag_sec=None,
    max_stamp_lag_sec=0.80,
):
    """评估运行期 /lio/odom 活性、队列时间戳延迟与跳变状态，返回 (safe: bool, reason: str)。"""
    if jump_fault:
        return False, "odom_jump_fault"
    if not require_live_odom:
        return True, ""
    if latest_odom_mono <= 0.0:
        if has_active_motion:
            return False, "no_odom"
        return True, ""
    age = now_mono - latest_odom_mono
    if age > max(0.15, float(timeout_sec)):
        return False, f"odom_timeout({age:.2f}s)"
    if (
        stamp_lag_sec is not None
        and math.isfinite(stamp_lag_sec)
        and 0.0 < float(stamp_lag_sec) < 60.0
        and float(stamp_lag_sec) > max(0.25, float(max_stamp_lag_sec))
    ):
        return False, f"odom_stamp_lag({float(stamp_lag_sec):.2f}s)"
    return True, ""


def stair_heading_only(guard, now, target, limited, measured, previous):
    """Retain only an already requested correction after translation stops."""
    vx, vy, yaw = target
    if (vx <= 0. or vy or limited[1] or yaw*limited[2] <= 0. or
            math.hypot(*previous[:2]) > 1e-3 or math.hypot(*measured[:2]) >= .05):
        return None
    # Check the complete requested rotation, the actual braking sweep, and
    # the rate-limited output. Never invent a turn to probe a blind sector.
    pivot = (0., 0., yaw)
    ramp = (0., 0., limited[2])
    if guard.check(now, pivot, measured, True) or guard.check(now, ramp, (0., 0., 0.), True):
        return None
    return ramp


def apply_deadzone(value, deadzone, stop_epsilon, max_abs, mode="lift"):
    """对单轴速度执行 NaN 保护、死区适配与幅值限幅。

    Args:
      value: 原始期望速度。
      deadzone: M20 当前步态该轴最小有效起动速度。
      stop_epsilon: 判定为“停车/零指令”的微幅阈值（小于该值直接归零）。
      max_abs: 该轴安全上限（正数）。
      mode: "lift" 将 [stop_epsilon, deadzone) 抬升至 deadzone；"zero" 将死区内清零。
    """
    if not math.isfinite(value) or max_abs <= 0.0:
        return 0.0
    abs_v = abs(value)
    if abs_v < max(0.0, stop_epsilon):
        return 0.0
    sign = 1.0 if value >= 0.0 else -1.0
    if abs_v < deadzone:
        if mode == "lift":
            abs_v = min(deadzone, max_abs)
        else:
            return 0.0
    return sign * min(abs_v, max_abs)


def tracking_axis(value, deadzone, stop_epsilon, max_abs, mode, moving_epsilon,
                  forward_target, gait, in_stairwell):
    """Preserve proportional steering during a flat stride."""
    if (not in_stairwell and gait in (GAIT_STANDARD_BASIC, GAIT_AGILE_FLAT)
            and abs(forward_target) >= .15):
        return apply_deadzone(value, 0., moving_epsilon, max_abs, "zero")
    return apply_deadzone(value, deadzone, stop_epsilon, max_abs, mode)


def apply_rate_limit(current, target, max_rate, dt):
    """单轴变化率限制（目标归零且 current 同号时同样平滑或立即归零由调用方决定）。"""
    if not math.isfinite(target):
        return 0.0
    if max_rate <= 0.0 or dt <= 0.0:
        return target
    max_delta = max_rate * dt
    delta = target - current
    if abs(delta) <= max_delta:
        return target
    return current + math.copysign(max_delta, delta)


def _extract_motion_info_state_gait(msg):
    """兼容不同字段命名（motion_state / state / data）读取 MotionInfo 中的状态与步态。"""
    state_val = None
    gait_val = None
    data = getattr(msg, "data", None)
    if data is None:
        return state_val, gait_val

    for attr in ("motion_state", "state_data", "motion_state_data"):
        sub = getattr(data, attr, None)
        if sub is not None and hasattr(sub, "state"):
            state_val = int(sub.state)
            break
    if state_val is None and hasattr(data, "state"):
        state_val = int(data.state)

    sub_gait = getattr(data, "gait", None)
    if sub_gait is not None:
        gait_val = int(sub_gait.gait) if hasattr(sub_gait, "gait") else int(sub_gait)

    return state_val, gait_val


def _extract_motion_info_velocities(msg):
    """读取 MotionInfo 中上报的实测底盘速度 (vel_x, vel_y, vel_yaw)。"""
    data = getattr(msg, "data", None)
    if data is None:
        return None
    try:
        vx = float(data.vel_x)
        vy = float(data.vel_y)
        vyaw = float(data.vel_yaw)
    except (AttributeError, TypeError, ValueError):
        return None
    if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vyaw)):
        return None
    return (vx, vy, vyaw)


class ClockStepGuard:
    """Watch REALTIME against monotonic progress, even if ROS timers would stop.

    A time step invalidates both spline and odometry stamps. Only a new
    navigation process may clear this condition, never a fresh path alone.
    """

    def __init__(self):
        self.previous = None
        self.fault = False

    def update(self, steady, realtime):
        offset = realtime - steady
        if self.previous is not None and abs(offset - self.previous) > 0.25:
            self.fault = True
        self.previous = offset
        return self.fault


class TwistToNavCmdBridge(Node):
    """将 closed_loop_controller 的 /cmd_vel 安全桥接至 M20 /NAV_CMD 的 ROS 2 节点。"""

    def __init__(self):
        super().__init__("twist_to_nav_cmd_bridge")

        self.cmd_vel_topic = str(self.declare_parameter("cmd_vel_topic", "/cmd_vel").value)
        self.nav_cmd_topic = str(self.declare_parameter("nav_cmd_topic", "/NAV_CMD").value)
        self.gait_cmd_topic = str(self.declare_parameter("gait_cmd_topic", "/GAIT").value)
        self.dryrun_topic = str(self.declare_parameter("dryrun_topic", "/cmd_vel_dryrun").value)
        self.motion_info_topic = str(self.declare_parameter("motion_info_topic", "/MOTION_INFO").value)
        self.motion_state_topic = str(self.declare_parameter("motion_state_topic", "/MOTION_STATE").value)
        self.hes_status_topic = str(self.declare_parameter("hes_status_topic", "/HES_STATUS").value)
        self.editor_estop_topic = str(self.declare_parameter("editor_estop_topic", "/m20/editor_estop").value)
        self.bridge_status_topic = str(self.declare_parameter("bridge_status_topic", "/m20/bridge_status").value)
        self.odom_topic = str(self.declare_parameter("odom_topic", "/lio/odom").value)
        self.pct_profile_id = ""
        self.profile_request = ""

        self.dryrun = bool(self.declare_parameter("dryrun", True).value)
        self.publish_rate_hz = float(self.declare_parameter("publish_rate_hz", 10.0).value)
        self.cmd_timeout_sec = float(self.declare_parameter("cmd_timeout_sec", 0.40).value)
        self.default_gait = str(self.declare_parameter("default_gait", "basic").value)
        self.auto_set_gait = bool(self.declare_parameter("auto_set_gait", True).value)
        self.target_gait_str = str(self.declare_parameter("target_gait", self.default_gait).value)
        self.gait_reset_via_basic = bool(self.declare_parameter("gait_reset_via_basic", True).value)
        self.gait_retry_interval_sec = float(self.declare_parameter("gait_retry_interval_sec", 1.0).value)
        self.require_gait_confirmed = bool(self.declare_parameter("require_gait_confirmed", True).value)

        # 楼梯间三维坐标框自适应爬楼模式参数
        self.zone_adaptive_mode = bool(self.declare_parameter("zone_adaptive_mode", True).value)
        self.flat_zone_gait_code = parse_gait_code(
            str(self.declare_parameter("flat_zone_gait", self.target_gait_str or self.default_gait).value),
            GAIT_AGILE_STAIR,
        )
        self.stair_zone_margin_xy = float(self.declare_parameter("stair_zone_margin_xy", 0.25).value)
        self.stair_zone_margin_z = float(self.declare_parameter("stair_zone_margin_z", 0.35).value)
        self.stair_max_vx = float(self.declare_parameter("stair_max_vx", 0.15).value)
        self.stair_max_vy = float(self.declare_parameter("stair_max_vy", 0.35).value)
        self.stair_max_vyaw = float(self.declare_parameter("stair_max_vyaw", 0.55).value)
        self.stairwell_zones = []

        self.deadzone_mode = str(self.declare_parameter("deadzone_mode", "lift").value)
        self.stop_epsilon_xy = float(self.declare_parameter("stop_epsilon_xy", 0.06).value)
        self.stop_epsilon_x = float(self.declare_parameter("stop_epsilon_x", self.stop_epsilon_xy).value)
        self.stop_epsilon_y = float(self.declare_parameter("stop_epsilon_y", 0.24).value)
        self.stop_epsilon_yaw = float(self.declare_parameter("stop_epsilon_yaw", 0.22).value)
        if not self.declare_parameter("require_rl_state", True).value and not self.dryrun:
            raise ValueError("Live navigation requires RL(17) feedback")
        self.require_live_odom = bool(self.declare_parameter("require_live_odom", not self.dryrun).value)
        self.odom_timeout_sec = float(self.declare_parameter("odom_timeout_sec", 0.60).value)
        self.odom_max_jump_m = float(self.declare_parameter("odom_max_jump_m", 0.45).value)
        self.odom_max_speed_mps = float(self.declare_parameter("odom_max_speed_mps", 2.50).value)
        self.odom_max_vz_mps = float(self.declare_parameter("odom_max_vz_mps", 1.20).value)
        self.odom_max_stamp_lag_sec = float(self.declare_parameter("odom_max_stamp_lag_sec", 0.80).value)
        self.odom_max_abs_coord_m = float(self.declare_parameter("odom_max_abs_coord_m", 250.0).value)

        # 安全速度上限（平地 <=0.55 m/s，楼梯基础限速 0.15 m/s，已核实的上行直段可单独授权）
        self.max_vx = float(self.declare_parameter("max_vx", 0.55).value)
        self.max_vy = float(self.declare_parameter("max_vy", 0.35).value)
        self.max_vyaw = float(self.declare_parameter("max_vyaw", 0.55).value)

        # 变化率上限 (m/s^2, rad/s^2)
        self.max_acc_x = float(self.declare_parameter("max_acc_x", 1.0).value)
        self.max_acc_y = float(self.declare_parameter("max_acc_y", 0.8).value)
        self.max_acc_yaw = float(self.declare_parameter("max_acc_yaw", 1.5).value)

        self.gait_sm = GaitSwitchStateMachine(
            target_gait=self.target_gait_str or self.default_gait,
            enabled=self.auto_set_gait,
            reset_via_basic=self.gait_reset_via_basic,
            retry_interval_sec=self.gait_retry_interval_sec,
        )

        self.latest_cmd = (0.0, 0.0, 0.0)
        self.last_cmd_mono = 0.0
        self.has_cmd = False

        self.current_out = (0.0, 0.0, 0.0)
        self.last_tick_mono = time.monotonic()
        self.last_status_mono = 0.0
        self._last_cmd_log_mono = 0.0
        self._was_nonzero_cmd = False
        self.frame_seq = 0
        self.gait_seq = 0

        self.motion_state = None
        self.prev_motion_state = None
        self.active_gait = None
        self.measured_vel = (0.0, 0.0, 0.0)
        self.has_motion_info = False
        self.settling = GaitSettling()
        self.odom_vz = 0.
        self.reported_height = None
        self.motion_info_mono = 0.0
        self.guard = CollisionGuard(
            timeout=float(self.declare_parameter("cloud_timeout_sec", 0.35).value),
            memory=float(self.declare_parameter("side_memory_sec", 4.0).value),
            isolated_hold=float(self.declare_parameter("isolated_hold_sec", .8).value),
            reaction=float(self.declare_parameter("reaction_sec", 0.25).value),
            decel=float(self.declare_parameter("brake_decel", 0.65).value),
        )
        self.stair_up_vx = float(self.declare_parameter("stair_up_vx", 0.0).value)
        self.pending_speeds = self.route_speeds = None
        if self.stair_up_vx and not .15 <= self.stair_up_vx <= .70:
            raise ValueError("stair_up_vx must be 0 or 0.15..0.70 m/s")
        self.stair_body_height = float(self.declare_parameter("stair_body_height", .50).value)
        envelope = machine_envelope()
        if envelope.source == "measured":
            if abs(self.stair_body_height-.50) > 1e-6:
                raise ValueError("动态外形标定与 base_link 高度不匹配")
            self.guard.flat_top = envelope.above_base
        self.stair_map = None
        self.terrain = None
        self.stair_path = []
        self.map_frame = str(self.declare_parameter("stair_map_frame", "world").value)
        pcd = str(self.declare_parameter("stair_map_file", "").value)
        if pcd and self.zone_adaptive_mode:
            try:
                from map_route_editor import load_pcd_points
                self.stair_map = load_pcd_points(pcd)
                self.terrain = Tomogram(self.stair_map, height=self.stair_body_height, envelope=envelope)
            except (OSError, ValueError, RuntimeError) as exc:
                raise RuntimeError(f"Cannot check automatic gait on configured PCT map: {exc}") from exc
        self.guard_reason = "waiting_cloud"
        self.climb_pub = self.create_publisher(Bool, "/m20/climb_ready", 1)
        self.flat_pub = self.create_publisher(Int64, "/m20/flat_cruise", 1)
        self.guard_pub = self.create_publisher(Bool, "/m20/execution_hold", 1)
        self.cancel_pub = self.create_publisher(Int64, "/m20/cancel_through", 10)
        self.control_session = ""
        self.route_session = ""
        self.profile_session = ""
        self.control_interrupted = False
        self.pending_cloud = None
        self.cloud_sub = self.create_subscription(
            PointCloud2, self.declare_parameter("cloud_topic", "/m20/lidar/points_filtered").value,
            self._cloud_callback, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))

        self.soft_estop_active = False
        self.hard_estop_active = False
        self.editor_estop_active = False
        self.estop_wait_new_path = False
        self._path_seq = 0
        self.path_stamp_ns = 0
        self.spline_stamp_ns = 0
        self.stop_spline_ns = 0
        self.awaiting_spline = True
        self.latest_odom_xyz = None
        self.latest_odom_mono = 0.0
        self.latest_odom_stamp_lag = None
        self.odom_jump_fault = False
        self.odom_fault_reason = ""
        self.stop_reason = ""
        self.in_stairwell = False
        self.active_stairwell_zone_id = ""
        self.active_stairwell_zone_name = ""
        self.active_speed_profile = "flat"
        self.active_limits = (self.max_vx, self.max_vy, self.max_vyaw)

        self.cmd_sub = self.create_subscription(
            Twist, self.cmd_vel_topic, self._cmd_callback, 1
        )
        zone_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.editor_estop_sub = self.create_subscription(
            Bool, self.editor_estop_topic, self._editor_estop_callback, zone_qos
        )
        # Like the FSM, accept only fresh requests. A latched path replayed on
        # reconnection must not unlock motion after an E-stop.
        from scan_planner_msgs.msg import Bspline
        self.initial_path_sub = self.create_subscription(
            Path, "/initial_path", self._initial_path_callback, 1
        )
        self.paused_stamp = ""
        self.pause_sub = self.create_subscription(Int64, "/m20/pause_route", self._pause_callback, 1)
        self.bspline_sub = self.create_subscription(
            Bspline, "/planning/bspline", self._bspline_callback, 1
        )
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._odom_callback, qos_profile_sensor_data
        )
        self.profile_sub = self.create_subscription(
            String, "/m20/pct_profile_check", self._profile_callback, 1
        )
        self.dryrun_pub = self.create_publisher(Twist, self.dryrun_topic, 10)
        self.status_pub = self.create_publisher(String, self.bridge_status_topic, 10)

        self.nav_cmd_pub = None
        self.gait_cmd_pub = None
        if DRDDS_AVAILABLE:
            reliable_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
            if not self.dryrun:
                self.nav_cmd_pub = self.create_publisher(NavCmd, self.nav_cmd_topic, reliable_qos)
                if self.auto_set_gait and Gait is not None:
                    self.gait_cmd_pub = self.create_publisher(Gait, self.gait_cmd_topic, reliable_qos)
            self.motion_info_sub = self.create_subscription(
                MotionInfo, self.motion_info_topic, self._motion_info_callback, qos_profile_sensor_data
            )
            self.motion_state_sub = self.create_subscription(
                MotionState, self.motion_state_topic, self._motion_state_callback, qos_profile_sensor_data
            )
            self.hes_sub = self.create_subscription(
                StdMsgInt32, self.hes_status_topic, self._hes_callback, qos_profile_sensor_data
            )
        elif not self.dryrun:
            raise RuntimeError(
                "drdds message package is not available; cannot publish /NAV_CMD. "
                "Build m20/drdds or run with dryrun:=true."
            )

        period = 1.0 / max(1.0, self.publish_rate_hz)
        self.mode_monitor = None if self.dryrun else ModeMonitor()
        self.chassis = (ChassisSwitch() if self.mode_monitor and
                        os.environ.get("M20_CHASSIS_STANDBY") == "1" else None)
        if self.mode_monitor:
            self.mode_monitor.start()
        self.clock_guard = ClockStepGuard()
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(period, self._on_timer, clock=self.steady_clock)
        self.get_logger().info(
            f"TwistToNavCmdBridge ready: in='{self.cmd_vel_topic}', "
            f"out='{'DRYRUN:' + self.dryrun_topic if self.dryrun else self.nav_cmd_topic}', "
            f"rate={self.publish_rate_hz:.1f}Hz, timeout={self.cmd_timeout_sec:.2f}s, "
            f"target_gait={GAIT_NAMES.get(self.gait_sm.target_gait, hex(self.gait_sm.target_gait))} "
            f"(auto_set={self.auto_set_gait}), "
            f"limits=(vx<={self.max_vx:.2f}, vy<={self.max_vy:.2f}, vyaw<={self.max_vyaw:.2f}), "
            f"eps=({self.stop_epsilon_x:.2f}, {self.stop_epsilon_y:.2f}, {self.stop_epsilon_yaw:.2f})"
        )

    def _cmd_callback(self, msg):
        if self.mode_monitor and (not self.route_session or self.estop_wait_new_path):
            return
        vx, vy, vyaw = float(msg.linear.x), float(msg.linear.y), float(msg.angular.z)
        if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vyaw)):
            self.get_logger().warning("Received non-finite /cmd_vel; forcing zero output", throttle_duration_sec=1.0)
            self.latest_cmd = (0.0, 0.0, 0.0)
            return
        self.latest_cmd = (vx, vy, vyaw)
        self.last_cmd_mono = time.monotonic()
        self.has_cmd = True

    def _editor_estop_callback(self, msg):
        triggered = bool(msg.data)
        if triggered and not self.editor_estop_active:
            self.get_logger().error("Web editor software E-stop triggered! Zeroing /NAV_CMD.")
            self.current_out = (0.0, 0.0, 0.0)
            self.latest_cmd = (0.0, 0.0, 0.0)
            self.has_cmd = False
            self.estop_wait_new_path = True
        elif not triggered and self.editor_estop_active:
            self.get_logger().info(
                "Web editor software E-stop cleared"
                + (" (holding zero until next /initial_path to prevent stale-trajectory lurch)." if self.estop_wait_new_path else ".")
            )
            self.latest_cmd = (0.0, 0.0, 0.0)
            self.has_cmd = False
        self.editor_estop_active = triggered

    def _cloud_callback(self, msg):
        self._flush_cloud()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # DDS can deliver a cloud just before its matching odometry. Keep at
        # most one pending frame and always consume it before computing motion.
        # No extra control tick and no relaxation of the 50 ms sync gate.
        self.pending_cloud = (msg, stamp)
        if self.guard.poses and self.guard.poses[-1][0] >= stamp-.05:
            self._flush_cloud()

    def _flush_cloud(self):
        if self.pending_cloud is None:
            return
        msg, stamp = self.pending_cloud
        self.pending_cloud = None
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        try:
            now = time.monotonic()
            flat = (not self.in_stairwell and self.active_gait in (GAIT_STANDARD_BASIC, GAIT_AGILE_FLAT)
                    and self.has_motion_info and now - self.motion_info_mono < .25)
            before = self.guard.cleared_count
            self.guard.observe(cloud_xyz(msg), stamp, now, age, scan_heads(msg) if flat else None)
            if self.guard.cleared_count != before:
                self.get_logger().info(f"Ray-cleared isolated returns: {self.guard.cleared_count}")
        except (ValueError, TypeError, BufferError) as exc:
            self.guard.fault = "invalid_cloud"
            self.get_logger().warning(f"Invalid guard cloud: {exc}", throttle_duration_sec=2.0)

    def _bspline_callback(self, msg):
        if not msg.pos_pts or not msg.knots or msg.order <= 0:
            return
        stamp = msg.start_time.sec * 10**9 + msg.start_time.nanosec
        # The FSM also publishes a six-point hold on this topic, including
        # when a route times out. It must never unlock a queued moving twist.
        if len(msg.pos_pts) == 6:
            p = msg.pos_pts[0]
            if sum((v.x-p.x)**2 + (v.y-p.y)**2 + (v.z-p.z)**2
                   for v in msg.pos_pts) < 1e-12:
                self.stop_spline_ns = max(stamp, getattr(self, "stop_spline_ns", 0))
                self.spline_stamp_ns = 0
                self.awaiting_spline = True
                self.current_out = self.latest_cmd = (0., 0., 0.)
                self.has_cmd = False
                return
        if stamp <= getattr(self, "stop_spline_ns", 0):
            return
        self.spline_stamp_ns = stamp
        if self.awaiting_spline and self.path_stamp_ns and self.spline_stamp_ns >= self.path_stamp_ns:
            self.has_cmd = False
            self.awaiting_spline = False

    def _refresh_flights(self):
        self.guard.flights = []
        self.guard.confirmed = None
        try:
            self.guard.flights = build_flights(self.stair_map, self.stair_path,
                                               self.stairwell_zones, self.stair_body_height)
            if self.stairwell_zones and self.stair_path:
                self.get_logger().info(f"PCD-supported ascending flights: {len(self.guard.flights)}, "
                                       f"requested cruise: {self.stair_up_vx:.2f} m/s")
        except (ValueError, IndexError, KeyError, TypeError) as exc:
            self.get_logger().warning(f"Invalid stair prior, no ascent profile: {exc}")

    def _cancel_control(self, stamp):
        """Withdraw all authority from the interrupted route, including queued splines."""
        self.estop_wait_new_path = self.awaiting_spline = True
        self.has_cmd = False
        self.current_out = self.latest_cmd = (0., 0., 0.)
        self.route_session = self.profile_session = self.pct_profile_id = ""
        self.control_interrupted = True
        self.stair_path, self.stairwell_zones = [], []
        self.in_stairwell = False
        self.active_stairwell_zone_id = self.active_stairwell_zone_name = ""
        self.guard.flights, self.guard.confirmed = [], None
        self.gait_sm.reset_for_new_rl_session()
        self.guard_pub.publish(Bool(data=True))
        self.cancel_pub.publish(Int64(data=stamp))
        self.get_logger().warning("Navigation authority lost. Route cancelled. New operator confirmation required.")

    def _pause_callback(self, msg):
        # Pause only the requested leg. Cancel queued SCAN outputs while
        # leaving authority and localization intact for explicit resume.
        if msg.data != self.path_stamp_ns or not self.route_session:
            return
        if self.mode_monitor:
            self.mode_monitor.publish(self.route_session, lambda: self.nav_cmd_pub.publish(NavCmd()))
        self._cancel_control(msg.data)
        self.paused_stamp = str(msg.data)

    def _handoff(self, action):
        # Runs on the same executor as path, gait and velocity callbacks.
        if action == "release":
            if self.chassis.armed:
                if self.route_session:
                    self.mode_monitor.publish(self.route_session, lambda: self.nav_cmd_pub.publish(NavCmd()))
                self.chassis.armed = False
                self.control_session = ""
                self._cancel_control(self.path_stamp_ns)
            return True
        now = time.monotonic()
        if (action != "claim" or self.chassis.armed or not self.has_motion_info or
                now-self.motion_info_mono > .40 or self.motion_state != STATE_RL_CONTROL or
                not self._is_robot_stationary() or self.hard_estop_active or
                self.soft_estop_active or self.editor_estop_active):
            return False
        self.control_session = self.mode_monitor.renew(now)
        if not self.control_session:
            return False
        self.chassis.armed = True
        self.stop_reason = self.odom_fault_reason = ""
        self.control_interrupted = True  # Require a new profile for this session.
        self.pct_profile_id = self.profile_session = ""
        self.estop_wait_new_path = True
        return True

    def _control_gate(self, now):
        reason, _, session = self.mode_monitor.snapshot(now)
        previous = getattr(self, "control_session", "")
        switch = getattr(self, "chassis", None)
        if switch and not switch.armed:
            return reason or "localization_only"
        if previous and previous != session:
            self._cancel_control(self.path_stamp_ns)
            if switch:
                switch.armed = False
                self.control_session = ""
                return reason or "localization_only"
        self.control_session = session
        return reason

    def _initial_path_callback(self, msg):
        if self.editor_estop_active or self.hard_estop_active or self.soft_estop_active:
            return
        if msg is not None and len(getattr(msg, "poses", [])) >= 2:
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
            if stamp <= self.path_stamp_ns or not -0.1 <= age <= 1.0:
                return
            self.path_stamp_ns = stamp
            monitor = getattr(self, "mode_monitor", None)
            if monitor and (self._control_gate(time.monotonic()) or
                            self.motion_state != STATE_RL_CONTROL or not self.has_motion_info
                            or time.monotonic()-self.motion_info_mono > .40):
                self._cancel_control(stamp)
                return
            path = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in msg.poses]
            try:
                if msg.header.frame_id != self.map_frame or len(path) > 4096:
                    raise ValueError("invalid frame or path length")
                zones = gait_zones(path, self.stair_body_height, getattr(self, "terrain", None))
                if zones and not self.zone_adaptive_mode:
                    raise ValueError("adaptive gait disabled on a climbing route")
            except (ValueError, OverflowError) as exc:
                self.estop_wait_new_path = True
                self.current_out = self.latest_cmd = (0.0, 0.0, 0.0)
                self.has_cmd = False
                self.get_logger().error(f"Rejected gait profile: {exc}")
                return
            if monitor:
                # A delayed Path alone must never resume an interrupted patrol.
                # Re-arm only from a fresh preflight for this exact profile.
                if (self._control_gate(time.monotonic()) or
                        ((self.control_interrupted or getattr(self, "chassis", None)) and (
                            self.profile_session != self.control_session or
                            self.pct_profile_id != profile_id(path, zones, self.stair_body_height,
                                                              getattr(self, "pending_speeds", None)) or
                            time.monotonic() - self.profile_time > 3.))):
                    self._cancel_control(stamp)
                    return
                self.route_session = self.control_session
                self.route_speeds = getattr(self, "pending_speeds", None)
                self.profile_session = ""
                self.control_interrupted = False
            self.stair_path, self.stairwell_zones = path, zones
            self.active_stairwell_zone_id = ""
            self._refresh_flights()
            self.awaiting_spline = self.spline_stamp_ns < stamp
            self.current_out = self.latest_cmd = (0.0, 0.0, 0.0)
            self.has_cmd = False
            self.stop_reason = ""
            self._path_seq += 1
            self.settling = GaitSettling()
            if self.estop_wait_new_path or self.odom_jump_fault:
                self.estop_wait_new_path = False
                self.odom_jump_fault = False
                self.odom_fault_reason = ""
                self.get_logger().info(
                    f"Received fresh /initial_path (#{self._path_seq}); releasing post-E-stop/odom-fault latch."
                )

    def _odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if not 0.95 < norm2 < 1.05:
            self.odom_jump_fault = self.estop_wait_new_path = True
            self.odom_fault_reason = "invalid_orientation"
            return
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), norm2 - 2*(q.y*q.y + q.z*q.z))
        tw = msg.twist.twist.linear
        now_m = time.monotonic()
        if not (
            math.isfinite(p.x)
            and math.isfinite(p.y)
            and math.isfinite(p.z)
            and math.isfinite(tw.x)
            and math.isfinite(tw.y)
            and math.isfinite(tw.z)
        ):
            self.odom_jump_fault = True
            self.odom_fault_reason = "non_finite_odom"
            self.estop_wait_new_path = True
            self.current_out = (0.0, 0.0, 0.0)
            self.get_logger().error("Non-finite /lio/odom received! Zeroing /NAV_CMD & latching stop.")
            return
        stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if stamp_sec > 1.0:
            now_ros_sec = self.get_clock().now().nanoseconds * 1e-9
            lag = now_ros_sec - stamp_sec
            self.latest_odom_stamp_lag = round(lag, 3) if abs(lag) < 60.0 else None
        else:
            self.latest_odom_stamp_lag = None
        cur_xyz = (float(p.x), float(p.y), float(p.z))
        if max(abs(cur_xyz[0]), abs(cur_xyz[1]), abs(cur_xyz[2])) > self.odom_max_abs_coord_m:
            self.odom_jump_fault = True
            self.odom_fault_reason = "odom_diverged_bounds"
            self.estop_wait_new_path = True
            self.current_out = (0.0, 0.0, 0.0)
            self.get_logger().error(
                f"Diverged /lio/odom {cur_xyz} > {self.odom_max_abs_coord_m:.0f}m! Zeroing /NAV_CMD & latching stop.",
                throttle_duration_sec=1.0,
            )
            return
        speed_3d = math.sqrt(float(tw.x) ** 2 + float(tw.y) ** 2 + float(tw.z) ** 2)
        if (speed_3d > self.odom_max_speed_mps or abs(float(tw.z)) > self.odom_max_vz_mps) and (
            self._was_nonzero_cmd or self._path_seq > 0
        ):
            self.odom_jump_fault = True
            self.odom_fault_reason = (f"odom_vz:{tw.z:+.2f}" if abs(tw.z) > self.odom_max_vz_mps
                                      else f"odom_speed:{speed_3d:.2f}")
            self.estop_wait_new_path = True
            self.current_out = (0.0, 0.0, 0.0)
            self.latest_cmd = (0.0, 0.0, 0.0)
            self.has_cmd = False
            self.get_logger().error(
                f"Abnormal /lio/odom velocity |v|={speed_3d:.2f}m/s (vz={float(tw.z):+.2f})! "
                "Zeroing /NAV_CMD & latching stop until next /initial_path.",
                throttle_duration_sec=1.0,
            )
        elif self.latest_odom_xyz is not None and 0.0 < (now_m - self.latest_odom_mono) <= 1.0:
            dt_odom = max(0.05, now_m - self.latest_odom_mono)
            jump = math.dist(cur_xyz, self.latest_odom_xyz)
            implied_v = jump / dt_odom
            if (jump > self.odom_max_jump_m or implied_v > self.odom_max_speed_mps) and (
                self._was_nonzero_cmd or self._path_seq > 0
            ):
                self.odom_jump_fault = True
                self.odom_fault_reason = f"odom_jump_{jump:.2f}m({implied_v:.1f}mps)"
                self.estop_wait_new_path = True
                self.current_out = (0.0, 0.0, 0.0)
                self.latest_cmd = (0.0, 0.0, 0.0)
                self.has_cmd = False
                self.get_logger().error(
                    f"Sudden /lio/odom jump {jump:.2f}m ({implied_v:.1f}m/s)! "
                    "Zeroing /NAV_CMD & latching stop until next /initial_path.",
                    throttle_duration_sec=1.0,
                )
        odom_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if msg.header.frame_id != self.map_frame:
            self.guard.flights = []
        if self.guard.update_pose(cur_xyz, yaw, (q.x, q.y, q.z, q.w), odom_time) and self._path_seq:
            self.odom_jump_fault = self.estop_wait_new_path = True
            self.odom_fault_reason = "pose_jump"
            self.has_cmd = False
            self.current_out = (0.0, 0.0, 0.0)
        self.odom_vz = float(tw.z)
        self.latest_odom_xyz = cur_xyz
        self.latest_odom_mono = now_m
        if self.pending_cloud is not None and odom_time >= self.pending_cloud[1]-.05:
            self._flush_cloud()

    def _profile_callback(self, msg):
        """Compare XYZ and derived gait sections without changing active motion."""
        self.pct_profile_id = ""
        try:
            data = json.loads(msg.data)
            if getattr(self, "mode_monitor", None):
                if (self._control_gate(time.monotonic()) or
                        data.get("control_session") != self.control_session):
                    return
                self.profile_session = self.control_session
                self.profile_time = time.monotonic()
            if data["frame_id"] != self.map_frame:
                return
            path = data["points"]
            if not 2 <= len(path) <= 4096:
                return
            zones = gait_zones(path, self.stair_body_height, getattr(self, "terrain", None))
            if zones and not self.zone_adaptive_mode:
                return
            self.pending_speeds = cruise_limits(data.get("speeds"))
            self.pct_profile_id = profile_id(path, zones, self.stair_body_height, self.pending_speeds)
            self.profile_request = str(data.get("request",""))[:32]
        except (TypeError, KeyError, ValueError, IndexError, OverflowError):
            return

    def _motion_info_callback(self, msg):
        state_val, gait_val = _extract_motion_info_state_gait(msg)
        vel = _extract_motion_info_velocities(msg)
        self.has_motion_info = vel is not None and state_val is not None and bool(gait_val)
        height = getattr(getattr(msg, "data", None), "height", None)
        self.reported_height = height if isinstance(height, (float, int)) and math.isfinite(height) else None
        if self.has_motion_info:
            self.motion_info_mono = time.monotonic()
            self.measured_vel = vel
        if state_val is not None:
            if self.prev_motion_state == STATE_RL_CONTROL and state_val != STATE_RL_CONTROL and self._path_seq:
                self.estop_wait_new_path = True
                self.current_out = (0., 0., 0.)
                self.has_cmd = False
            if self.prev_motion_state != STATE_RL_CONTROL and state_val == STATE_RL_CONTROL:
                self.gait_sm.reset_for_new_rl_session()
            self.prev_motion_state = state_val
            self.motion_state = state_val
            if state_val == STATE_SOFT_ESTOP:
                if not self.soft_estop_active and (self._path_seq > 0 or self._was_nonzero_cmd):
                    self.estop_wait_new_path = True
                    self.current_out = (0.0, 0.0, 0.0)
                    self.latest_cmd = (0.0, 0.0, 0.0)
                    self.has_cmd = False
                    self.get_logger().error(
                        "Soft E-stop (state=2) observed -> latched post-E-stop hold until next /initial_path."
                    )
                self.soft_estop_active = True
            elif state_val == STATE_RL_CONTROL:
                self.soft_estop_active = False
        if gait_val is not None and gait_val != 0:
            self.active_gait = gait_val

    def _motion_state_callback(self, msg):
        data = getattr(msg, "data", None)
        if data is None or not hasattr(data, "state"):
            return
        state_val = int(data.state)
        # /MOTION_STATE is a request, only /MOTION_INFO confirms RL readiness.
        if state_val == STATE_SOFT_ESTOP:
            if not self.soft_estop_active and (self._path_seq > 0 or self._was_nonzero_cmd):
                self.estop_wait_new_path = True
                self.current_out = (0.0, 0.0, 0.0)
                self.latest_cmd = (0.0, 0.0, 0.0)
                self.has_cmd = False
            self.soft_estop_active = True
            self.get_logger().error(
                "Soft E-stop (state=2) observed on /MOTION_STATE! Zeroing /NAV_CMD & latching stop.",
                throttle_duration_sec=1.0,
            )

    def _hes_callback(self, msg):
        triggered = int(msg.data) != 0
        if triggered and not self.hard_estop_active:
            if self._path_seq > 0 or self._was_nonzero_cmd:
                self.estop_wait_new_path = True
            self.current_out = (0.0, 0.0, 0.0)
            self.latest_cmd = (0.0, 0.0, 0.0)
            self.has_cmd = False
            self.get_logger().error(
                "Hardware E-stop (/HES_STATUS=1) triggered! Zeroing /NAV_CMD & latching stop."
            )
        self.hard_estop_active = triggered

    def _is_robot_stationary(self):
        out_still = (
            abs(self.current_out[0]) < 1e-3
            and abs(self.current_out[1]) < 1e-3
            and abs(self.current_out[2]) < 1e-3
        )
        meas_still = (
            abs(self.measured_vel[0]) < 0.05
            and abs(self.measured_vel[1]) < 0.05
            and abs(self.measured_vel[2]) < 0.08
        )
        return out_still and meas_still

    def _publish_gait(self, gait_code):
        if self.dryrun or self.gait_cmd_pub is None or Gait is None:
            return
        self.gait_seq += 1
        now_msg = self.get_clock().now().to_msg()
        msg = Gait()
        msg.header.frame_id = self.gait_seq
        msg.header.timestamp.sec = int(now_msg.sec)
        msg.header.timestamp.nsec = int(now_msg.nanosec)
        msg.data.gait = int(gait_code)
        if not self.mode_monitor.publish(self.route_session, lambda: self.gait_cmd_pub.publish(msg)):
            return
        self.get_logger().info(
            f"Published /GAIT request: {GAIT_NAMES.get(gait_code, hex(gait_code))} "
            f"(current={GAIT_NAMES.get(self.active_gait, str(self.active_gait))})"
        )

    def _sensor_fault(self, now_mono):
        if self.clock_guard.fault:
            return "clock_step_restart"
        if not self.dryrun and (not self.has_motion_info or now_mono - self.motion_info_mono > 0.40):
            return "motion_info_timeout"
        if self.latest_odom_xyz is None or now_mono - self.latest_odom_mono > self.odom_timeout_sec:
            return "odom_timeout"
        lag = self.latest_odom_stamp_lag
        if lag is None or lag < -0.10 or lag + now_mono - self.latest_odom_mono > self.odom_max_stamp_lag_sec:
            return "odom_stamp"
        return self.guard.health(now_mono)

    def _compute_safe_command(self, now_mono):
        # RL(17) alone does not imply navigation mode. A manual takeover
        # cancels the current route, even if the remote switches back later.
        if self.mode_monitor:
            reason = self._control_gate(now_mono)
            if reason:
                self.guard_reason = reason
                self.estop_wait_new_path = True
                self.has_cmd = False
                self.current_out = self.latest_cmd = (0.0, 0.0, 0.0)
                self.last_tick_mono = now_mono
                return self.current_out
        self.guard_reason = self._sensor_fault(now_mono)
        if self.mode_monitor and not self.route_session:
            self.current_out = self.latest_cmd = (0., 0., 0.)
            self.last_tick_mono = now_mono
            return self.current_out
        if self.guard_reason:
            if self.auto_set_gait and not self.dryrun:
                self.settling.clear_samples()
            if self._was_nonzero_cmd or (self.has_cmd and any(self.latest_cmd)):
                if not self.estop_wait_new_path:
                    self.get_logger().error(f"Latched stop on sensor fault: {self.guard_reason}")
                    self.odom_fault_reason = self.guard_reason
                self.estop_wait_new_path = True
            self.current_out = (0.0, 0.0, 0.0)
            self.last_tick_mono = now_mono
            return self.current_out
        dt = max(0.0, min(0.5, now_mono - self.last_tick_mono))
        self.last_tick_mono = now_mono

        # 1. 硬/软急停或编辑器软件急停：立即归零（不走斜坡）
        if self.hard_estop_active or self.soft_estop_active or self.editor_estop_active:
            self.current_out = (0.0, 0.0, 0.0)
            self.get_logger().warning(
                "E-stop active (hard=%s, soft=%s, editor=%s); publishing zero velocity"
                % (self.hard_estop_active, self.soft_estop_active, self.editor_estop_active),
                throttle_duration_sec=2.0,
            )
            return self.current_out

        # 1.2 解除急停防窜车保护：旧轨迹未重新下发前保持零速，避免 closed_loop_controller 残留速度突然起步
        if self.estop_wait_new_path:
            self.current_out = (0.0, 0.0, 0.0)
            self.get_logger().info(
                "Post-E-stop safety latch active: waiting for new /initial_path before resuming motion",
                throttle_duration_sec=2.0,
            )
            return self.current_out

        if not self.dryrun and self.motion_state != STATE_RL_CONTROL:
            self.current_out = (0.0, 0.0, 0.0)
            self.get_logger().warning(
                f"Robot motion_state={self.motion_state} != RL(17); holding zero velocity",
                throttle_duration_sec=2.0,
            )
            return self.current_out

        # 1.3 运行期 /lio/odom 活性与跳变保护：定位断流或突然跳飞时立即归零并锁止防盲跑
        raw_nonzero = (
            self.has_cmd
            and (now_mono - self.last_cmd_mono) <= self.cmd_timeout_sec
            and max(abs(self.latest_cmd[0]), abs(self.latest_cmd[1]), abs(self.latest_cmd[2])) > 1e-3
        )
        odom_safe, odom_reason = evaluate_odom_safety(
            now_mono=now_mono,
            latest_odom_mono=self.latest_odom_mono,
            timeout_sec=self.odom_timeout_sec,
            jump_fault=self.odom_jump_fault,
            require_live_odom=(self.require_live_odom and not self.dryrun),
            has_active_motion=(raw_nonzero or self._was_nonzero_cmd),
            stamp_lag_sec=self.latest_odom_stamp_lag,
            max_stamp_lag_sec=self.odom_max_stamp_lag_sec,
        )
        if not odom_safe:
            if self._was_nonzero_cmd or raw_nonzero:
                self.estop_wait_new_path = True
            self.current_out = (0.0, 0.0, 0.0)
            self.get_logger().error(
                f"Runtime /lio/odom safety trip ({odom_reason}); holding zero /NAV_CMD!",
                throttle_duration_sec=1.0,
            )
            return self.current_out

        # 1.5 楼梯间坐标范围自适应判断（进入楼梯间时强制切/保持 0x3003 楼梯步态并收紧爬楼速度上限）
        eff_max_vx, eff_max_vy, eff_max_vyaw = self.max_vx, self.max_vy, self.max_vyaw
        if self.zone_adaptive_mode:
            zone_eval = evaluate_zone_motion_profile(
                robot_xyz=self.latest_odom_xyz,
                stairwell_zones=self.stairwell_zones,
                flat_limits=(self.max_vx, self.max_vy, self.max_vyaw),
                stair_limits=(
                    min(self.max_vx, self.stair_max_vx),
                    min(self.max_vy, self.stair_max_vy),
                    min(self.max_vyaw, self.stair_max_vyaw),
                ),
                flat_gait=self.flat_zone_gait_code,
                margin_xy=self.stair_zone_margin_xy,
                margin_z=self.stair_zone_margin_z,
                previous_id=self.active_stairwell_zone_id,
            )
            prev_in_stair = self.in_stairwell
            self.in_stairwell = zone_eval["in_stairwell"]
            self.active_stairwell_zone_id = zone_eval["active_zone_id"]
            self.active_stairwell_zone_name = zone_eval["active_zone_name"]
            self.active_speed_profile = zone_eval["profile"]
            eff_max_vx, eff_max_vy, eff_max_vyaw = zone_eval["limits"]
            self.active_limits = zone_eval["limits"]
            if self.auto_set_gait:
                self.gait_sm.set_target_gait(zone_eval["target_gait"])
            if self.in_stairwell and not prev_in_stair:
                self.get_logger().info(
                    f"Entered stairwell zone '{self.active_stairwell_zone_name}' -> "
                    f"enforcing 0x3003 stair gait & limits=({eff_max_vx:.2f}, {eff_max_vy:.2f}, {eff_max_vyaw:.2f})"
                )
            elif not self.in_stairwell and prev_in_stair:
                self.get_logger().info(
                    f"Exited stairwell zone -> restored flat limits=({eff_max_vx:.2f}, {eff_max_vy:.2f}, {eff_max_vyaw:.2f})"
                )
        else:
            self.in_stairwell = False
            self.active_stairwell_zone_id = ""
            self.active_stairwell_zone_name = ""
            self.active_speed_profile = "flat"
            self.active_limits = (eff_max_vx, eff_max_vy, eff_max_vyaw)

        # 2. 自动步态切换（敏捷-楼梯 0x3003）：仅在非 dryrun、RL(17) 且静止时下发 /GAIT
        if self.in_stairwell and not self.auto_set_gait and not self.dryrun and self.active_gait != GAIT_AGILE_STAIR:
            self.guard_reason = "stair_gait_required"
            self.current_out = (0.0, 0.0, 0.0)
            return self.current_out
        if self.auto_set_gait and not self.dryrun:
            # Stop before requesting a different gait. After feedback matches,
            # require continuous stability, then discard all pre-transition twists.
            stationary = self._is_robot_stationary()
            matched = self.active_gait == self.gait_sm.target_gait
            was_ready = self.settling.ready and self.settling.target == self.gait_sm.target_gait
            reason = self.settling.step(now_mono, self.gait_sm.target_gait, matched,
                                        stationary, self.motion_info_mono,
                                        self.reported_height, self.latest_odom_mono,
                                        self.latest_odom_xyz[2], self.odom_vz)
            if reason or not was_ready:
                self.has_cmd = False
                self.current_out = self.latest_cmd = (0., 0., 0.)
                self.guard_reason = reason
                if reason == "gait_timeout":
                    self.odom_fault_reason = reason
                    self.estop_wait_new_path = True
                    self.get_logger().error("Gait transition failed to settle; new path required")
                    return self.current_out
            gait_to_send, gait_ready = self.gait_sm.step(
                now_mono=now_mono,
                motion_state=self.motion_state,
                active_gait=self.active_gait,
                is_stationary=stationary,
                dryrun=self.dryrun,
            )
            if gait_to_send is not None:
                self._publish_gait(gait_to_send)
            if matched and reason:
                return self.current_out
            if not gait_ready:
                self.current_out = (0.0, 0.0, 0.0)
                self.get_logger().info(
                    f"Waiting for gait {GAIT_NAMES.get(self.gait_sm.target_gait, hex(self.gait_sm.target_gait))} "
                    f"(current={GAIT_NAMES.get(self.active_gait, str(self.active_gait))}, state={self.motion_state}); "
                    "holding zero /NAV_CMD",
                    throttle_duration_sec=2.0,
                )
                return self.current_out

        # 3. 等到当前路线的 B 样条到达，杜绝旧轨迹指令在解锁后重新生效。
        if self.awaiting_spline or not self.has_cmd or (now_mono - self.last_cmd_mono) > self.cmd_timeout_sec:
            self.current_out = (0.0, 0.0, 0.0)
            return self.current_out

        # 4. 步态死区适配 + 安全限幅（分轴 stop_epsilon 防止微小横向/偏航误差触发死区抖动）
        gait = GAIT_AGILE_STAIR if self.dryrun and self.in_stairwell else self.active_gait
        dz_x, dz_y, dz_yaw = select_gait_deadzones(gait, self.default_gait)
        raw_x, raw_y, raw_yaw = self.latest_cmd
        self.guard.zone_id = self.active_stairwell_zone_id if self.in_stairwell else None
        if (self.in_stairwell and gait == GAIT_AGILE_STAIR and raw_x > 0.
                and abs(raw_y) < self.stop_epsilon_y):
            limit = self.guard.up_limit(now_mono, self.stair_up_vx, eff_max_vx)
            # Avoid toggling the 0.40 rad/s stair yaw deadzone and braking
            # repeatedly for small tracking corrections after a switchback.
            # Keep the correction if projected to drift outside the centre.
            if (limit > eff_max_vx and abs(raw_yaw) < .30 and abs(raw_y) < .10
                    and self.guard.stays_centered()):
                raw_yaw = 0.
            if abs(raw_yaw) < self.stop_epsilon_yaw:
                eff_max_vx = limit
        # The web operator can lower the final cap, never raise a gait/guard limit.
        if getattr(self, "route_speeds", None):
            eff_max_vx = min(eff_max_vx, self.route_speeds[int(self.in_stairwell)])
        self.active_limits = (eff_max_vx, eff_max_vy, eff_max_vyaw)
        tgt_x = apply_deadzone(raw_x, dz_x, self.stop_epsilon_x, eff_max_vx, self.deadzone_mode)
        # Only dry-run lacks chassis feedback. Use the configured flat gait
        # there, leaving an unknown physical gait on the original thresholds.
        profile = parse_gait_code(self.default_gait) if self.dryrun and gait is None else gait
        tgt_y = tracking_axis(raw_y, dz_y, self.stop_epsilon_y, eff_max_vy,
                              self.deadzone_mode, .05, tgt_x, profile, self.in_stairwell)
        tgt_yaw = tracking_axis(raw_yaw, dz_yaw, self.stop_epsilon_yaw, eff_max_vyaw,
                                self.deadzone_mode, .04, tgt_x, profile, self.in_stairwell)

        # 5. 变化率限制（目标为 0 时直接归零保证迅速制动）
        out_x = 0.0 if tgt_x == 0.0 else apply_rate_limit(self.current_out[0], tgt_x, self.max_acc_x, dt)
        # A lower cap takes effect immediately even if the previous
        # ascent command would otherwise decay over several bridge ticks.
        out_x = min(out_x, eff_max_vx)
        out_y = 0.0 if tgt_y == 0.0 else apply_rate_limit(self.current_out[1], tgt_y, self.max_acc_y, dt)
        out_yaw = 0.0 if tgt_yaw == 0.0 else apply_rate_limit(self.current_out[2], tgt_yaw, self.max_acc_yaw, dt)

        # Evaluate the full target as well as the ramp and actual speed. Resetting
        # the ramp after a stop must not allow a sequence of short forward pulses.
        target = (tgt_x, tgt_y, tgt_yaw)
        limited = (out_x, out_y, out_yaw)
        stair = self.in_stairwell
        self.guard.flat_confirmed = (not stair and self.active_gait == GAIT_AGILE_FLAT
                                     and self.has_motion_info and now_mono-self.motion_info_mono < .25)
        self.guard_reason = self.guard.check(now_mono, target, self.measured_vel, stair)
        if not self.guard_reason and limited != target:
            self.guard_reason = self.guard.check(now_mono, limited, (0.0, 0.0, 0.0), stair)
        if self.guard_reason == "obstacle" and stair:
            original_hit = self.guard.last_hit
            correction = stair_heading_only(self.guard, now_mono, target, limited,
                                             self.measured_vel, self.current_out)
            if correction is not None:
                self.guard_reason = ""
                limited = correction
            else:
                self.guard.last_hit = original_hit
        if self.guard_reason:
            self.current_out = (0.0, 0.0, 0.0)
            self.get_logger().warning(f"Collision guard: {self.guard_reason} "
                                      f"(flat={self.guard.flat_confirmed}, top={self.guard.flat_top}, "
                                      f"synced={self.guard.cloud_synced}, hit={self.guard.last_hit})",
                                      throttle_duration_sec=1.0)
            return self.current_out
        self.current_out = limited
        return self.current_out

    def _maybe_publish_status(self, now_mono):
        if (now_mono - self.last_status_mono) < 0.5:
            return
        self.last_status_mono = now_mono
        dz_x, dz_y, dz_yaw = select_gait_deadzones(self.active_gait, self.default_gait)
        mode, session = None, ""
        left, right = None, None
        if self.mode_monitor:
            _, mode, session = self.mode_monitor.snapshot(now_mono)
            left, right = self.mode_monitor.battery(now_mono)
        if self.chassis and (not self.chassis.armed or session != self.control_session):
            session = ""
        payload = {
            "chassis_id": self.chassis.id if self.chassis else "",
            "chassis_claimed": bool(session) if self.chassis else not self.dryrun,
            "stationary": bool(self.has_motion_info and now_mono-self.motion_info_mono < .40
                               and self._is_robot_stationary()),
            "dryrun": self.dryrun,
            "usage_mode": mode,
            "battery_left": left,
            "battery_right": right,
            "motion_fresh": bool(self.has_motion_info and now_mono-self.motion_info_mono < .40),
            "control_session": session,
            "control_interrupted": self.control_interrupted,
            "waiting_for_route": bool(self.chassis and session and not self.route_session),
            "guard_reason": self.guard_reason,
            "obstacle_hit": self.guard.last_hit if self.guard_reason == "obstacle" else None,
            "cloud_synced": self.guard.cloud_synced,
            "isolated_cleared": self.guard.cleared_count,
            "stair_flights": len(self.guard.flights),
            "stair_up_vx": self.stair_up_vx,
            "route_speeds": self.route_speeds,
            "stair_confirmed": bool(self.in_stairwell and not self.guard.health(now_mono)
                                    and self.guard.flight_state()),
            "stair_matches": self.guard.matches,
            "stair_extra_hits": self.guard.extra_hits,
            "measured_vel": list(self.measured_vel),
            "cloud_age_sec": round(now_mono - self.guard.frames[-1][0], 3) if self.guard.frames else None,
            "motion_state": self.motion_state,
            "has_motion_info": self.has_motion_info,
            "reported_height": (self.reported_height if self.has_motion_info
                                and now_mono-self.motion_info_mono < .40 else None),
            "active_gait": self.active_gait,
            "active_gait_name": GAIT_NAMES.get(self.active_gait, "unknown"),
            "target_gait": self.gait_sm.target_gait,
            "target_gait_name": GAIT_NAMES.get(self.gait_sm.target_gait, hex(self.gait_sm.target_gait)),
            "auto_set_gait": self.auto_set_gait,
            "gait_confirmed": self.gait_sm.confirmed and (self.dryrun or self.settling.ready),
            "stop_reason": self.stop_reason,
            "hard_estop": self.hard_estop_active,
            "soft_estop": self.soft_estop_active,
            "editor_estop": self.editor_estop_active,
            "estop_wait_new_path": self.estop_wait_new_path,
            "odom_jump_fault": self.odom_jump_fault,
            "odom_fault_reason": self.odom_fault_reason,
            "odom_stamp_lag_sec": self.latest_odom_stamp_lag,
            "path_seq": self._path_seq,
            "paused_stamp": self.paused_stamp,
            "awaiting_spline": self.awaiting_spline,
            "deadzone": [dz_x, dz_y, dz_yaw],
            "limits": [round(v, 3) for v in self.active_limits],
            "cmd_out": [round(v, 3) for v in self.current_out],
            "in_stairwell": self.in_stairwell,
            "active_stairwell_zone_id": self.active_stairwell_zone_id,
            "active_stairwell_zone_name": self.active_stairwell_zone_name,
            "stairwell_zone_count": len(self.stairwell_zones),
            "pct_profile_id": self.pct_profile_id,
            "profile_request": self.profile_request,
            "gait_zone_bounds": zone_bounds(self.stairwell_zones) if self.zone_adaptive_mode else [],
            "active_speed_profile": self.active_speed_profile,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.status_pub.publish(msg)

    def _on_timer(self):
        if self.chassis:
            self.chassis.poll(self._handoff)
        self._flush_cloud()
        now_mono = time.monotonic()
        if self.clock_guard.update(now_mono, time.time()):
            self.estop_wait_new_path = True
            self.has_cmd = False
            self.latest_cmd = (0.0, 0.0, 0.0)
        vx, vy, vyaw = self._compute_safe_command(now_mono)
        if self.estop_wait_new_path and not self.stop_reason and self.route_session:
            # Retain the first cause across subsequent sensor recovery.
            self.stop_reason = ("hardware_estop" if self.hard_estop_active else
                                "soft_estop" if self.soft_estop_active else
                                "editor_estop" if self.editor_estop_active else
                                self.odom_fault_reason or self.guard_reason or "rl_exit")
        hold = Bool()
        hold.data = bool(self.guard_reason or self.awaiting_spline or self.estop_wait_new_path or self.editor_estop_active
                         or self.hard_estop_active or self.soft_estop_active
                         or (not self.dryrun and (self.motion_state != STATE_RL_CONTROL
                             or (self.auto_set_gait and self.active_gait != self.gait_sm.target_gait))))
        self.guard_pub.publish(hold)
        # Permission is short lived and bound to this exact path. Stale,
        # missing or unconfirmed feedback retains SCAN's conservative cap.
        flat = (self.zone_adaptive_mode and self._path_seq and not hold.data and not self.in_stairwell
                and (self.dryrun or self.active_gait in (GAIT_STANDARD_BASIC, GAIT_AGILE_FLAT)))
        self.flat_pub.publish(Int64(data=self.path_stamp_ns if flat else 0))
        if self.stair_up_vx > 0.:
            self.climb_pub.publish(Bool(data=bool(not hold.data and self.in_stairwell
                                               and self.active_limits[0] > self.stair_max_vx and vx > 0.)))
        self._maybe_publish_status(now_mono)

        nonzero = (abs(vx) > 1e-3) or (abs(vy) > 1e-3) or (abs(vyaw) > 1e-3)
        if nonzero and (not self._was_nonzero_cmd or (now_mono - self._last_cmd_log_mono) >= 0.5):
            self._last_cmd_log_mono = now_mono
            rx, ry, raw_yaw = self.latest_cmd
            odom_s = (
                f"({self.latest_odom_xyz[0]:.2f},{self.latest_odom_xyz[1]:.2f},{self.latest_odom_xyz[2]:.2f})"
                if self.latest_odom_xyz
                else "none"
            )
            self.get_logger().info(
                f"[NAV_CMD] raw=({rx:+.2f},{ry:+.2f},{raw_yaw:+.2f}) -> "
                f"out=({vx:+.2f},{vy:+.2f},{vyaw:+.2f}) odom={odom_s} profile={self.active_speed_profile}"
            )
        elif not nonzero and self._was_nonzero_cmd:
            self._last_cmd_log_mono = now_mono
            self.get_logger().info("[NAV_CMD] -> ZERO (0.00, 0.00, 0.00)")
        self._was_nonzero_cmd = nonzero

        if self.dryrun:
            twist = Twist()
            twist.linear.x = float(vx)
            twist.linear.y = float(vy)
            twist.angular.z = float(vyaw)
            self.dryrun_pub.publish(twist)
            return

        if self.nav_cmd_pub is not None and (not self.chassis or self.chassis.armed):
            self.frame_seq += 1
            now_msg = self.get_clock().now().to_msg()
            msg = NavCmd()
            msg.header.frame_id = self.frame_seq
            msg.header.timestamp.sec = int(now_msg.sec)
            msg.header.timestamp.nsec = int(now_msg.nanosec)
            msg.data.x_vel = float(vx)
            msg.data.y_vel = float(vy)
            msg.data.yaw_vel = float(vyaw)
            self.mode_monitor.publish(self.route_session, lambda: self.nav_cmd_pub.publish(msg),
                                      lambda: self.nav_cmd_pub.publish(NavCmd()))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TwistToNavCmdBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            # A closed ROS context cannot publish a final command.
            if (rclpy.ok() and not node.dryrun and node.nav_cmd_pub is not None
                    and (not node.chassis or node.chassis.armed)):
                zero = NavCmd()
                node.mode_monitor.publish(node.route_session, lambda: node.nav_cmd_pub.publish(zero),
                                          lambda: node.nav_cmd_pub.publish(zero))
            if node.mode_monitor:
                node.mode_monitor.stop()
            if node.chassis:
                node.chassis.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
