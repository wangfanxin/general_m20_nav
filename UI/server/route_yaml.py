"""Serialize and reverse ground waypoints for the web console."""
import math
import os
import yaml


DEFAULT_BODY_HEIGHT = 0.50


def format_float(value):
    """格式化为始终含小数点的 YAML 浮点数，确保 ROS 2 按 DOUBLE_ARRAY 解析。"""
    val = float(value)
    if val == 0.0:
        return "0.0"
    text = f"{val:.4f}".rstrip("0")
    if text.endswith("."):
        text += "0"
    return "0.0" if text in ("", "-0.0") else text


def atomic_write(path, content):
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(content)
    os.replace(tmp, path)


def body_pose_to_ground_point(x, y, z, body_height, flat_z=None):
    """将机身原点坐标 (x, y, z) 减去一次 body_height 换算为地面/踏面 3D 点。"""
    if not all(math.isfinite(float(v)) for v in (x, y, z, body_height)):
        return None
    gz = float(flat_z) if flat_z is not None else (float(z) - float(body_height))
    return (float(x), float(y), gz)


def build_reference_path_yaml(waypoints, frame_id="world", publish_delay_sec=0.5, body_height=DEFAULT_BODY_HEIGHT):
    """生成 reference_path_publisher.py 可直接加载的参数 YAML 文本。"""
    lines = [
        "# ==============================================================================",
        "# SCAN-Planner Mode 3 连续 3D 参考路径（地面/踏面高度）",
        f"# Recorded with body_height={format_float(body_height)} m (planner adds body_height once).",
        f"# Total waypoints: {len(waypoints)}",
        "# ==============================================================================",
        "",
        "reference_path_publisher:",
        "  ros__parameters:",
        f"    frame_id: {frame_id}",
        f"    publish_delay_sec: {format_float(publish_delay_sec)}",
        "    waypoints:",
    ]
    if not waypoints:
        lines.append("      []")
    else:
        for idx, (x, y, z) in enumerate(waypoints):
            prefix = "      [" if idx == 0 else "       "
            suffix = "]" if idx == len(waypoints) - 1 else ","
            lines.append(
                f"{prefix}{format_float(x)}, {format_float(y)}, {format_float(z)}{suffix}"
            )
    return "\n".join(lines) + "\n"


def reverse_route_file(src_path, dst_path):
    """读取已有 Mode 3 路线 YAML 并生成逆序路线文件（2F -> 1F）。"""
    with open(src_path, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    params = data.get("reference_path_publisher", {}).get("ros__parameters", {})
    frame_id = str(params.get("frame_id", "world"))
    delay = float(params.get("publish_delay_sec", 0.5))
    raw = params.get("waypoints", [])
    if not raw or len(raw) < 6 or len(raw) % 3 != 0:
        raise ValueError(f"Invalid waypoints in {src_path}")
    pts = [
        (float(raw[i]), float(raw[i + 1]), float(raw[i + 2]))
        for i in range(0, len(raw), 3)
    ]
    pts.reverse()
    content = build_reference_path_yaml(pts, frame_id=frame_id, publish_delay_sec=delay)
    atomic_write(dst_path, content)
    return len(pts)
