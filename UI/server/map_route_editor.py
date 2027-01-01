#!/usr/bin/env python3
"""M20 PCT point selection, validation and Mode 3 delivery to SCAN."""

import argparse
import hashlib
import json
import logging
import math
import os
from contextlib import contextmanager
import shutil
import struct
import subprocess
import sys
import threading
import time
import urllib.parse
import webbrowser
from pathlib import Path
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import yaml

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
if os.path.isdir(os.path.join(_ROOT, "m20", "runtime")):
    sys.path[:0] = [_ROOT, os.path.join(_ROOT, "m20", "runtime"), os.path.join(_ROOT, "pct")]


from route_yaml import atomic_write, build_reference_path_yaml  # noqa: E402
from m20_floor_preview import body_preview, floor_preview, read_track  # noqa: E402
from m20_patrol import Patrol, indices, route_marks  # noqa: E402
from m20_pct import (DESKTOP, PREFERRED_HEIGHT, RES, Tomogram, gait_zones,  # noqa: E402
                     GUARD_HALF_WIDTH, PLAN_HALF_WIDTH, cruise_limits, machine_envelope, profile_id)
from stairwell_planner import (auto_propose_stairwell_zones, detect_floors_and_heights,
                               find_active_stairwell_zone)  # noqa: E402
from validate_map import _dtype_char, parse_pcd_header  # noqa: E402


# ==============================================================================
# 1. PCD 点云加载与楼层高程分层检测（纯 Python + NumPy，离线可用）
# ==============================================================================
def load_pcd_points(pcd_path):
    """加载 ASCII / Binary PCD 文件，返回有限点数组 shape=(N, 3) float32。"""
    if not pcd_path or not os.path.isfile(pcd_path):
        raise FileNotFoundError(f"PCD file not found: {pcd_path}")

    with open(pcd_path, "rb") as handle:
        header, data_offset = parse_pcd_header(handle)
        fields = header.get("FIELDS", [])
        sizes = [int(v) for v in header.get("SIZE", [])]
        types = header.get("TYPE", [])
        counts = [int(v) for v in header.get("COUNT", ["1"] * len(fields))]
        declared = int(header.get("POINTS", ["0"])[0])
        data_mode = header.get("DATA", ["unknown"])[0].lower()

        if declared <= 0:
            return np.zeros((0, 3), dtype=np.float32)
        if not all(axis in fields for axis in ("x", "y", "z")):
            raise ValueError(f"PCD missing x/y/z fields: {fields}")
        ix, iy, iz = fields.index("x"), fields.index("y"), fields.index("z")

        if data_mode == "ascii":
            rows = []
            for raw_line in handle:
                cols = raw_line.decode("ascii", errors="replace").split()
                if len(cols) <= max(ix, iy, iz):
                    continue
                try:
                    pt = (float(cols[ix]), float(cols[iy]), float(cols[iz]))
                except ValueError:
                    continue
                if all(math.isfinite(v) for v in pt):
                    rows.append(pt)
            if not rows:
                return np.zeros((0, 3), dtype=np.float32)
            return np.asarray(rows, dtype=np.float32)

        if data_mode == "binary":
            offsets = []
            cursor = 0
            for size, count in zip(sizes, counts):
                offsets.append(cursor)
                cursor += size * count
            point_step = cursor
            fmt_x = _dtype_char(types[ix], sizes[ix])
            fmt_y = _dtype_char(types[iy], sizes[iy])
            fmt_z = _dtype_char(types[iz], sizes[iz])
            if not (fmt_x and fmt_y and fmt_z):
                raise ValueError("Unsupported binary PCD x/y/z field type")

            handle.seek(data_offset)
            payload = handle.read(point_step * declared)
            actual = len(payload) // point_step
            if actual <= 0:
                return np.zeros((0, 3), dtype=np.float32)

            np_dtype = np.dtype(
                {
                    "names": ["x", "y", "z"],
                    "formats": [f"<{fmt_x}", f"<{fmt_y}", f"<{fmt_z}"],
                    "offsets": [offsets[ix], offsets[iy], offsets[iz]],
                    "itemsize": point_step,
                }
            )
            arr = np.frombuffer(payload[: actual * point_step], dtype=np_dtype)
            pts = np.column_stack(
                (
                    arr["x"].astype(np.float32),
                    arr["y"].astype(np.float32),
                    arr["z"].astype(np.float32),
                )
            )
            mask = np.isfinite(pts).all(axis=1)
            return pts[mask]

        raise ValueError(f"Unsupported PCD DATA mode: '{data_mode}' (only ascii/binary supported)")


class PlanningCache:
    """Immutable map snapshot. Spatial tiles and one PCT tomogram are shared by HTTP workers."""

    def __init__(self, points, track=None, height=.50, envelope=None):
        self.points = points
        self.envelope = machine_envelope() if envelope is None else envelope
        if self.envelope.source == "measured" and abs(height-.50) > 1e-6:
            raise ValueError("动态外形标定需要与 0.50 m 的 base_link 参考高度一致")
        self.track, self.height = track, height
        self.bounds = (points.min(axis=0), points.max(axis=0)) if len(points) else None
        self.map_id = hashlib.sha256(np.ascontiguousarray(points, dtype="<f4")).hexdigest()
        self._pct = None
        self.desktop = None
        self.onboard = False
        self._coverage = None
        self._coverage_lock = threading.Lock()
        self._lock = threading.Lock()
        # Small tiles for the narrow swept segments; preserve every raw point.
        self.tile_size = .5
        xy = np.floor(points[:, :2] / self.tile_size).astype(np.int64)
        keys = (xy[:, 0] << 32) | (xy[:, 1] & 0xffffffff)
        order = np.argsort(keys, kind="stable")
        keys = keys[order]
        self._sorted = points[order]
        starts = np.flatnonzero(np.r_[True, keys[1:] != keys[:-1]]) if len(keys) else []
        self._tiles = {int(keys[i]): self._sorted[i:j]
                       for i, j in zip(starts, np.r_[starts[1:], len(keys)])}

    def nearby(self, x, y, radius):
        tiles = []
        for i in range(math.floor((x - radius) / self.tile_size), math.floor((x + radius) / self.tile_size) + 1):
            for j in range(math.floor((y - radius) / self.tile_size), math.floor((y + radius) / self.tile_size) + 1):
                tile = self._tiles.get((i << 32) | (j & 0xffffffff))
                if tile is not None:
                    tiles.append(tile)
        if len(tiles)==1:
            return tiles[0]
        return np.concatenate(tiles) if tiles else self.points[:0]

    def pct(self):
        with self._lock:
            if self._pct is None:
                self._pct = Tomogram(self.points, self.track, self.height, self.envelope)
            return self._pct

    def track_coverage(self):
        """Read-only map audit. Never turn poses into supports or waypoints."""
        if self.track is None:
            raise ValueError("这份地图没有匹配的 BIEVR 录制轨迹")
        pct = self.pct()
        with self._coverage_lock:
            if self._coverage is None:
                self._coverage = self._sample_track(pct)
            return self._coverage

    def _sample_track(self, pct):
        path = np.asarray(self.track, dtype=float)
        s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))]
        if not np.isfinite(s[-1]) or not RES <= s[-1] <= 2000:
            raise ValueError("录制轨迹过短或超过 2 km，无法计算覆盖率")
        u = np.arange(0., s[-1], RES)
        poses = np.stack([np.interp(u, s, col) for col in path.T], axis=1)
        poses[:,2] -= self.height
        missing = np.zeros(len(u), dtype=bool)
        body = np.zeros(len(u), dtype=bool)
        areas = set()
        for i, (x,y,z) in enumerate(poses):
            ids, dist = pct._near(x, y, .20001)
            dz = np.abs(pct.xyz[ids, 2] - z)
            ok = dz <= .22
            if ok.any():
                index = ids[ok][np.argmin(dist[ok]+dz[ok])]
                areas.add(int(pct.cells[index, 4]))
                continue
            missing[i] = True
            dx,dy,h = (self.nearby(x,y,PLAN_HALF_WIDTH) - [x,y,z]).T
            body[i] = np.any((dx*dx + dy*dy <= PLAN_HALF_WIDTH**2) &
                             (h >= .29) & (h <= self.envelope.minimum))
        limits = np.flatnonzero(np.diff(np.r_[False,missing,False])).reshape(-1,2)
        gaps = []
        for a,b in limits:
            lo,hi = u[a], min(s[-1], b*RES)
            gaps.append(dict(start_m=round(float(lo),2), end_m=round(float(hi),2),
                             length_m=round(float(hi-lo),2), hits=int(body[a:b].sum()),
                             samples=int(b-a), ground=poses[(a+b-1)//2].round(3).tolist()))
        return dict(ok=True, map_id=self.map_id, samples=len(u), covered=int((~missing).sum()),
                    with_body_hits=int(body.sum()), components=len(areas), length_m=round(float(s[-1]),2),
                    step_m=RES, half_width_m=PLAN_HALF_WIDTH, clearance_m=self.envelope.minimum,
                    gaps=sorted(gaps,key=lambda g:-g["length_m"])[:5])


def _build_layers_from_floors(points, floors, story_heights):
    """自动生成展示切片，不参与规划。"""
    layers = []
    sorted_zs = sorted(float(f["z_floor"]) for f in floors) if floors else []
    for i, fl in enumerate(floors):
        zf = round(float(fl["z_floor"]), 3)
        z_prev = sorted_zs[i - 1] if i > 0 and i < len(sorted_zs) else None
        z_next = sorted_zs[i + 1] if (i + 1) < len(sorted_zs) else None
        # 普适相邻层感知切片带：兼容大尺度长走廊点云高程缓坡/漂移，同时严防切入上下相邻楼层
        auto_zmin = max(zf - 0.65, z_prev + 1.90) if z_prev is not None else (zf - 0.65)
        auto_zmax = min(zf + 2.15, z_next - 0.85) if z_next is not None else (zf + 2.65)
        zmin = round(float(min(fl.get("z_min", auto_zmin), auto_zmin)), 2)
        zmax = round(float(max(fl.get("z_max", auto_zmax), auto_zmax)), 2)
        if z_prev is not None:
            zmin = round(max(zmin, z_prev + 1.85), 2)
        if z_next is not None:
            zmax = round(min(zmax, z_next - 0.80), 2)
        layers.append(
            {
                "id": fl.get("id") or f"floor_{i + 1}",
                "floor_index": i + 1,
                "name": fl.get("name") or f"{i + 1}F (z={zf:+.2f}m)",
                "z_min": zmin,
                "z_max": zmax,
                "z_floor": zf,
                "area_m2": fl.get("area_m2", 0.0),
                "walk_m2": fl.get("walk_m2", 0.0),
                "kind": "floor",
            }
        )

    for st in story_heights:
        za = float(st["z_lower"])
        zb = float(st["z_upper"])
        layers.append(
            {
                "id": st["id"],
                "name": f"楼梯间 {st['label']} (ΔH={st['delta_h_m']:.2f}m)",
                "z_min": round(za - 0.30, 2),
                "z_max": round(zb + 0.80, 2),
                "z_floor": round(za, 3),
                "delta_h_m": st["delta_h_m"],
                "kind": "stair",
            }
        )

    if points is not None and len(points) > 0:
        z_min_all = float(points[:, 2].min())
        z_max_all = float(points[:, 2].max())
    else:
        z_min_all, z_max_all = -1.0, 5.0
    layers.append(
        {
            "id": "all",
            "name": f"全图 ({z_min_all:+.1f}~{z_max_all:+.1f}m)",
            "z_min": round(z_min_all - 0.1, 2),
            "z_max": round(z_max_all + 0.1, 2),
            "z_floor": layers[0]["z_floor"] if layers else -0.45,
            "kind": "all",
        }
    )
    return layers


def detect_z_layers(points, bin_size=0.10, min_sep_m=1.2):
    """基于点云高程分布与建筑净空自动识别多楼层平层切片、层高与楼梯过渡段（自动滤除天花板）。"""
    if points is None or len(points) == 0:
        return [
            {
                "id": "all",
                "name": "全图 (空)",
                "z_min": -1.0,
                "z_max": 5.0,
                "z_floor": -0.45,
                "kind": "all",
            }
        ]
    floors, story_heights, _landings = detect_floors_and_heights(points, bin_size=bin_size)
    return _build_layers_from_floors(points, floors, story_heights)


# ==============================================================================
# 2. 单点 (x, y) 地面高程反算、离墙安全距离估计
# ==============================================================================
def _pick_floor_cluster_z(local_z, z_min, z_ref=None):
    """在宽楼层切片内剔除下层天花板探入残片，稳健提取当前楼层真实地面高程（普适平层与缓坡）。"""
    if local_z is None or len(local_z) == 0:
        return None
    zs = np.sort(np.asarray(local_z, dtype=np.float64))
    if len(zs) < 6 or (float(zs[-1]) - float(zs[0])) <= 1.1:
        return float(np.percentile(zs, 15))

    # 按 >0.65m 垂直空隙切分为独立结构簇（可清晰分离“下层天花板薄片”与“本层走廊地面+墙体”）
    gaps = np.where(np.diff(zs) > 0.65)[0]
    if len(gaps) == 0:
        return float(np.percentile(zs, 15))

    edges = [0] + [int(g) + 1 for g in gaps] + [len(zs)]
    clusters = [zs[edges[i] : edges[i + 1]] for i in range(len(edges) - 1)]
    min_pts = max(3, int(0.06 * len(zs)))
    major = [c for c in clusters if len(c) >= min_pts]
    if not major:
        major = clusters
    if len(major) == 1:
        return float(np.percentile(major[0], 15))

    # 若存在多个簇，剔除贴着 z_min 下界截断且高度跨度很小 (<0.85m) 的下层天花板残片
    non_sliver = []
    for c in major:
        is_bottom_sliver = (float(c[0]) - float(z_min)) < 0.35 and (float(c[-1]) - float(c[0])) < 0.85
        if not is_bottom_sliver:
            non_sliver.append(c)
    cands = non_sliver if non_sliver else major

    if z_ref is not None and math.isfinite(float(z_ref)):
        ref = float(z_ref)
        best = min(cands, key=lambda c: abs(float(np.percentile(c, 15)) - ref))
    else:
        best = max(cands, key=lambda c: len(c))
    return float(np.percentile(best, 15))


def estimate_ground_z_and_clearance(
    points,
    x,
    y,
    z_min,
    z_max,
    z_hint=None,
    search_radius=0.40,
    obs_radius=1.20,
    min_clearance=GUARD_HALF_WIDTH,
    flat_lock_z=None,
    cache=None,
):
    """根据 (x, y) 与当前楼层高程切片 [z_min, z_max] 自动估算地面/踏面 z 与离墙距离。"""
    x = float(x)
    y = float(y)
    z_min = float(z_min)
    z_max = float(z_max)
    warnings = []

    if points is None or len(points) == 0:
        gz = float(flat_lock_z if flat_lock_z is not None else (z_hint if z_hint is not None else z_min + 0.35))
        return {
            "x": x,
            "y": y,
            "z": round(gz, 4),
            "clearance_m": None,
            "point_count": 0,
            "warnings": ["当前未加载先验点云地图，使用默认高程"],
        }

    # 先按高度带过滤（扩大一点上方范围以便检查障碍物）
    if cache is not None:
        points = cache.nearby(x, y, max(obs_radius, 2 * search_radius))
    band_mask = (points[:, 2] >= z_min - 0.25) & (points[:, 2] <= z_max + 0.35)
    band_pts = points[band_mask]
    if len(band_pts) == 0:
        band_pts = points

    dx = band_pts[:, 0] - x
    dy = band_pts[:, 1] - y
    d2 = dx * dx + dy * dy

    # 1) 地面/踏面高程估算
    local_mask = (d2 <= search_radius * search_radius) & (band_pts[:, 2] >= z_min) & (band_pts[:, 2] <= z_max)
    local_z = band_pts[local_mask, 2]
    point_count = int(len(local_z))

    if point_count == 0:
        wider_r = search_radius * 2.0
        wider_mask = (d2 <= wider_r * wider_r) & (band_pts[:, 2] >= z_min) & (band_pts[:, 2] <= z_max)
        local_z = band_pts[wider_mask, 2]
        point_count = int(len(local_z))
        if point_count > 0:
            warnings.append(f"该坐标 {search_radius:.2f}m 内无点云，已放宽至 {wider_r:.2f}m 估算高程")
        else:
            warnings.append("该坐标附近在当前楼层切片内无点云支撑（可能超出地图范围）")

    if flat_lock_z is not None:
        if point_count > 0:
            local_p15 = _pick_floor_cluster_z(local_z, z_min=z_min, z_ref=flat_lock_z)
            # 普适缓坡/长走廊自适应：若局部真实地面高程偏离全层中位超过 0.25 m，采用真实局部地面，防止航点埋入楼板之下
            z_ground = local_p15 if abs(local_p15 - float(flat_lock_z)) > 0.25 else float(flat_lock_z)
        else:
            z_ground = float(flat_lock_z)
    elif point_count > 0:
        # 优先按当前楼层参考高度选主结构簇的 P15，彻底避免下层天花板探入把重定位 Z 拉低 2~3m
        z_ground = _pick_floor_cluster_z(local_z, z_min=z_min, z_ref=z_hint)
    elif z_hint is not None:
        z_ground = float(z_hint)
    else:
        z_ground = z_min + 0.35

    # Restrict horizontal clearance to the body. Headroom is checked separately.
    top = cache.envelope.minimum if cache is not None else PREFERRED_HEIGHT
    obs_mask = (
        (d2 <= obs_radius * obs_radius)
        & (band_pts[:, 2] >= z_ground + 0.25)
        & (band_pts[:, 2] <= z_ground + top)
    )
    if np.any(obs_mask):
        clearance = float(math.sqrt(float(d2[obs_mask].min())))
    else:
        clearance = float(obs_radius)

    if clearance < min_clearance:
        warnings.append(f"离墙/障碍物仅 {clearance:.2f}m < 安全阈值 {min_clearance:.2f}m")

    return {
        "x": round(x, 4),
        "y": round(y, 4),
        "z": round(z_ground, 4),
        "clearance_m": round(clearance, 3),
        "point_count": point_count,
        "warnings": warnings,
    }


def validate_waypoints_list(
    waypoints,
    frame_id="world",
    max_spacing_m=2.5,
    max_slope_deg=32.0,
    pcd_points=None,
    min_clearance=GUARD_HALF_WIDTH,
    cache=None,
):
    """对内存中的 3D 地面航点列表执行与 validate_route.py 一致的校验 + 离墙距离检测。"""
    errors = []
    warnings = []
    pts = []
    for idx, raw in enumerate(waypoints or [], 1):
        if len(raw) < 3:
            errors.append(f"点 #{idx} 缺少 x/y/z 分量")
            continue
        pt = (float(raw[0]), float(raw[1]), float(raw[2]))
        if not all(math.isfinite(v) for v in pt):
            errors.append(f"点 #{idx} 含 NaN/Inf")
            continue
        pts.append(pt)

    if len(pts) < 2:
        errors.append("Mode 3 路线至少需要 2 个有效航点")
        return {
            "passed": False,
            "errors": errors,
            "warnings": warnings,
            "stats": {"frame_id": frame_id, "num_points": len(pts)},
            "clearances": [],
        }

    total_len = 0.0
    zs = [p[2] for p in pts]
    overall_dz = pts[-1][2] - pts[0][2]
    max_slope = 0.0
    reversals = 0

    for i in range(1, len(pts)):
        p0, p1 = pts[i - 1], pts[i]
        d = math.dist(p0, p1)
        dxy = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        dz = p1[2] - p0[2]
        total_len += d
        if d < 1e-3:
            errors.append(f"相邻点 #{i} 与 #{i + 1} 坐标重复")
            continue
        if d < 0.05 and i < len(pts) - 1:
            warnings.append(f"段 {i}→{i + 1} 间距 {d:.2f}m < 0.05m（M20 会抽稀中间点）")
        if d > max_spacing_m:
            warnings.append(f"段 {i}→{i + 1} 间距 {d:.2f}m > {max_spacing_m:.2f}m（拐角有切角风险）")
        slope = math.degrees(math.atan2(abs(dz), max(1e-6, dxy)))
        max_slope = max(max_slope, slope)
        if abs(dz) > 0.05 and slope > max_slope_deg:
            warnings.append(f"段 {i}→{i + 1} 坡度 {slope:.1f}° 超过提示值 {max_slope_deg:.1f}°")
        if abs(overall_dz) > 0.5:
            if (overall_dz > 0.0 and dz < -0.08) or (overall_dz < 0.0 and dz > 0.08):
                reversals += 1
                warnings.append(f"段 {i}→{i + 1} 高程反转 Δz={dz:+.2f}m")

    clearances = []
    min_clr = None
    if pcd_points is not None and len(pcd_points) > 0:
        for idx, (px, py, pz) in enumerate(pts, 1):
            # A path already supplies the ground height. Re-estimating it
            # from a lower tread makes the current tread look like a wall.
            radius = 1.20
            local = cache.nearby(px,py,radius) if cache is not None else pcd_points
            dx,dy,h = (local - [px,py,pz]).T
            top = cache.envelope.minimum if cache is not None else PREFERRED_HEIGHT
            hits = (h >= .29) & (h <= top)
            clr = round(float(np.min(np.hypot(dx[hits],dy[hits]),initial=radius)),4)
            clearances.append(clr)
            if clr is not None:
                min_clr = clr if min_clr is None else min(min_clr, clr)
                if clr < min_clearance:
                    warnings.append(f"点 #{idx} 离障碍物仅 {clr:.2f}m < {min_clearance:.2f}m")

    return {
        "passed": len(errors) == 0,
        "errors": errors,
        "warnings": warnings,
        "clearances": clearances,
        "stats": {
            "frame_id": frame_id,
            "num_points": len(pts),
            "total_length_m": round(total_len, 2),
            "z_min_m": round(min(zs), 3),
            "z_max_m": round(max(zs), 3),
            "overall_dz_m": round(overall_dz, 3),
            "max_slope_deg": round(max_slope, 1),
            "z_reversals": reversals,
            "min_clearance_m": round(min_clr, 3) if min_clr is not None else None,
        },
    }


def check_pct_report(report, cache, waypoints, body_height):
    if not report["passed"]:
        return
    try:
        problem = execution_route_error(cache, waypoints, report["stats"]) or cache.pct().supported(waypoints)
        if not problem:
            zones = gait_zones(waypoints, body_height, cache.pct())
            report["stats"].update(gait_sections=len(zones), terrain=[
                {key: z[key] for key in ("kind", "name", "start_m", "end_m")} for z in zones])
            if report["stats"]["near_guard"]:
                hit = report["stats"]["closest_guard"]
                report["warnings"].insert(0, f"({hit['x']:.2f}, {hit['y']:.2f}) 附近回波距路线中心"
                                          f" {hit['distance_m']*100:.1f} cm，进入单侧"
                                          f" {GUARD_HALF_WIDTH*100:.0f} cm 实时保护范围，执行时可能停车")
            return
    except ValueError as exc:
        problem = str(exc)
    report["passed"] = False
    report["errors"].append(problem)


def reference_digest(cache, waypoints, frame_id, via=(), checkpoints=()):
    """Identity of an exact ground route. Compare on both machines and again before publishing."""
    if not cache.desktop or not cache.map_id or not 2 <= len(waypoints) <= 4096:
        raise ValueError("缺少已核对的地图或完整桌面路线")
    pts = np.asarray(waypoints, dtype="<f8")
    if pts.shape != (len(waypoints), 3) or not np.isfinite(pts).all():
        raise ValueError("桌面路线必须是有限的 XYZ 航点")
    # JSON.stringify normalizes -0 to 0. Do not round coordinates for transport.
    pts = pts.copy()
    pts[pts == 0] = 0.
    info = ["m20-reference-v1", cache.desktop.digest, cache.map_id, frame_id,
            cache.height, list(cache.envelope), RES, PLAN_HALF_WIDTH, GUARD_HALF_WIDTH]
    digest = hashlib.sha256(json.dumps(info, separators=(",", ":")).encode())
    digest.update(pts.tobytes())
    if via or checkpoints:
        digest.update(json.dumps([via, checkpoints]).encode())
    return digest.hexdigest()


def _repeat_flat_search(cache, points, path, report, body_height, frame_id):
    """Bounded search -> classify -> fit -> search. Keep the last verified pass."""
    pct = cache.pct()
    field = None
    accepted, passes = [], 1
    reason = "no_level"
    zones = gait_zones(path, body_height, pct)

    def same_terrain(route):
        other = gait_zones(route, body_height, pct)
        return len(zones)==len(other) and all(
            a["kind"]==b["kind"] and all(
                math.dist(a["centerline"][i],b["centerline"][i]) <= .50 for i in (0,-1))
            for a,b in zip(zones,other))

    for _ in range(2):
        try:
            graph, planes = pct.route_planes(path,body_height)
            # Reclassification is allowed to refine a level. Do not
            # alternate between incompatible plateau decompositions.
            if graph is None or (accepted and len(planes)!=len(accepted)):
                break
            reason = "recheck"
            raw, trial = pct.replan(points,graph)
            if (execution_route_error(cache,raw) or pct.supported(raw) or
                    not same_terrain(raw) or not same_terrain(trial)):
                break
            revised = validate_waypoints_list(trial,frame_id=frame_id,pcd_points=cache.points,cache=cache)
            check_pct_report(revised,cache,trial,body_height)
            if (not revised["passed"] or
                    (revised["stats"]["near_guard"] and not report["stats"]["near_guard"]) or
                    revised["stats"]["total_length_m"] > report["stats"]["total_length_m"]+RES):
                break
            settled = trial==path or (len(accepted)==len(planes) and
                all(abs(a["ground_z"]-b["ground_z"])<.005 for a,b in zip(accepted,planes)))
            revised["stats"]["z_correction_m"] = round(max(abs(a[2]-b[2]) for a,b in zip(raw,trial)),4)
            path,report,field,accepted = trial,revised,graph,planes
            passes += 1
            if settled:
                break
        except ValueError as exc:
            logging.info("Retaining previous verified PCT pass: %s",exc)
            break
    return path, report, field, dict(passes=passes, planes=accepted,
                                     status="accepted" if accepted else reason)


@contextmanager
def planning_cpu(app, cache):
    """On GOS only, move this idle HTTP worker to the planner CPU until dispatch."""
    cpu = os.getenv("M20_IDLE_PLAN_CPU", "")
    if not (cache.onboard and cpu.isdecimal() and app.ros_bridge is not None
            and hasattr(os, "sched_setaffinity")):
        yield
        return
    if not app.dispatch_lock.acquire(blocking=False):
        raise ValueError("正在规划或下发巡检，请稍后重试")
    original = None
    try:
        live = app.ros_bridge.get_live_state()
        b = live.get("bridge_status") or {}
        phase = (live.get("patrol") or {}).get("phase")
        idle = (live.get("bridge_alive") and b.get("cmd_out") == [0., 0., 0.]
                and (b.get("chassis_claimed") is False or b.get("waiting_for_route") is True)
                and phase in (None, "REACHED", "CONTROL_LOST", "START_MISMATCH",
                              "GOAL_MISSED", "BLOCKED", "STALLED", "ODOM_LOST"))
        if idle:
            try:
                original = os.sched_getaffinity(0)
                os.sched_setaffinity(0, {int(cpu)})
            except (OSError, ValueError, OverflowError):
                original = None  # Restricted container. Keep the auxiliary CPUs.
        yield
    finally:
        try:
            if original is not None:
                os.sched_setaffinity(0, original)
        finally:
            app.dispatch_lock.release()


def plan_pct(cache, points, body_height=.50, frame_id="world", *, baseline=False,
             preference="wide", stop_targets=None):
    start = time.monotonic()
    pct = cache.pct()
    # Offline comparison: one M20 search in both cases. Do not infer
    # planes from the route or feed a smoothed path back into its costs.
    desktop = cache.desktop is not None
    if cache.onboard and (not desktop or baseline or preference != "wide"):
        raise ValueError("机载规划只使用净距优先和轨迹平滑。对照策略仅限离线。")
    field = None
    if desktop:
        if not baseline:
            field = pct.single_field(balance=True, preference=preference)
        fit = dict(passes=1,planes=[],status="baseline" if baseline else "static",
                   preference="baseline" if baseline else preference,
                   grid_turns=0,grid_xy_m=0.,bump_cells=0,relieved_cells=0)
        measured,path = pct.profiles(points,field=field,diagnostics=fit)
        fit["grid_xy_m"] = round(fit["grid_xy_m"],3)
    else:
        measured, path = pct.profiles(points)
    # Lowering a noisy sample must never turn a rejected raw route into a pass.
    reference_ok = True
    if measured != path:
        issue = execution_route_error(cache, measured) or pct.supported(measured)
        if issue:
            raise ValueError(issue)
        old_zones = gait_zones(measured, body_height, pct)
        try:
            if ([z["kind"] for z in gait_zones(path, body_height, pct)] != [z["kind"] for z in old_zones]
                    or execution_route_error(cache, path) or pct.supported(path)):
                reference_ok = False
        except ValueError:
            reference_ok = False
        if not reference_ok:
            path = measured
    report = validate_waypoints_list(path, frame_id=frame_id, pcd_points=cache.points, cache=cache)
    check_pct_report(report, cache, path, body_height)
    if not report["passed"]:
        raise ValueError(" / ".join(report["errors"]))
    report["stats"]["z_correction_m"] = round(max(abs(a[2]-b[2]) for a,b in zip(path,measured)),4)
    if not reference_ok:
        # The fitted baseline was vetoed. Do not retry at a different Z.
        field,fit = None,dict(passes=1,planes=[],status="raw_only")
    elif not desktop:
        path, report, field, fit = _repeat_flat_search(cache, points, path, report, body_height, frame_id)
    if cache.desktop is not None and reference_ok:
        info = {"fitted":0, "upstream_legs":0, "unavailable":True}
        try:
            candidate, info = cache.desktop.optimize(path, points, execution_route_error, field=field,
                                                      wide=field is not None and preference=="wide")
            if candidate != path:
                improved = validate_waypoints_list(candidate, frame_id=frame_id,
                                                   pcd_points=cache.points, cache=cache)
                check_pct_report(improved, cache, candidate, body_height)
                same_gaits = ([s["kind"] for s in improved["stats"].get("terrain", [])] ==
                              [s["kind"] for s in report["stats"]["terrain"]])
                if (improved["passed"] and same_gaits and
                        (report["stats"]["near_guard"] or not improved["stats"]["near_guard"])):
                    path, report = candidate, improved
                else:
                    info.update(fitted=0,straightened=0,level_curves=0,corridor_spans=0,
                                upstream_legs=0,rejected=True)
        except (ValueError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
            if cache.onboard:
                raise ValueError("机载 PCT 优化器异常，未生成可执行路线。请检查机载构建和日志。") from exc
            logging.warning("Offline PCT candidate skipped: %s", exc)
        report["stats"]["optimizer"] = info
    if field is not None:
        # OSQP and waypoint downsampling can reintroduce small Z excursions.
        # Reproject only on verified flat runs, and veto new guard hits.
        projected = pct.project_planes(path,field)
        before,after = [],[]
        execution_route_error(cache,path,guard_segments=before)
        if (not execution_route_error(cache,projected,guard_segments=after)
                and set(after).issubset(before)):
            final = validate_waypoints_list(projected,frame_id=frame_id,pcd_points=cache.points,cache=cache)
            check_pct_report(final,cache,projected,body_height)
            if final["passed"] and ([z["kind"] for z in final["stats"]["terrain"]] ==
                                    [z["kind"] for z in report["stats"]["terrain"]]):
                if "optimizer" in report["stats"]:
                    final["stats"]["optimizer"] = report["stats"]["optimizer"]
                path,report = projected,final
                fit["projected"] = True
                # Only a validated, unguarded flat leg is eligible. Preserve
                # the earlier checks at the original elevations and repeat
                # them at the proposed reference, including measured terrain.
                if desktop and not final["stats"]["terrain"] and not before and not after:
                    level = pct.level_reference(projected, cache.nearby)
                    if level is not None:
                        checked = validate_waypoints_list(level, frame_id=frame_id,
                                                          pcd_points=cache.points, cache=cache)
                        check_pct_report(checked, cache, level, body_height)
                        if (checked["passed"] and not checked["stats"]["terrain"]
                                and not checked["stats"]["near_guard"]):
                            checked["stats"]["optimizer"] = final["stats"]["optimizer"]
                            fit["level_reference_m"] = level[0][2]
                            path, report = level, checked
    # Resolve ordered visits before moving ordinary taps. The final pass
    # preserves indices and Z, including repeated visits to the same XY.
    via, stops = route_marks(path, points, [] if stop_targets is None else stop_targets)
    stats = report["stats"]
    optimizer = stats.get("optimizer", {})
    if (desktop and field is not None and preference == "wide"
            and not optimizer.get("unavailable") and not optimizer.get("rejected")):
        centered = cache.desktop.center(path, via, stops, execution_route_error)
        optimizer["centered"] = False
        if centered != path:
            updated = validate_waypoints_list(centered, frame_id=frame_id,
                                              pcd_points=cache.points, cache=cache)
            check_pct_report(updated, cache, centered, body_height)
            after = updated["stats"]
            if (updated["passed"] and (not after["near_guard"] or stats["near_guard"])
                    and [z["kind"] for z in after["terrain"]] == [z["kind"] for z in stats["terrain"]]):
                optimizer["centered"] = True
                after["optimizer"] = optimizer
                path, report = centered, updated
    report["stats"]["flat_search"] = fit
    return dict(ok=True, planner="pct", map_id=cache.map_id, waypoints=path,
                via=via, checkpoints=stops,
                com_waypoints=[[x, y, round(z+body_height, 5)] for x, y, z in path],
                validation=report, planning_ms=round((time.monotonic()-start)*1000))


def execution_route_error(cache, waypoints, stats=None, guard_segments=None):
    """Check the whole polyline, including imported YAML and cached stair paths.

    The body-center band excludes the tread, not the vertical wall. This is a
    prior-map veto; the live swept-footprint guard still applies to every twist.
    """
    if not len(cache.points):
        return "没有先验点云，无法核对路线"
    roof = math.inf
    near_guard = False
    # Report the swept centre-line clearance, capped at one cell outside
    # the guard. This supplies a smoothing objective, never a safety waiver.
    corridor = GUARD_HALF_WIDTH+RES
    closest = None
    required = cache.envelope.minimum
    guarded = None
    for idx, (a, b) in enumerate(zip(waypoints, waypoints[1:]), 1):
        length = math.dist(a, b)
        if length > 2.5:
            return f"段 {idx} 过长，请添加中间点后重新规划"
        dx, dy, dz = (b[k] - a[k] for k in range(3))
        d2 = dx*dx + dy*dy
        if abs(dz) > 0.12 and abs(dz) > 0.85 * math.sqrt(d2):
            return f"段 {idx} 存在陡升降，请检查踏面与点云高程"
        radius = max(.35, GUARD_HALF_WIDTH+RES) if stats is not None else .35
        local = cache.nearby(a[0] + dx/2, a[1] + dy/2, length/2 + radius)
        x, y, z = (local - np.asarray(a)).T
        t = np.clip((x*dx + y*dy) / max(1e-9, d2), 0, 1)
        height = z - t*dz
        dist2 = (x - dx*t)**2 + (y - dy*t)**2
        bottom, top = height >= .29, height
        candidates = (dist2<=GUARD_HALF_WIDTH**2) & (height>=.29-.16) & (height<=PREFERRED_HEIGHT+.16)
        if candidates.any():
            s = t[candidates]
            low, high = cache.pct().support_offsets(a[0]+dx*s,a[1]+dy*s,a[2]+dz*s)
            bottom[candidates] |= height[candidates]>=.29+low
            top = height.copy()
            top[candidates] -= high
        body = (dist2 < PLAN_HALF_WIDTH**2) & bottom
        if np.any(body):
            roof = min(roof, float(np.min(top[body])))
        # Keep the original vertical protection on grades. Reject close
        # overhead hits even when between two successive path vertices.
        limit = PREFERRED_HEIGHT if abs(dz) > .10*math.sqrt(d2) else required
        if stats is not None:
            corridor = min(corridor, math.sqrt(float(np.min(
                dist2[bottom & (top <= limit+1e-6)], initial=corridor**2))))
        in_guard = (dist2 <= GUARD_HALF_WIDTH**2) & bottom & (top <= limit+1e-6)
        if in_guard.any():
            near_guard = True
            if stats is not None:
                k = np.argmin(np.where(in_guard,dist2,np.inf))
                distance = math.sqrt(dist2[k])
                if closest is None or distance<closest["distance_m"]:
                    closest = dict(distance_m=distance, x=round(float(a[0]+t[k]*dx),3),
                                   y=round(float(a[1]+t[k]*dy),3),segment=idx)
            if guard_segments is not None:
                guard_segments.append(idx-1)
        if np.any(body & (top <= limit+1e-6)):
            return f"段 {idx} 机身通道内有点云障碍，请复核原图、重新选点或重录地图"
        low = body & (top <= PREFERRED_HEIGHT+1e-6)
        if low.any():
            # Keep full protection throughout the stair gait, including the
            # flat run-in and run-out where the local slope alone is zero.
            if guarded is None:
                guarded = gait_zones(waypoints, cache.height, cache.pct())
            if guarded:
                for fraction in t[low]:
                    if find_active_stairwell_zone(a[0]+fraction*dx, a[1]+fraction*dy,
                                                  a[2]+fraction*dz+cache.height, guarded,
                                                  margin_xy=.25+.12, margin_z=.35):
                        return f"段 {idx} 位于楼梯步态区，净空不足"
        support = t[(dist2 <= 0.35**2) & (np.abs(height) <= 0.22)]
        if not len(support) or (length > .60 and np.max(np.diff(np.r_[0., np.sort(support), 1.])) * length > .60):
            return f"段 {idx} 地面或踏面支撑不足，请核对地图"
    if stats is not None:
        if closest is not None:
            closest["distance_m"] = round(closest["distance_m"],4)
            stats["min_clearance_m"] = min(stats.get("min_clearance_m") or math.inf,
                                           closest["distance_m"])
        stats.update(roof_min_m=round(roof,3) if math.isfinite(roof) else None,
                     near_guard=near_guard,closest_guard=closest,corridor_m=round(corridor,4),
                     plan_half_width_m=PLAN_HALF_WIDTH, guard_half_width_m=GUARD_HALF_WIDTH,
                     required_height_m=required, envelope_source=cache.envelope.source)
    return ""


def extract_slice_payload(points, z_min, z_max, z_floor=None, max_points=35000):
    """提取指定 Z 切片的俯视点云，区分地面点与墙体障碍点供浏览器高速 Canvas 渲染。"""
    if points is None or len(points) == 0:
        return {
            "ground_xy": [],
            "obs_xy": [],
            "bounds": {"x_min": -5.0, "x_max": 5.0, "y_min": -5.0, "y_max": 5.0, "z_min": z_min, "z_max": z_max},
            "total_in_slice": 0,
            "rendered_points": 0,
        }

    mask = (points[:, 2] >= z_min) & (points[:, 2] <= z_max)
    sub = points[mask]
    total = int(len(sub))
    if total == 0:
        return {
            "ground_xy": [],
            "obs_xy": [],
            "bounds": {
                "x_min": round(float(points[:, 0].min()), 3),
                "x_max": round(float(points[:, 0].max()), 3),
                "y_min": round(float(points[:, 1].min()), 3),
                "y_max": round(float(points[:, 1].max()), 3),
                "z_min": z_min,
                "z_max": z_max,
            },
            "total_in_slice": 0,
            "rendered_points": 0,
        }

    if total > max_points:
        stride = max(1, total // max_points)
        sub = sub[::stride]

    if z_floor is None:
        z_floor = float(np.percentile(sub[:, 2], 12))

    # 在当前切片高度内，距地 [0.25, 1.35] m 标为清晰墙体/栏杆障碍，其余标为地面/结构参考
    is_obs = (sub[:, 2] >= z_floor + 0.25) & (sub[:, 2] <= z_floor + 1.35)
    obs_pts = sub[is_obs]
    gnd_pts = sub[~is_obs]

    return {
        "ground_xy": np.round(gnd_pts[:, :2], 3).ravel().tolist(),
        "obs_xy": np.round(obs_pts[:, :2], 3).ravel().tolist(),
        "bounds": {
            "x_min": round(float(points[:, 0].min()), 3),
            "x_max": round(float(points[:, 0].max()), 3),
            "y_min": round(float(points[:, 1].min()), 3),
            "y_max": round(float(points[:, 1].max()), 3),
            "z_min": round(float(z_min), 3),
            "z_max": round(float(z_max), 3),
            "z_floor": round(float(z_floor), 3),
        },
        "total_in_slice": total,
        "rendered_points": int(len(sub)),
    }


def preview_voxels(points, limit=60000, size=.14):
    """Occupancy for display only. Preserve complete surfaces by enlarging
    cells instead of dropping arbitrary hits when the payload gets too large.
    """
    pts = np.asarray(points)
    pts = pts[np.isfinite(pts).all(axis=1)] if pts.size else np.empty((0, 3))
    if not len(pts):
        return dict(ok=True, cells=[], size=size, origin=[0., 0., 0.])
    origin = pts.min(axis=0).astype(float)
    while True:
        ijk = np.floor((pts-origin)/size).astype(np.int64)
        dims = ijk.max(axis=0) + 1
        if dims.max() > 100000:
            size *= 2
            continue
        keys = (ijk[:, 0]*dims[1]+ijk[:, 1])*dims[2]+ijk[:, 2]
        ids = np.unique(keys)
        if len(ids) <= limit:
            break
        size = round(size*max(1.15, min(2., (len(ids)/limit)**.4)), 3)
    cells = np.column_stack(np.unravel_index(ids, dims))
    return dict(ok=True, cells=cells.ravel().tolist(), size=size,
                origin=(origin+size*.5).tolist(), total_points=len(pts))


def extract_pointcloud_3d_payload(points, voxel_size=0.15, max_points=55000):
    """提取全建筑 3D 体素抽稀点云，供 v2 「3D 全图 (RViz View)」WebGL 视口流畅渲染。"""
    if points is None or len(points) == 0:
        return {
            "ok": True,
            "xyz": [],
            "count": 0,
            "total_points": 0,
            "voxel_size": float(voxel_size),
            "bounds": {
                "x_min": -5.0,
                "x_max": 5.0,
                "y_min": -5.0,
                "y_max": 5.0,
                "z_min": -0.5,
                "z_max": 5.0,
            },
        }

    vs = max(0.05, min(1.0, float(voxel_size)))
    max_pts = max(2000, min(120000, int(max_points)))
    total = int(len(points))

    # 纯 NumPy 3D 空间哈希体素去重（10~20 ms 处理 60 万点，零外部库依赖）
    mins = points.min(axis=0)
    coords = np.floor((points - mins) / vs).astype(np.int64)
    # 打包 3D 整型体素键 (支持单轴跨度高达 2^20 * vs > 100 km)
    keys = (coords[:, 0] << 40) | ((coords[:, 1] & 0xFFFFF) << 20) | (coords[:, 2] & 0xFFFFF)
    _, uniq_idx = np.unique(keys, return_index=True)
    sub = points[uniq_idx]

    if len(sub) > max_pts:
        sel = np.linspace(0, len(sub) - 1, max_pts, dtype=np.int64)
        sub = sub[sel]

    # 使用 1%~99% 分位估算核心建筑包围盒以防极远飞点拉歪 3D 相机，同时保留全图 Z 范围
    if len(sub) >= 40:
        qx_lo, qx_hi = np.percentile(sub[:, 0], [1, 99])
        qy_lo, qy_hi = np.percentile(sub[:, 1], [1, 99])
    else:
        qx_lo, qx_hi = float(sub[:, 0].min()), float(sub[:, 0].max())
        qy_lo, qy_hi = float(sub[:, 1].min()), float(sub[:, 1].max())

    return {
        "ok": True,
        "xyz": np.round(sub, 3).ravel().tolist(),
        "count": int(len(sub)),
        "total_points": total,
        "voxel_size": vs,
        "bounds": {
            "x_min": round(float(qx_lo), 3),
            "x_max": round(float(qx_hi), 3),
            "y_min": round(float(qy_lo), 3),
            "y_max": round(float(qy_hi), 3),
            "z_min": round(float(sub[:, 2].min()), 3),
            "z_max": round(float(sub[:, 2].max()), 3),
        },
    }


def extract_local_ego_points(points, x, y, ground_z, radius=4.5, max_points=1200, cache=None):
    """提取以机器狗为中心的局部点云切片，供右下角「实时机载监控 (LOCAL EGO-MONITOR)」渲染。"""
    if points is None or len(points) == 0:
        return {"obs_xy": [], "ground_xy": []}
    rx = float(x)
    ry = float(y)
    gz = float(ground_z)
    r = float(radius)
    if cache is not None:
        points = cache.nearby(rx, ry, r)

    mask = (
        (points[:, 0] >= rx - r)
        & (points[:, 0] <= rx + r)
        & (points[:, 1] >= ry - r)
        & (points[:, 1] <= ry + r)
        & (points[:, 2] >= gz - 0.40)
        & (points[:, 2] <= gz + 1.35)
    )
    sub = points[mask]
    if len(sub) == 0:
        return {"obs_xy": [], "ground_xy": []}
    dx = sub[:, 0] - rx
    dy = sub[:, 1] - ry
    sub = sub[(dx * dx + dy * dy) <= r * r]
    if len(sub) == 0:
        return {"obs_xy": [], "ground_xy": []}
    if len(sub) > max_points:
        sub = sub[:: max(1, len(sub) // max_points)]

    is_obs = (sub[:, 2] >= gz + 0.25) & (sub[:, 2] <= gz + 1.35)
    obs = sub[is_obs]
    gnd = sub[~is_obs]
    return {
        "obs_xy": np.round(obs[:, :2], 3).ravel().tolist(),
        "ground_xy": np.round(gnd[:, :2], 3).ravel().tolist(),
    }


class ClosedLoopRouteSimulator:
    """20 Hz 闭环 Mode 3 循迹仿真器（离线/在线均可使用，实时输出位姿/速度/步态/局部轨迹）。"""

    def __init__(self):
        self._lock = threading.Lock()
        self._thread = None
        self._stop_evt = threading.Event()
        self._running = False
        self._finished = False
        self._estop = False
        self._waypoints = []
        self._cum_s = []
        self._zones = []
        self._body_height = 0.50
        self._speed_flat = 0.55
        self._speed_stair = 0.40
        self._hz = 20.0
        self._s = 0.0
        self._total_len = 0.0
        self._pose = None
        self._yaw = 0.0
        self._pitch = 0.0
        self._vx = 0.0
        self._vy = 0.0
        self._vyaw = 0.0
        self._motion_state = "IDLE"
        self._in_stairwell = False
        self._active_zone = None
        self._replan_count = 0
        self._tracking_err = 0.0
        self._cur_wp_idx = 0
        self._trail = []
        self._local_bspline = []
        self._last_zone_id = None

    @staticmethod
    def _wrap_angle(a):
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def _sample_at_s(self, s_val):
        pts = self._waypoints
        cs = self._cum_s
        if not pts:
            return (0.0, 0.0, 0.0, 0.0, 0.0, 0)
        if s_val <= 0.0 or len(pts) == 1:
            p0 = pts[0]
            p1 = pts[min(1, len(pts) - 1)]
            yaw = math.atan2(p1[1] - p0[1], p1[0] - p0[0]) if len(pts) > 1 else 0.0
            dxy = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            pitch = math.atan2(p1[2] - p0[2], max(1e-4, dxy)) if len(pts) > 1 else 0.0
            return (p0[0], p0[1], p0[2], yaw, pitch, 0)
        if s_val >= cs[-1]:
            p_prev = pts[-2]
            p_end = pts[-1]
            yaw = math.atan2(p_end[1] - p_prev[1], p_end[0] - p_prev[0])
            dxy = math.hypot(p_end[0] - p_prev[0], p_end[1] - p_prev[1])
            pitch = math.atan2(p_end[2] - p_prev[2], max(1e-4, dxy))
            return (p_end[0], p_end[1], p_end[2], yaw, pitch, len(pts) - 1)
        lo, hi = 0, len(cs) - 1
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if cs[mid] <= s_val:
                lo = mid
            else:
                hi = mid
        seg = max(1e-6, cs[hi] - cs[lo])
        t = (s_val - cs[lo]) / seg
        p0, p1 = pts[lo], pts[hi]
        x = p0[0] + (p1[0] - p0[0]) * t
        y = p0[1] + (p1[1] - p0[1]) * t
        z = p0[2] + (p1[2] - p0[2]) * t
        dx, dy, dz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
        yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-4 else self._yaw
        pitch = math.atan2(dz, max(1e-4, math.hypot(dx, dy)))
        return (x, y, z, yaw, pitch, lo)

    def _preview_limit(self):
        """Visual pacing only. Real acceleration needs live terrain and posture checks."""
        if not self._in_stairwell:
            return self._speed_flat
        slow = min(.15, self._speed_stair)
        if self._active_zone and self._active_zone.get("kind") == "rough":
            return slow
        if self._s < .25 or self._total_len - self._s < .85:
            return slow
        for delta in (-.25, 0., .35, .8):
            _, _, _, yaw, pitch, _ = self._sample_at_s(self._s + delta)
            if pitch < .12 or abs(self._wrap_angle(yaw - self._yaw)) > .15:
                return slow
        return self._speed_stair

    def start(self, waypoints, stairwell_zones=None, body_height=0.50, speed_flat=0.55, speed_stair=0.40, hz=20.0,
              checkpoints=None):
        pts = [(float(p[0]), float(p[1]), float(p[2])) for p in (waypoints or []) if len(p) >= 3]
        if len(pts) < 2:
            raise ValueError("仿真至少需要 2 个有效航点")

        stops = indices(checkpoints or [],len(pts))
        self.stop(reset=False)

        cum = [0.0]
        for i in range(1, len(pts)):
            cum.append(cum[-1] + math.dist(pts[i - 1], pts[i]))

        with self._lock:
            self._waypoints = pts
            self._cum_s = cum
            self._total_len = cum[-1]
            self._stops = deque(cum[i] for i in stops)
            self._zones = list(stairwell_zones or [])
            self._body_height = float(body_height)
            self._speed_flat = max(0.15, min(1.5, float(speed_flat)))
            self._speed_stair = max(0.12, min(0.40, float(speed_stair)))
            self._hz = max(5.0, min(50.0, float(hz)))
            self._s = 0.0
            self._finished = False
            self._estop = False
            self._replan_count = 0
            self._tracking_err = 0.014
            self._last_zone_id = None
            x0, y0, z0, yaw0, pitch0, _ = self._sample_at_s(0.0)
            self._yaw = yaw0
            self._pitch = pitch0
            self._pose = {
                "x": round(x0, 4),
                "y": round(y0, 4),
                "z": round(z0 + self._body_height, 4),
                "ground_z": round(z0, 4),
                "yaw": round(yaw0, 4),
                "pitch": round(pitch0, 4),
                "frame_id": "world",
            }
            self._trail = [[round(x0, 3), round(y0, 3), round(z0, 3)]]
            self._local_bspline = self._build_lookahead_locked(0.0)
            self._motion_state = "FLAT CRUISE"
            self._vx = self._speed_flat
            self._vy = 0.0
            self._vyaw = 0.0
            self._running = True
            self._stop_evt.clear()

        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

    def resume(self):
        with self._lock:
            if self._running or self._finished or not self._pose or self._estop or self._motion_state not in ("CHECKPOINT","PAUSED"):
                raise ValueError("当前没有可继续的仿真")
            self._motion_state = "RESUMING"
            self._running = True
            self._stop_evt.clear()
            self._thread = threading.Thread(target=self._run_loop, daemon=True)
            self._thread.start()

    def _build_lookahead_locked(self, s_cur, lookahead_m=2.6, samples=10):
        out = []
        s_end = min(self._stops[0] if self._stops else self._total_len, s_cur + lookahead_m)
        if s_end <= s_cur + 1e-3:
            return out
        for k in range(samples + 1):
            sv = s_cur + (s_end - s_cur) * (k / float(samples))
            x, y, gz, _, _, _ = self._sample_at_s(sv)
            out.append([round(x, 3), round(y, 3), round(gz + self._body_height, 3)])
        return out

    def _run_loop(self):
        t_step = 0
        while not self._stop_evt.is_set():
            dt = 1.0 / self._hz
            time.sleep(dt)
            with self._lock:
                if not self._running:
                    break
                if self._estop:
                    self._vx = 0.0
                    self._vy = 0.0
                    self._vyaw = 0.0
                    self._motion_state = "E-STOP"
                    continue
                if self._finished or self._total_len <= 1e-4:
                    self._running = False
                    self._vx = 0.0
                    self._vy = 0.0
                    self._vyaw = 0.0
                    self._motion_state = "GOAL REACHED"
                    break

                # 当前点所处楼层/楼梯间判定
                cx, cy, cgz, _, _, _ = self._sample_at_s(self._s)
                az = find_active_stairwell_zone(cx, cy, cgz + self._body_height, self._zones,
                                                previous_id=self._last_zone_id)
                self._in_stairwell = az is not None
                self._active_zone = {key: az.get(key, "") for key in ("id", "name", "kind")} if az else None
                cur_zid = az["id"] if az is not None else None
                if cur_zid != self._last_zone_id and cur_zid is not None:
                    self._replan_count += 1
                self._last_zone_id = cur_zid

                # 依据目标朝向角差平滑转弯并减速（模拟闭环控制器原地/小半径转弯特性）
                _, _, _, tgt_yaw, tgt_pitch, wp_idx = self._sample_at_s(min(self._total_len, self._s + 0.35))
                yaw_err = self._wrap_angle(tgt_yaw - self._yaw)
                max_vyaw = 0.55
                vyaw = max(-max_vyaw, min(max_vyaw, yaw_err * 2.4))
                self._yaw = self._wrap_angle(self._yaw + vyaw * dt)

                base_spd = self._preview_limit()
                turn_scale = max(0.30, math.cos(min(math.pi * 0.48, abs(yaw_err))))
                vx = base_spd * turn_scale
                self._s = min(self._stops[0] if self._stops else self._total_len, self._s + vx * dt)

                nx, ny, ngz, _, npitch, wp_idx = self._sample_at_s(self._s)
                t_step += 1
                # 微幅闭环跟踪抖动 (1.2~2.6 cm)
                self._tracking_err = round(0.018 + 0.006 * abs(math.sin(t_step * 0.17)) + (0.005 if self._in_stairwell else 0.0), 3)
                self._pitch = npitch
                self._vx = round(vx, 3)
                self._vy = round(0.02 * math.sin(t_step * 0.21) if self._in_stairwell else 0.0, 3)
                self._vyaw = round(vyaw, 3)
                self._cur_wp_idx = int(wp_idx)
                self._pose = {
                    "x": round(nx, 4),
                    "y": round(ny, 4),
                    "z": round(ngz + self._body_height, 4),
                    "ground_z": round(ngz, 4),
                    "yaw": round(self._yaw, 4),
                    "pitch": round(npitch, 4),
                    "frame_id": "world",
                }
                if not self._trail or math.dist(self._trail[-1], (nx, ny, ngz)) >= 0.12:
                    self._trail.append([round(nx, 3), round(ny, 3), round(ngz, 3)])
                    if len(self._trail) > 260:
                        self._trail = self._trail[-260:]
                self._local_bspline = self._build_lookahead_locked(self._s)

                if self._in_stairwell:
                    self._motion_state = ("ROUGH" if az.get("kind") == "rough" else
                                          "STAIR CLIMB" if npitch >= -0.02 else "STAIR DESCEND")
                else:
                    self._motion_state = "FLAT CRUISE"

                if self._stops and self._s >= self._stops[0]:
                    self._stops.popleft()
                    self._running = False
                    self._vx = self._vy = self._vyaw = 0.0
                    self._motion_state = "CHECKPOINT"
                    break

                if self._s >= self._total_len - 1e-3:
                    self._finished = True
                    self._running = False
                    self._vx = 0.0
                    self._vy = 0.0
                    self._vyaw = 0.0
                    self._motion_state = "GOAL REACHED"
                    break

    def stop(self, reset=False):
        self._stop_evt.set()
        th = self._thread
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=0.6)
        with self._lock:
            self._running = False
            self._vx = 0.0
            self._vy = 0.0
            self._vyaw = 0.0
            if reset:
                self._s = 0.0
                self._finished = False
                self._estop = False
                self._trail = []
                self._local_bspline = []
                self._pose = None
                self._motion_state = "IDLE"
                self._replan_count = 0
                self._tracking_err = 0.0
            elif not self._finished and not self._estop:
                self._motion_state = "PAUSED"

    def set_estop(self, active):
        with self._lock:
            self._estop = bool(active)
            if self._estop:
                self._vx = 0.0
                self._vy = 0.0
                self._vyaw = 0.0
                self._motion_state = "E-STOP"
            elif self._running:
                self._motion_state = "STAIR CLIMB" if self._in_stairwell else "FLAT CRUISE"
            else:
                self._motion_state = "IDLE"

    def get_status(self, points=None, cache=None):
        with self._lock:
            pose_copy = dict(self._pose) if self._pose else None
            limits = [self._preview_limit(), 0.35, 0.55]
            st = {
                "running": self._running,
                "finished": self._finished,
                "estop": self._estop,
                "robot_pose": pose_copy,
                "motion_state": self._motion_state,
                "in_stairwell": self._in_stairwell,
                "active_stairwell_zone": dict(self._active_zone) if self._active_zone else None,
                "gait_code": "0x3003" if self._in_stairwell else "0x1001",
                "gait_name": "0x3003 (楼梯敏捷)" if self._in_stairwell else "0x1001 (基础平地)",
                "vx": self._vx,
                "vy": self._vy,
                "vyaw": self._vyaw,
                "limits": [round(v, 2) for v in limits],
                "replan_count": self._replan_count,
                "tracking_error_3d": self._tracking_err,
                "progress_s": round(self._s, 2),
                "total_length": round(self._total_len, 2),
                "dist_to_goal": round(max(0.0, self._total_len - self._s), 2),
                "current_wp_idx": self._cur_wp_idx,
                "trail": list(self._trail),
                "local_bspline": list(self._local_bspline),
            }
        if points is not None and pose_copy is not None:
            ego = extract_local_ego_points(points, pose_copy["x"], pose_copy["y"], pose_copy["ground_z"], cache=cache)
            st["local_obs_xy"] = ego["obs_xy"]
            st["local_ground_xy"] = ego["ground_xy"]
        else:
            st["local_obs_xy"] = []
            st["local_ground_xy"] = []
        return st

    def shutdown(self):
        self.stop(reset=False)


def parse_route_yaml_text(yaml_text):
    """从 Mode 3 路线 YAML 文本解析航点列表与元数据。"""
    data = yaml.safe_load(yaml_text) or {}
    params = data.get("reference_path_publisher", {}).get("ros__parameters", {})
    raw = params.get("waypoints", [])
    if not isinstance(raw, list) or len(raw) % 3 != 0:
        raise ValueError("Invalid Mode 3 YAML: waypoints must be a flat list of (x, y, z) triples")
    pts = [
        (float(raw[i]), float(raw[i + 1]), float(raw[i + 2]))
        for i in range(0, len(raw), 3)
    ]
    return {
        "frame_id": str(params.get("frame_id", "world")),
        "publish_delay_sec": float(params.get("publish_delay_sec", 0.5)),
        "waypoints": pts,
        "via": indices(params.get("m20_via", []), len(pts)),
        "checkpoints": indices(params.get("m20_checkpoints", []), len(pts)),
    }


# ==============================================================================
# 3. 可选 ROS 2 在线桥接（离线模式完全不依赖 rclpy）
# ==============================================================================
def _extract_occ_xy_slice(xs, ys, zs, rx, ry, rz, z_half=0.28, xy_half=3.6, cell_m=0.10, max_pts=1200):
    """提取机身同高切片内的 GridMap 占据体素 2D 坐标，均匀覆盖前后左右，避免按 X 截断单侧。"""
    mask = (
        np.isfinite(xs)
        & np.isfinite(ys)
        & np.isfinite(zs)
        & (np.abs(zs - rz) <= z_half)
        & (np.abs(xs - rx) <= xy_half)
        & (np.abs(ys - ry) <= xy_half)
    )
    if not np.any(mask):
        return []
    fx = xs[mask]
    fy = ys[mask]
    qx = np.round(fx / cell_m).astype(np.int32)
    qy = np.round(fy / cell_m).astype(np.int32)
    keys = (qx.astype(np.int64) << 32) ^ (qy.astype(np.int64) & 0xFFFFFFFF)
    _, uidx = np.unique(keys, return_index=True)
    if len(uidx) > max_pts:
        sel = np.linspace(0, len(uidx) - 1, max_pts, dtype=np.int64)
        uidx = uidx[sel]
    xy = np.column_stack([np.round(fx[uidx], 2), np.round(fy[uidx], 2)])
    return xy.ravel().tolist()


class Ros2EditorBridge:
    """后台 ROS 2 通信线程：订阅位姿/轨迹/底盘状态，按前端指令发 /initial_path、/initialpose、急停。"""

    def __init__(
        self,
        frame_id="world",
        odom_topic="/lio/odom",
        initial_path_topic="/initial_path",
        initial_pose_topic="/initialpose",
        editor_estop_topic="/m20/editor_estop",
        bridge_status_topic="/m20/bridge_status",
        profile_topic="/m20/pct_profile_check",
        bspline_topic="/planning/bspline",
        # 订阅未膨胀原始占据体素 (/grid_map/occupancy，点数比 occupancy_inflate 少 ~50 倍)，
        # 避免触发单线程 scan_planner_node 以 20 Hz 序列化 ~20 万膨胀点云拖慢避障响应！
        occ_inflate_topic="/grid_map/occupancy",
        ros_argv=None,
    ):
        import rclpy
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry, Path
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import Bool, Int64, String

        try:
            from scan_planner_msgs.msg import Bspline
        except ImportError:
            Bspline = None

        self._rclpy = rclpy
        self._PoseStamped = PoseStamped
        self._PoseWithCovarianceStamped = PoseWithCovarianceStamped
        self._Path = Path
        self._Bool = Bool
        self._String = String
        self.frame_id = frame_id

        self._lock = threading.Lock()
        self._latest_odom = None
        self._latest_odom_mono = 0.0
        self._latest_odom_speed = 0.0
        self._latest_odom_stamp_lag = None
        self._odom_history = deque(maxlen=60)
        self._route_stamp = None
        self._route_status = ""
        self._patrol = None
        self._Int64 = Int64
        self._latest_bridge_status = None
        self._latest_bridge_mono = 0.0
        self._latest_bspline_pts = []
        self._latest_bspline_mono = 0.0
        self._latest_occ_xy = []
        self._latest_occ_mono = 0.0
        self._editor_estop = False
        self._running = True

        rclpy.init(args=ros_argv)
        self._node = Node("map_route_editor")

        path_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        rel_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self._path_pub = self._node.create_publisher(Path, initial_path_topic, path_qos)
        self._pause_pub = self._node.create_publisher(Int64, "/m20/pause_route", rel_qos)
        self._profile_pub = self._node.create_publisher(String, profile_topic, rel_qos)
        self._initpose_pub = self._node.create_publisher(
            PoseWithCovarianceStamped, initial_pose_topic, rel_qos
        )
        # /m20/editor_estop 使用 TRANSIENT_LOCAL + 激活期 5Hz 周期重发，防跨 RMW 丢包
        self._estop_pub = self._node.create_publisher(Bool, editor_estop_topic, path_qos)
        self._last_estop_repub_mono = 0.0

        self._odom_sub = self._node.create_subscription(
            Odometry, odom_topic, self._on_odom, qos_profile_sensor_data
        )
        self._route_sub = self._node.create_subscription(
            String, "planning/route_status", self._on_route_status, 10)
        self._status_sub = self._node.create_subscription(
            String, bridge_status_topic, self._on_bridge_status, 10
        )
        self._occ_sub = self._node.create_subscription(
            PointCloud2, occ_inflate_topic, self._on_occ_inflate, qos_profile_sensor_data
        )
        if Bspline is not None:
            self._bspline_sub = self._node.create_subscription(
                Bspline, bspline_topic, self._on_bspline, 10
            )

        self._thread = threading.Thread(target=self._spin_loop, daemon=True)
        self._thread.start()

    def _spin_loop(self):
        while self._running and self._rclpy.ok():
            try:
                self._rclpy.spin_once(self._node, timeout_sec=0.05)
                # 急停激活期间以 5 Hz 持续重发 Bool(True)，确保跨 RMW / 重连底盘桥接立即收到
                now_m = time.monotonic()
                with self._lock:
                    estop_on = self._editor_estop
                if estop_on and (now_m - self._last_estop_repub_mono) >= 0.20:
                    self._last_estop_repub_mono = now_m
                    msg = self._Bool()
                    msg.data = True
                    self._estop_pub.publish(msg)
            except Exception:
                break

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return
        v = msg.twist.twist.linear
        vx = float(v.x) if math.isfinite(v.x) else 0.0
        vy = float(v.y) if math.isfinite(v.y) else 0.0
        vz = float(v.z) if math.isfinite(v.z) else 0.0
        speed = math.sqrt(vx * vx + vy * vy + vz * vz)
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        now_m = time.monotonic()
        stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        stamp_lag = None
        if stamp_sec > 1.0:
            now_ros_sec = self._node.get_clock().now().nanoseconds * 1e-9
            lag = now_ros_sec - stamp_sec
            if abs(lag) < 60.0:
                stamp_lag = round(lag, 3)
        with self._lock:
            self._latest_odom = {
                "x": round(float(p.x), 4),
                "y": round(float(p.y), 4),
                "z": round(float(p.z), 4),
                "yaw": round(float(yaw), 4),
                "vx": round(vx, 3),
                "vy": round(vy, 3),
                "vz": round(vz, 3),
                "frame_id": msg.header.frame_id or self.frame_id,
            }
            self._latest_odom_speed = speed
            self._latest_odom_mono = now_m
            self._latest_odom_stamp_lag = stamp_lag
            if not self._odom_history or (now_m - self._odom_history[-1][0]) >= 0.10:
                self._odom_history.append((now_m, float(p.x), float(p.y), float(p.z)))
                if self._patrol:
                    self._patrol.observe(self._latest_odom)

    def _on_route_status(self, msg):
        stamp, _, state = msg.data.partition(" ")
        with self._lock:
            if stamp == self._route_stamp:
                self._route_status = state
                if self._patrol:
                    pose = self._latest_odom if time.monotonic()-self._latest_odom_mono < .4 else None
                    self._patrol.report(state, pose)

    def _on_bridge_status(self, msg):
        try:
            parsed = json.loads(msg.data)
        except Exception:
            return
        with self._lock:
            self._latest_bridge_status = parsed
            self._latest_bridge_mono = time.monotonic()
            if self._patrol:
                self._patrol.feedback(parsed)

    def _on_bspline(self, msg):
        pts = [[round(float(p.x), 3), round(float(p.y), 3), round(float(p.z), 3)] for p in msg.pos_pts]
        with self._lock:
            self._latest_bspline_pts = pts
            self._latest_bspline_mono = time.monotonic()

    def _on_occ_inflate(self, msg):
        now_m = time.monotonic()
        with self._lock:
            if (now_m - self._latest_occ_mono) < 0.20:
                return
            if not msg.width and not msg.data:
                self._latest_occ_xy = []
                self._latest_occ_mono = now_m
                return
            rp = self._latest_odom
        if rp is None or msg.point_step < 12 or not msg.data:
            return
        try:
            offs = {f.name: int(f.offset) for f in msg.fields}
            if not ("x" in offs and "y" in offs and "z" in offs):
                return
            ox, oy, oz = offs["x"], offs["y"], offs["z"]
            raw = np.frombuffer(msg.data, dtype=np.uint8)
            n_pts = len(raw) // int(msg.point_step)
            if n_pts <= 0:
                return
            mat = raw[: n_pts * int(msg.point_step)].reshape(n_pts, int(msg.point_step))
            xs = np.ascontiguousarray(mat[:, ox : ox + 4]).view(np.float32).ravel()
            ys = np.ascontiguousarray(mat[:, oy : oy + 4]).view(np.float32).ravel()
            zs = np.ascontiguousarray(mat[:, oz : oz + 4]).view(np.float32).ravel()
            rx, ry, rz = float(rp["x"]), float(rp["y"]), float(rp["z"])
            out_xy = _extract_occ_xy_slice(xs, ys, zs, rx, ry, rz)
            with self._lock:
                self._latest_occ_xy = out_xy
                self._latest_occ_mono = now_m
        except Exception:
            return

    def _planner_count(self):
        # The velocity bridge also subscribes to /initial_path. Counting
        # that endpoint as the planner would report a false ready state.
        return sum(info.node_name == "scan_planner_node" for info in
                   self._node.get_subscriptions_info_by_topic(self._path_pub.topic_name))

    def get_live_state(self):
        now = time.monotonic()
        with self._lock:
            odom_age = round(now - self._latest_odom_mono, 2) if self._latest_odom else None
            status_age = round(now - self._latest_bridge_mono, 2) if self._latest_bridge_status else None
            occ_age = round(now - self._latest_occ_mono, 2) if self._latest_occ_mono > 0.0 else None
            # 计算最近 ~1.0s 的位置漂移量
            drift_1s = 0.0
            if self._latest_odom is not None and len(self._odom_history) >= 2:
                cur_x, cur_y, cur_z = (
                    float(self._latest_odom["x"]),
                    float(self._latest_odom["y"]),
                    float(self._latest_odom["z"]),
                )
                ref = None
                for item in reversed(self._odom_history):
                    if (now - item[0]) >= 0.8:
                        ref = item
                        break
                if ref is None:
                    ref = self._odom_history[0]
                dt_hist = now - ref[0]
                if 0.35 <= dt_hist <= 2.5:
                    drift_1s = math.dist((cur_x, cur_y, cur_z), (ref[1], ref[2], ref[3])) / max(0.8, dt_hist)
            bsp_age = round(now - self._latest_bspline_mono, 2) if self._latest_bspline_mono > 0.0 else None
            # 超过 12s 未更新的历史局部 B-spline 自动过期，避免上一趟跑完后旧轨迹残留在地图上
            bsp = list(self._latest_bspline_pts) if (bsp_age is not None and bsp_age < 12.0) else []
            hover_stop = False
            if len(bsp) >= 4 and bsp_age is not None and bsp_age < 8.0:
                p0 = bsp[0]
                spread = max(math.dist(p0, p) for p in bsp)
                hover_stop = spread < 0.06
            return {
                "robot_pose": self._latest_odom,
                "odom_age_sec": odom_age,
                "odom_alive": odom_age is not None and odom_age < 0.4,
                "odom_speed_mps": round(float(self._latest_odom_speed), 3),
                "odom_drift_1s_m": round(float(drift_1s), 3),
                "odom_stamp_lag_sec": self._latest_odom_stamp_lag,
                "bridge_status": self._latest_bridge_status,
                "route_status": self._route_status,
                "patrol": self._patrol.summary() if self._patrol else None,
                "bridge_age_sec": status_age,
                "bridge_alive": status_age is not None and status_age < 1.25,
                "bspline_pts": bsp,
                "planner_hover_stop": hover_stop,
                "live_occ_xy": list(self._latest_occ_xy) if (occ_age is not None and occ_age < 4.0) else [],
                "live_occ_count": len(self._latest_occ_xy) // 2 if (occ_age is not None and occ_age < 4.0) else 0,
                "editor_estop": self._editor_estop,
                "planner_subscribers": self._planner_count(),
                "initpose_subscribers": int(self._initpose_pub.get_subscription_count()),
                "estop_subscribers": int(self._estop_pub.get_subscription_count()),
                "profile_subscribers": int(self._profile_pub.get_subscription_count()),
            }

    def clear_view_cache(self):
        with self._lock:
            self._latest_bspline_pts = []
            self._latest_bspline_mono = 0.0

    def patrol_details(self):
        with self._lock:
            return self._patrol.details() if self._patrol else None

    def pause(self, stamp):
        with self._lock:
            if (not self._patrol or self._patrol.stamp != stamp or
                    self._patrol.phase not in ("TRACKING","REOBSERVING","PAUSING","UNCONFIRMED","PENDING")):
                raise ValueError("巡检已结束或发生变化")
            self._patrol.phase = "PAUSING"
            self._pause_pub.publish(self._Int64(data=int(stamp)))

    def resume(self, stamp, session, map_id):
        with self._lock:
            if not self._patrol:
                raise ValueError("没有待继续的巡检")
            return self._patrol.resume(stamp, session, map_id)

    def publish_path(self, waypoints, frame_id=None, patrol=None, resume_stamp=None):
        msg = self._Path()
        msg.header.frame_id = frame_id or self.frame_id
        msg.header.stamp = self._node.get_clock().now().to_msg()
        for x, y, z in waypoints:
            pose = self._PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = float(z)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        with self._lock:
            if resume_stamp:
                self._patrol.resume(resume_stamp, patrol.session, patrol.map_id)
            elif self._patrol and self._patrol.phase in ("PENDING","TRACKING","REOBSERVING","SETTLING","PAUSING"):
                raise ValueError("已有巡检在执行，请先暂停")
            self._route_stamp = str(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
            self._route_status = "PENDING"
            self._patrol = patrol
            if patrol:
                patrol.arm(self._route_stamp)
        self._path_pub.publish(msg)
        return self._planner_count()

    def publish_initialpose(self, x, y, z, yaw=0.0, frame_id=None):
        msg = self._PoseWithCovarianceStamped()
        msg.header.frame_id = frame_id or self.frame_id
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = float(z)
        msg.pose.pose.orientation.z = math.sin(0.5 * float(yaw))
        msg.pose.pose.orientation.w = math.cos(0.5 * float(yaw))
        self._initpose_pub.publish(msg)
        return int(self._initpose_pub.get_subscription_count())

    def publish_estop(self, active):
        flag = bool(active)
        with self._lock:
            self._editor_estop = flag
        self._last_estop_repub_mono = time.monotonic()
        msg = self._Bool()
        msg.data = flag
        self._estop_pub.publish(msg)
        return int(self._estop_pub.get_subscription_count())

    def confirm_profile(self, waypoints, zones, body_height, control_session="", speeds=None):
        # Preflight has no effect on the active path. Only /initial_path commits a profile.
        expected = profile_id(waypoints, zones, body_height, speeds)
        request = str(time.monotonic_ns())
        msg = self._String()
        msg.data = json.dumps({"frame_id": self.frame_id, "points": waypoints,
                               "control_session": control_session, "speeds": speeds, "request": request})
        self._profile_pub.publish(msg)
        deadline = time.monotonic()+1.8
        while time.monotonic() < deadline:
            live = self.get_live_state()
            status = live.get("bridge_status") or {}
            if (live.get("bridge_alive") and status.get("pct_profile_id") == expected
                    and status.get("profile_request") == request
                    and (not control_session or status.get("control_session")==control_session)):
                return True
            time.sleep(.04)
        return False

    def shutdown(self):
        self._running = False
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        try:
            self._node.destroy_node()
        except Exception:
            pass
        try:
            self._rclpy.try_shutdown()
        except Exception:
            pass


# ==============================================================================
# 4. Web 应用状态与 HTTP API
# ==============================================================================
class EditorAppState:
    """管理当前先验地图、只读切片与离线/在线状态。"""

    def __init__(
        self,
        pcd_path="",
        maps_dir="",
        routes_dir="",
        body_height=0.50,
        frame_id="world",
        initial_route_path="",
        ros_bridge=None,
    ):
        self.lock = threading.Lock()
        self.dispatch_lock = threading.Lock()
        self.body_height = float(body_height)
        self.frame_id = frame_id
        self.ros_bridge = ros_bridge
        self.maps_dir = os.path.abspath(maps_dir) if maps_dir else (
            os.path.dirname(os.path.abspath(pcd_path)) if pcd_path else os.getcwd()
        )
        self.routes_dir = os.path.abspath(routes_dir) if routes_dir else os.path.join(os.getcwd(), "routes")
        os.makedirs(self.routes_dir, exist_ok=True)
        self.map_search_dirs, self.route_search_dirs = self._discover_data_dirs()
        self.last_sync_summary = self.sync_maps_from_peers()

        self.pcd_path = ""
        self.points = np.zeros((0, 3), dtype=np.float32)
        self.planning_cache = PlanningCache(self.points)
        self.floors = []
        self.story_heights = []
        self.landings = []
        self.stairwell_zones = []
        self.layers = []
        self.initial_waypoints = []
        self.simulator = ClosedLoopRouteSimulator()
        self._cloud3d_cache = {}

        if pcd_path and os.path.isfile(pcd_path):
            self.load_pcd(pcd_path)
        else:
            self.layers = detect_z_layers(self.points)

        if initial_route_path and os.path.isfile(initial_route_path):
            with open(initial_route_path, "r", encoding="utf-8") as handle:
                parsed = parse_route_yaml_text(handle.read())
                self.initial_waypoints = parsed["waypoints"]

    def _discover_data_dirs(self):
        """Isolate field data and examples. Legacy cross-directory imports are opt-in."""
        if os.environ.get("M20_IMPORT_LEGACY_DATA") != "1":
            return [self.maps_dir], [self.routes_dir]
        repo_root = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "..", "..", ".."))
        ws_parent = os.path.abspath(os.path.join(repo_root, ".."))
        map_cands = [
            self.maps_dir,
            os.path.join(ws_parent, "data", "maps"),
            os.path.join(repo_root, "data", "maps"),
            "/ws/data/maps",
        ]
        route_cands = [
            self.routes_dir,
            os.path.join(ws_parent, "data", "routes"),
            os.path.join(repo_root, "data", "routes"),
            "/ws/data/routes",
        ]

        def _uniq_existing(cands, primary):
            seen = set()
            out = []
            for p in cands:
                if not p:
                    continue
                ap = os.path.abspath(p)
                if ap in seen:
                    continue
                if ap == os.path.abspath(primary) or os.path.isdir(ap):
                    seen.add(ap)
                    out.append(ap)
            return out

        return _uniq_existing(map_cands, self.maps_dir), _uniq_existing(route_cands, self.routes_dir)

    def sync_maps_from_peers(self):
        """启动与刷新时非破坏性地双向发现并补齐缺失的 .pcd 与 .yaml。"""
        copied_maps = []
        copied_routes = []
        if os.path.isdir(self.maps_dir) and os.access(self.maps_dir, os.W_OK):
            for src_dir in self.map_search_dirs[1:]:
                if not os.path.isdir(src_dir):
                    continue
                try:
                    for entry in sorted(os.listdir(src_dir)):
                        if not entry.lower().endswith(".pcd"):
                            continue
                        src_f = os.path.join(src_dir, entry)
                        dst_f = os.path.join(self.maps_dir, entry)
                        if not os.path.isfile(src_f):
                            continue
                        if not os.path.exists(dst_f):
                            try:
                                shutil.copy2(src_f, dst_f)
                                copied_maps.append(entry)
                            except OSError:
                                pass
                except OSError:
                    pass

        if os.path.isdir(self.routes_dir) and os.access(self.routes_dir, os.W_OK):
            for src_dir in self.route_search_dirs[1:]:
                if not os.path.isdir(src_dir):
                    continue
                try:
                    for entry in sorted(os.listdir(src_dir)):
                        if not entry.lower().endswith(".yaml"):
                            continue
                        src_f = os.path.join(src_dir, entry)
                        dst_f = os.path.join(self.routes_dir, entry)
                        if os.path.isfile(src_f) and not os.path.isfile(dst_f):
                            try:
                                shutil.copy2(src_f, dst_f)
                                copied_routes.append(entry)
                            except OSError:
                                pass
                except OSError:
                    pass
        return {"copied_maps": copied_maps, "copied_routes": copied_routes}

    def list_available_maps(self):
        """实时扫描全部已发现地图目录，返回按文件名去重排序的 .pcd 列表。"""
        self.map_search_dirs, self.route_search_dirs = self._discover_data_dirs()
        seen = {}
        for d in self.map_search_dirs:
            if not os.path.isdir(d):
                continue
            try:
                for entry in sorted(os.listdir(d)):
                    if entry.lower().endswith(".pcd") and os.path.isfile(os.path.join(d, entry)):
                        if entry not in seen:
                            seen[entry] = os.path.join(d, entry)
            except OSError:
                pass
        return sorted(seen.keys())

    def resolve_map_path(self, filename):
        """优先在主 maps_dir 中查找，其次在所有自动发现的备选地图目录中查找 .pcd 文件。"""
        if filename and os.path.isabs(filename) and os.path.isfile(filename):
            return filename
        clean = os.path.basename(str(filename or "").strip())
        if not clean:
            raise ValueError("文件名不能为空")
        if not clean.lower().endswith(".pcd"):
            clean += ".pcd"
        for d in self.map_search_dirs:
            cand = os.path.join(d, clean)
            if os.path.isfile(cand):
                return cand
        return os.path.join(self.maps_dir, clean)

    def load_pcd(self, path):
        abs_path = os.path.abspath(path)
        online = self.ros_bridge is not None
        before = os.stat(abs_path)
        pts = load_pcd_points(abs_path)
        floors, story_heights, landings = detect_floors_and_heights(pts)
        zones = auto_propose_stairwell_zones(pts, floors, story_heights)

        layers = _build_layers_from_floors(pts, floors, story_heights)
        # The desktop shortcut previews the physical robot. The 65 cm
        # synthetic envelope remains available only to explicit test fixtures.
        envelope = machine_envelope()
        cache = PlanningCache(pts, read_track(abs_path), self.body_height, envelope)
        if online or os.environ.get("M20_DESKTOP_PLANNER") == "1":
            from pct.preprocess.pct_global import DesktopPlanner, verify_onboard
            if online:
                verify_onboard()
                cache.onboard = True
            sha = hashlib.sha256()
            with open(abs_path, "rb") as source:
                for block in iter(lambda: source.read(1024*1024), b""):
                    sha.update(block)
                after = os.fstat(source.fileno())
            if (before.st_ino, before.st_size, before.st_mtime_ns) != (
                    after.st_ino, after.st_size, after.st_mtime_ns):
                raise ValueError("地图正在更新，请稍后重新载入")
            cache.desktop = DesktopPlanner(cache, abs_path, sha.hexdigest())
        with self.lock:
            self.planning_cache = cache
            self.pcd_path = abs_path
            self.points = pts
            self.floors = floors
            self.story_heights = story_heights
            self.landings = landings
            self.stairwell_zones = zones
            self.layers = layers
            self._cloud3d_cache = {}
        self.simulator.stop(reset=True)
        return {
            "map_id": cache.map_id,
            "pcd_path": abs_path,
            "num_points": int(len(pts)),
            "floors": floors,
            "story_heights": story_heights,
            "landings": landings,
            "stairwell_zones": zones,
            "layers": layers,
        }

    def list_files(self, directory, suffix):
        if not directory or not os.path.isdir(directory):
            return []
        found = []
        for entry in sorted(os.listdir(directory)):
            if entry.lower().endswith(suffix):
                found.append(entry)
        return found

    def resolve_safe_path(self, base_dir, filename, expected_ext):
        clean = os.path.basename(str(filename or "").strip())
        if not clean:
            raise ValueError("文件名不能为空")
        if expected_ext and not clean.lower().endswith(expected_ext):
            clean += expected_ext
        return os.path.join(base_dir, clean)

    def get_floor_preview(self, floor_id, body=False):
        with self.lock:
            floor = next((f for f in self.floors if f["id"] == floor_id), None)
            if floor is None:
                return {"ok": False, "error": "楼层已变化，请重新载入地图"}
            z = floor["z_floor"]
            cap = min([2.25] + [f["z_floor"]-z-.25 for f in self.floors if f["z_floor"] > z])
            zones = [r for r in self.stairwell_zones if floor_id in (r["from_floor"], r["to_floor"])]
            path = self.pcd_path
            single = len(self.floors) == 1 and not zones
            key = ("floor", path, z, cap, body, single, tuple(
                (r["x_min"], r["x_max"], r["y_min"], r["y_max"]) for r in zones))
            if key in self._cloud3d_cache:
                return self._cloud3d_cache[key]
            pts = self.points
        # Keep ROS status reads responsive during projection.
        result = floor_preview(pts, z, cap, zones)
        if body:
            poses = read_track(path)
            result["body"] = body_preview(pts, result, poses, single)
            result["bievr"] = poses is not None
        with self.lock:
            if pts is self.points:
                if len(self._cloud3d_cache) >= 8:
                    self._cloud3d_cache.pop(next(iter(self._cloud3d_cache)))
                self._cloud3d_cache[key] = result
        return result

    def get_pointcloud_3d(self, voxel_size=0.15, max_points=55000, solid=False, zone_id=None):
        with self.lock:
            zone = next((z for z in self.stairwell_zones if z["id"] == zone_id), None) if solid else None
            bounds = tuple((zone[a+"_min"], zone[a+"_max"]) for a in "xyz") if zone else None
            key = (("solid", self.pcd_path, bounds) if solid else
                   (self.pcd_path, round(float(voxel_size), 3), int(max_points)))
            cached = self._cloud3d_cache.get(key)
            if cached is not None:
                return cached
            pts = self.points
        if bounds:
            # Local resolution can be finer than the full building's budget allows.
            lo, hi = np.array(bounds).T
            crop = pts[((pts >= lo-.50) & (pts <= hi+.50)).all(axis=1)]
            payload = preview_voxels(crop, size=.10)
        elif solid:
            payload = preview_voxels(pts)
        else:
            payload = extract_pointcloud_3d_payload(pts, voxel_size=voxel_size, max_points=max_points)
        with self.lock:
            if pts is self.points:
                if len(self._cloud3d_cache) >= 8:
                    self._cloud3d_cache.pop(next(iter(self._cloud3d_cache)))
                self._cloud3d_cache[key] = payload
        return payload


def _locate_html_path():
    candidates = [
        os.path.join(SCRIPT_DIR, "..", "web", "map_route_editor.html"),
        os.path.join(SCRIPT_DIR, "map_route_editor.html"),
    ]
    try:
        from ament_index_python.packages import get_package_share_directory

        share_dir = get_package_share_directory("scan_planner")
        candidates.append(os.path.join(share_dir, "web", "map_route_editor.html"))
    except Exception:
        pass
    for path in candidates:
        if os.path.isfile(path):
            return os.path.abspath(path)
    raise FileNotFoundError(f"Could not locate map_route_editor.html in: {candidates}")


def _check_pose_bounds(rp, pts, bounds=None):
    """Check whether live /lio/odom pose has diverged or left the loaded PCD map bounds."""
    if not rp:
        return False, ""
    try:
        rx = float(rp.get("x", 0.0))
        ry = float(rp.get("y", 0.0))
        rz = float(rp.get("z", 0.0))
    except Exception:
        return True, "定位数据异常（非有限值）"
    if not (math.isfinite(rx) and math.isfinite(ry) and math.isfinite(rz)) or max(abs(rx), abs(ry), abs(rz)) > 500.0:
        return True, f"定位发散/严重越界 ({rx:.1f}, {ry:.1f}, {rz:.1f}m)，请点击 [设起点/重定位] 或重启导航"
    if pts is not None and len(pts) > 0:
        pmin, pmax = bounds if bounds is not None else (pts.min(axis=0), pts.max(axis=0))
        if (
            rx < float(pmin[0]) - 6.0 or rx > float(pmax[0]) + 6.0
            or ry < float(pmin[1]) - 6.0 or ry > float(pmax[1]) + 6.0
            or rz < float(pmin[2]) - 3.5 or rz > float(pmax[2]) + 3.5
        ):
            return True, (
                f"位姿 ({rx:.2f}, {ry:.2f}, {rz:.2f}m) 超出当前地图范围 "
                f"X[{pmin[0]:.1f}..{pmax[0]:.1f}] Y[{pmin[1]:.1f}..{pmax[1]:.1f}] Z[{pmin[2]:.1f}..{pmax[2]:.1f}]"
            )
    return False, ""


def _check_pose_drift(live):
    """Detect /lio/odom queue latency or abnormal velocity/drift while chassis /NAV_CMD is zero."""
    if not live or not live.get("odom_alive"):
        return False, ""
    lag = live.get("odom_stamp_lag_sec")
    if lag is not None:
        try:
            lag_f = float(lag)
        except Exception:
            lag_f = 0.0
        if 0.80 < lag_f < 60.0:
            return True, (
                f"定位队列延迟过高 ({lag_f:.2f}s > 0.80s)，/lio/odom 滞后实车！"
                "禁止发车，请重启导航或检查 GOS 负载"
            )
    bs = live.get("bridge_status") or {}
    cmd_out = bs.get("cmd_out") or [0.0, 0.0, 0.0]
    cmd_zero = max((abs(float(c)) for c in cmd_out), default=0.0) < 0.02
    if not cmd_zero:
        return False, ""
    spd = float(live.get("odom_speed_mps") or 0.0)
    drift = float(live.get("odom_drift_1s_m") or 0.0)
    if spd > 0.14 or drift > 0.22:
        return True, (
            f"定位静止漂移/速度异常 (v={spd:.2f}m/s, 1s位移={drift:.2f}m)，"
            "疑似重定位错位或正在手动牵行！请停稳静置 3 秒确认收敛或重新重定位"
        )
    return False, ""


def _pose_status(live, points, bounds):
    # /api/state is also used when restarting localization. Reuse only a
    # fresh, valid estimate from the same map, just as in the live editor.
    diverged, bounds_msg = (_check_pose_bounds(live.get("robot_pose"), points, bounds)
                            if live.get("odom_alive") else (False, ""))
    drifting, drift_msg = _check_pose_drift(live) if not diverged else (False, "")
    return dict(live, pose_diverged=diverged, pose_bounds_msg=bounds_msg,
                odom_drifting=drifting, odom_drift_msg=drift_msg)


def _check_route_start_proximity(rp, wps, body_height, max_dz_m=1.2, max_dist_m=3.0):
    """校验起点，在线执行调用方传入 0.35 m 高差和 0.60 m 三维距离。"""
    if rp is None or not wps:
        return False, "", None, None
    rgz = float(rp["z"]) - float(body_height)
    wp0 = wps[0]
    start_dist_m = round(math.dist((float(rp["x"]), float(rp["y"]), rgz), (float(wp0[0]), float(wp0[1]), float(wp0[2]))), 2)
    start_dz_m = round(abs(rgz - float(wp0[2])), 2)
    if start_dz_m > float(max_dz_m):
        return (
            True,
            (
                f"安全拦截：路线起点高程 ({wp0[2]:.2f}m) 与机器狗当前地面 ({rgz:.2f}m) 相差 {start_dz_m:.2f}m（跨错楼层），"
                "禁止发车！请点击「全部清空」后重新选点（系统会自动从机器狗当前位置起步）。"
            ),
            start_dist_m,
            start_dz_m,
        )
    if start_dist_m > float(max_dist_m):
        return (
            True,
            (
                f"安全拦截：路线起点距机器狗当前位置 {start_dist_m:.2f}m (> {max_dist_m:.1f}m)，"
                "疑似忘记清空旧路线！请点击「全部清空」后重新选点（系统会自动从机器狗当前位置起步）。"
            ),
            start_dist_m,
            start_dz_m,
        )
    return False, "", start_dist_m, start_dz_m


def create_http_server(app_state, host="0.0.0.0", port=8088, html_path=None):
    html_file = html_path or _locate_html_path()
    recorder = panel = None
    if (os.environ.get("M20_DESKTOP_CAPTURE") == "1" and host == "127.0.0.1"
            and app_state.ros_bridge is None):
        import importlib.util
        base = Path(__file__).resolve().parent
        spec = importlib.util.spec_from_file_location("m20_desktop", base / "desktop.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        recorder = module.DesktopRecorder(app_state.maps_dir)
        panel = base.parent / "web" / "panel.html"

    class EditorHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            # 静默常规高频轮询日志，保持终端清爽
            if args and any(tok in str(args[0]) for tok in (
                    "/api/state", "/api/live", "/api/sim/status", "/api/record/preview")):
                return
            sys.stderr.write(f"[map_route_editor] {fmt % args}\n")
            sys.stderr.flush()

        def _audit_log(self, action, detail):
            ts = time.strftime("%H:%M:%S")
            sys.stderr.write(f"[WEB-ACTION {ts}] {action}: {detail}\n")
            sys.stderr.flush()

        def _send_json(self, payload, status=HTTPStatus.OK):
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _read_json_body(self):
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            return json.loads(raw.decode("utf-8"))

        def do_GET(self):
            parsed = urllib.parse.urlparse(self.path)
            if parsed.path in ("/", "/index.html") or (panel is not None and parsed.path == "/record"):
                with open(html_file, "rb") as handle:
                    data = handle.read()
                if panel is not None:
                    views = panel.read_bytes() + panel.with_name("record.html").read_bytes()
                    data = data.replace(b"</body>", views + b"</body>")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                if recorder is not None:
                    self.send_header("X-Frame-Options", "DENY")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return

            if parsed.path.startswith("/vendor/"):
                fname = os.path.basename(parsed.path[len("/vendor/"):])
                vendor_file = os.path.join(os.path.dirname(html_file), "vendor", fname)
                if fname and os.path.isfile(vendor_file):
                    with open(vendor_file, "rb") as handle:
                        data = handle.read()
                    ctype = "application/javascript; charset=utf-8" if fname.endswith(".js") else "application/octet-stream"
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", ctype)
                    self.send_header("Content-Length", str(len(data)))
                    self.send_header("Cache-Control", "public, max-age=3600")
                    self.end_headers()
                    self.wfile.write(data)
                    return
                self._send_json({"error": f"Vendor asset not found: {fname}"}, HTTPStatus.NOT_FOUND)
                return

            if parsed.path == "/api/pct_mesh":
                cache = app_state.planning_cache
                try:
                    pct = cache.pct()
                except ValueError as exc:
                    self._send_json(dict(error=str(exc)), HTTPStatus.BAD_REQUEST)
                    return
                # Rendering annotations never change the measured picking Z.
                fields = [pct.xyz, pct.cells[:, 4], pct.preferred]
                query = urllib.parse.parse_qs(parsed.query)
                if query.get("profile") == ["1"]:
                    fields.append(pct.floor_z)
                    if query.get("patches") == ["1"]:
                        fields.append(pct.patch)
                buf = np.column_stack(fields).astype("<f4").tobytes()
                self.send_response(200)
                self.send_header("X-PCT-Fields", str(len(fields)+2))
                self.send_header("X-PCT-Desktop", "1" if cache.desktop and not cache.onboard else "0")
                self.send_header("Content-Type", "application/octet-stream")
                self.send_header("Content-Length", str(len(buf)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Map-ID", cache.map_id)
                self.send_header("X-PCT-Plan-Half-Width", str(PLAN_HALF_WIDTH))
                self.send_header("X-PCT-Track", "1" if cache.track is not None else "0")
                self.send_header("X-PCT-Cache", "disk" if pct.cache_hit else "built")
                self.end_headers()
                self.wfile.write(buf)
                return

            if parsed.path == "/api/pct_coverage":
                cache = app_state.planning_cache
                try:
                    result = cache.track_coverage()
                    if cache is not app_state.planning_cache:
                        raise ValueError("地图已切换，请重新检查")
                    self._send_json(result)
                except ValueError as exc:
                    self._send_json(dict(ok=False, error=str(exc)), HTTPStatus.BAD_REQUEST)
                return

            if parsed.path == "/api/floor_preview":
                qs = urllib.parse.parse_qs(parsed.query)
                self._send_json(app_state.get_floor_preview(qs.get("floor", [""])[0],
                                                           qs.get("body") == ["1"]))
                return

            if parsed.path == "/api/pointcloud_3d":
                qs = urllib.parse.parse_qs(parsed.query)
                vs = float(qs.get("voxel_size", ["0.15"])[0])
                mp = int(qs.get("max_points", ["55000"])[0])
                payload = app_state.get_pointcloud_3d(voxel_size=vs, max_points=mp,
                                                     solid=qs.get("solid") == ["1"],
                                                     zone_id=qs.get("zone", [None])[0])
                self._send_json(payload)
                return

            if parsed.path == "/api/sim/status":
                with app_state.lock:
                    pts = app_state.points
                self._send_json({"ok": True, "sim": app_state.simulator.get_status(points=pts)})
                return

            if parsed.path == "/api/patrol":
                detail = app_state.ros_bridge.patrol_details() if app_state.ros_bridge else None
                self._send_json({"ok": True, "patrol": detail})
                return

            if parsed.path == "/api/live":
                live = (
                    app_state.ros_bridge.get_live_state()
                    if app_state.ros_bridge is not None
                    else {
                        "robot_pose": None,
                        "odom_age_sec": None,
                        "odom_alive": False,
                        "bridge_status": None,
                        "bridge_age_sec": None,
                        "bspline_pts": [],
                        "editor_estop": False,
                        "planner_subscribers": 0,
                    }
                )
                with app_state.lock:
                    pts = app_state.points
                    cache = app_state.planning_cache
                    bounds = cache.bounds
                    zones = list(app_state.stairwell_zones)
                    bh = app_state.body_height
                rp = live.get("robot_pose")
                live_enriched = _pose_status(live, pts, bounds)
                pose_diverged = live_enriched["pose_diverged"]
                status = live.get("bridge_status") or {}
                live_enriched["in_stairwell"] = bool(status.get("in_stairwell")) and not pose_diverged
                live_enriched["active_stairwell_zone"] = (dict(id=status.get("active_stairwell_zone_id"),
                    name=status.get("active_stairwell_zone_name")) if live_enriched["in_stairwell"] else None)
                if rp is not None and not pose_diverged:
                    ego_real = extract_local_ego_points(pts, rp["x"], rp["y"], rp["z"] - bh, cache=cache)
                    live_enriched["local_obs_xy"] = ego_real["obs_xy"]
                    live_enriched["local_ground_xy"] = ego_real["ground_xy"]
                else:
                    live_enriched["local_obs_xy"] = []
                    live_enriched["local_ground_xy"] = []
                sim_st = app_state.simulator.get_status(points=pts, cache=cache)
                self._send_json({"ok": True, "online": app_state.ros_bridge is not None, "live": live_enriched, "sim": sim_st})
                return

            if parsed.path == "/api/maps":
                sync_res = app_state.sync_maps_from_peers()
                maps_list = app_state.list_available_maps()
                self._send_json(
                    {
                        "ok": True,
                        "maps_dir": app_state.maps_dir,
                        "map_search_dirs": app_state.map_search_dirs,
                        "available_maps": maps_list,
                        "current_map": os.path.basename(app_state.pcd_path) if app_state.pcd_path else "",
                        "synced": sync_res,
                    }
                )
                return

            if parsed.path == "/api/preflight":
                live = (
                    app_state.ros_bridge.get_live_state()
                    if app_state.ros_bridge is not None
                    else {
                        "robot_pose": None,
                        "odom_age_sec": None,
                        "odom_alive": False,
                        "bridge_status": None,
                        "bridge_age_sec": None,
                        "bridge_alive": False,
                        "bspline_pts": [],
                        "editor_estop": False,
                        "planner_subscribers": 0,
                        "initpose_subscribers": 0,
                        "estop_subscribers": 0,
                        "profile_subscribers": 0,
                    }
                )
                bs = live.get("bridge_status") or {}
                online = app_state.ros_bridge is not None
                odom_ok = bool(live.get("odom_alive"))
                initpose_subs = int(live.get("initpose_subscribers") or 0)
                planner_subs = int(live.get("planner_subscribers") or 0)
                estop_subs = int(live.get("estop_subscribers") or 0)
                bridge_alive = bool(live.get("bridge_alive"))
                dryrun = bs.get("dryrun")
                m_state = bs.get("motion_state")
                gait_ok = bool(bs.get("gait_confirmed"))
                active_gait = bs.get("active_gait_name", "unknown")
                estop_active = bool(live.get("editor_estop") or bs.get("editor_estop") or bs.get("hard_estop") or bs.get("soft_estop"))
                estop_wait = bool(bs.get("estop_wait_new_path"))

                if not online:
                    reloc_item = {"status": "offline", "title": "重定位 (/lio/odom)", "detail": "离线模式（未连接机载 ROS 2）"}
                    exec_item = {"status": "offline", "title": "路线执行 (/initial_path)", "detail": "离线模式（仅仿真可用）"}
                    estop_item = {"status": "offline", "title": "急停保护 (/m20/editor_estop)", "detail": "离线仿真急停可用"}
                else:
                    pose_diverged = False
                    pose_out_msg = ""
                    odom_drifting = False
                    odom_drift_msg = ""
                    if odom_ok:
                        rp = live.get("robot_pose") or {}
                        with app_state.lock:
                            cache = app_state.planning_cache
                        pose_diverged, pose_out_msg = _check_pose_bounds(rp, cache.points, cache.bounds)
                        if not pose_diverged:
                            odom_drifting, odom_drift_msg = _check_pose_drift(live)
                        live["pose_diverged"] = pose_diverged
                        live["pose_bounds_msg"] = pose_out_msg
                        live["odom_drifting"] = odom_drifting
                        live["odom_drift_msg"] = odom_drift_msg
                        if pose_diverged:
                            reloc_item = {
                                "status": "fail",
                                "title": "重定位 (/lio/odom)",
                                "detail": pose_out_msg + (" · /initialpose 已锁定需重启" if initpose_subs == 0 else " · 可直接点击重定位"),
                            }
                        elif odom_drifting:
                            reloc_item = {
                                "status": "fail",
                                "title": "重定位 (/lio/odom)",
                                "detail": odom_drift_msg,
                            }
                        else:
                            rx = float(rp.get("x", 0.0))
                            ry = float(rp.get("y", 0.0))
                            rz = float(rp.get("z", 0.0))
                            reloc_item = {
                                "status": "pass",
                                "title": "重定位 (/lio/odom)",
                                "detail": f"在线 ({rx:.2f}, {ry:.2f}, {rz:.2f}m)"
                                + (" · 已锁定" if initpose_subs == 0 else " · 可随时重定位"),
                            }
                    elif initpose_subs > 0:
                        reloc_item = {
                            "status": "warn",
                            "title": "重定位 (/lio/odom)",
                            "detail": f"等待 /initialpose 初值（重定位节点已订阅={initpose_subs}，请在地图拖拽定位并设 Yaw°）",
                        }
                    else:
                        reloc_item = {
                            "status": "fail",
                            "title": "重定位 (/lio/odom)",
                            "detail": "无 /lio/odom 且 /initialpose 无订阅者，请先启动 reloc-start / nav-dryrun / nav-live",
                        }

                    if planner_subs <= 0:
                        exec_item = {"status": "fail", "title": "路线执行 (/initial_path)", "detail": "scan_planner_node 未订阅 /initial_path"}
                    elif pose_diverged:
                        exec_item = {"status": "fail", "title": "路线执行 (/initial_path)", "detail": "定位已发散/越界，已禁止下发路径！请先重启重定位"}
                    elif odom_drifting:
                        exec_item = {"status": "fail", "title": "路线执行 (/initial_path)", "detail": "检测到静止定位漂移/移动中，已拦截发车！请停稳确认稳定后再执行"}
                    elif not odom_ok:
                        exec_item = {"status": "warn", "title": "路线执行 (/initial_path)", "detail": "规划器已就绪，但尚无 /lio/odom（下发会被忽略）"}
                    elif not bridge_alive:
                        exec_item = {"status": "warn", "title": "路线执行 (/initial_path)", "detail": "规划器已就绪，但未收到 /m20/bridge_status（底盘桥接未启或跨 RMW 未通）"}
                    elif bs.get("guard_reason"):
                        exec_item = {"status": "fail", "title": "Mode 3 速度保护", "detail": bs["guard_reason"]}
                    elif dryrun:
                        exec_item = {"status": "warn", "title": "路线执行 (/initial_path)", "detail": "当前为 DRYRUN 空跑模式（仅发 /cmd_vel_dryrun，底盘不会移动）"}
                    elif m_state != 17:
                        exec_item = {"status": "warn", "title": "路线执行 (/initial_path)", "detail": f"底盘未进入 RL(17) 控制（当前 state={m_state}），下发后底盘将保持零速"}
                    elif estop_active:
                        exec_item = {"status": "fail", "title": "路线执行 (/initial_path)", "detail": "急停处于激活状态，请先安全核查并解除急停"}
                    else:
                        exec_item = {
                            "status": "pass",
                            "title": "路线执行 (/initial_path)",
                            "detail": f"LIVE 就绪 · RL(17) · 步态 {active_gait}" + (" · 已确认" if gait_ok else " · 静止自动切步态"),
                        }

                    if estop_subs <= 0 and not bridge_alive:
                        estop_item = {"status": "fail", "title": "急停保护 (/m20/editor_estop)", "detail": "底盘桥接未订阅 /m20/editor_estop，实机请务必手握实体遥控急停"}
                    elif estop_active:
                        estop_item = {"status": "warn", "title": "急停保护 (/m20/editor_estop)", "detail": f"急停已触发并 5Hz 锁止（订阅={estop_subs}，桥接确认={bool(bs.get('editor_estop'))}）"}
                    elif estop_wait:
                        estop_item = {"status": "warn", "title": "急停保护 (/m20/editor_estop)", "detail": "已解除急停，防窜车锁生效中（重新点击开始执行后恢复移动）"}
                    else:
                        estop_item = {"status": "pass", "title": "急停保护 (/m20/editor_estop)", "detail": f"链路连通（订阅={estop_subs} · TRANSIENT_LOCAL + 5Hz 重发防丢包）"}

                self._send_json(
                    {
                        "ok": True,
                        "online": online,
                        "checks": {
                            "relocalization": reloc_item,
                            "execution": exec_item,
                            "estop": estop_item,
                        },
                        "live": live,
                    }
                )
                return

            if parsed.path == "/api/state":
                live = (
                    app_state.ros_bridge.get_live_state()
                    if app_state.ros_bridge is not None
                    else {
                        "robot_pose": None,
                        "odom_age_sec": None,
                        "odom_alive": False,
                        "bridge_status": None,
                        "bridge_age_sec": None,
                        "bspline_pts": [],
                        "editor_estop": False,
                        "planner_subscribers": 0,
                    }
                )
                with app_state.lock:
                    live_enriched = _pose_status(live, app_state.points, app_state.planning_cache.bounds)
                    status = live.get("bridge_status") or {}
                    live_enriched["in_stairwell"] = bool(status.get("in_stairwell"))
                    live_enriched["active_stairwell_zone"] = (dict(id=status.get("active_stairwell_zone_id"),
                        name=status.get("active_stairwell_zone_name")) if live_enriched["in_stairwell"] else None)
                    resp = {
                        "version": "2.0",
                        "profile": "mapping-nav",
                        "online": app_state.ros_bridge is not None,
                        "recorder_enabled": recorder is not None,
                        "pct_strategy": "wide" if app_state.planning_cache.desktop else "offline",
                        "walking_envelope": app_state.planning_cache.envelope._asdict(),
                        "plan_half_width_m": PLAN_HALF_WIDTH,
                        "guard_half_width_m": GUARD_HALF_WIDTH,
                        "pcd_path": app_state.pcd_path,
                        "pcd_name": os.path.basename(app_state.pcd_path) if app_state.pcd_path else "",
                        "num_points": int(len(app_state.points)),
                        "floors": app_state.floors,
                        "story_heights": app_state.story_heights,
                        "landings": app_state.landings,
                        "stairwell_zones": app_state.stairwell_zones,
                        "map_id": app_state.planning_cache.map_id,
                        "layers": app_state.layers,
                        "body_height": app_state.body_height,
                        "frame_id": app_state.frame_id,
                        "maps_dir": app_state.maps_dir,
                        "map_search_dirs": app_state.map_search_dirs,
                        "routes_dir": app_state.routes_dir,
                        "available_maps": app_state.list_available_maps(),
                        "available_routes": app_state.list_files(app_state.routes_dir, ".yaml"),
                        "initial_waypoints": app_state.initial_waypoints,
                        "live": live_enriched,
                        "sim": app_state.simulator.get_status(points=None),
                    }
                self._send_json(resp)
                return

            if parsed.path == "/api/map_slice":
                qs = urllib.parse.parse_qs(parsed.query)
                with app_state.lock:
                    default_layer = app_state.layers[0] if app_state.layers else {"z_min": -1.0, "z_max": 5.0, "z_floor": -0.45}
                    z_min = float(qs.get("z_min", [default_layer["z_min"]])[0])
                    z_max = float(qs.get("z_max", [default_layer["z_max"]])[0])
                    z_floor_raw = qs.get("z_floor", [None])[0]
                    z_floor = float(z_floor_raw) if z_floor_raw not in (None, "", "null") else None
                    payload = extract_slice_payload(app_state.points, z_min, z_max, z_floor=z_floor)
                self._send_json(payload)
                return

            self._send_json({"error": f"Not found: {parsed.path}"}, HTTPStatus.NOT_FOUND)

        def _dispatch(self, body, resume):
            if app_state.ros_bridge is None:
                self._audit_log("publish_path", "blocked=offline")
                self._send_json(
                    {"ok": False, "error": "当前为离线模式，无法直接向 ROS 2 下发；请先保存 YAML 后传至 GOS"},
                    HTTPStatus.BAD_REQUEST,
                )
                return
            cache = app_state.planning_cache
            bh = app_state.body_height
            session = body.get("control_session", "")
            if resume:
                mission = app_state.ros_bridge.resume(body.get("stamp"), session, cache.map_id)
            else:
                path = [tuple(float(v) for v in p[:3]) for p in body.get("waypoints", [])]
                if not 2 <= len(path) <= 4096:
                    raise ValueError("路线需要 2 至 4096 个航点")
                mission = Patrol(path, body.get("via", []), body.get("checkpoints", []),
                                 cruise_limits(body.get("speeds")), session, bh, cache.map_id)
                if body.get("reference_id") is not None:
                    if (body.get("map_id") != cache.map_id or body["reference_id"] !=
                            reference_digest(cache, path, app_state.frame_id, mission.via, mission.stops)):
                        raise ValueError("桌面路线或当前配置已变化，请重新载入，未下发")
                if mission.stops:
                    full = validate_waypoints_list(path, frame_id=app_state.frame_id, pcd_points=cache.points, cache=cache)
                    check_pct_report(full, cache, path, bh)
                    if not full["passed"]:
                        raise ValueError(" / ".join(full["errors"]))
            wps = list(mission.path[mission.start:mission.end+1])
            report = validate_waypoints_list(wps, frame_id=app_state.frame_id, pcd_points=cache.points, cache=cache)
            check_pct_report(report, cache, wps, bh)
            if not report["passed"]:
                self._audit_log("publish_path", f"blocked=validation_failed errors={report['errors']}")
                self._send_json({"ok": False, "error": " / ".join(report["errors"]), "validation": report},
                                HTTPStatus.BAD_REQUEST)
                return
            zones = gait_zones(wps, bh, cache.pct())
            before = app_state.ros_bridge.get_live_state().get("bridge_status") or {}
            if before.get("chassis_claimed") is False and not before.get("dryrun"):
                raise ValueError("仅定位中，请在顶部接管底盘后再开始巡检。")
            if before.get("dryrun") is not True and (
                    before.get("usage_mode") != 1 or not session or
                    session != before.get("control_session")):
                raise ValueError("未确认当前导航模式，或遥控器已接管。请核对模式与定位，重新下发。")
            speeds = mission.speeds
            if not app_state.ros_bridge.confirm_profile(wps, zones, bh, session, speeds):
                raise ValueError("底盘未确认当前路径的 PCT 步态区间，请检查桥接版本和通信")
            # Re-read live telemetry after CPU work and profile acknowledgement.
            live_now = app_state.ros_bridge.get_live_state()
            bs_now = live_now.get("bridge_status") or {}
            if (bs_now.get("dryrun") is not before.get("dryrun") or
                    (bs_now.get("dryrun") is not True and
                     (bs_now.get("usage_mode") != 1 or bs_now.get("control_session") != session))):
                raise ValueError("控制权已变化，本次下发已取消。")
            if not live_now.get("planner_subscribers"):
                self._send_json({"ok": False, "error": "scan_planner_node 未订阅 /initial_path"},
                                HTTPStatus.BAD_REQUEST)
                return
            if (not live_now.get("odom_alive") or not live_now.get("robot_pose")
                    or not live_now.get("bridge_alive") or bs_now.get("guard_reason") != ""
                    or (not bs_now.get("dryrun") and bs_now.get("motion_state") != 17)):
                self._send_json({"ok": False, "error": "请先检查定位、桥接及速度保护状态 "
                                 + str(bs_now.get("guard_reason", "请更新 GOS 并全量编译") or "")}, HTTPStatus.BAD_REQUEST)
                return
            if (live_now.get("editor_estop") or bs_now.get("editor_estop")
                    or bs_now.get("hard_estop") or bs_now.get("soft_estop")):
                self._audit_log("publish_path", "blocked=estop_active")
                self._send_json(
                    {"ok": False, "error": "当前处于 E-STOP 急停锁定状态，请先核实安全并解除急停后再下发路线"},
                    HTTPStatus.BAD_REQUEST,
                )
                return
            rp = live_now["robot_pose"]
            anchor = (rp["x"], rp["y"], rp["z"] - bh)
            if math.dist(anchor, wps[0]) > .05:
                connection = [anchor, wps[0]]
                issue = execution_route_error(cache, connection) or cache.pct().supported(connection)
                if issue or math.dist(anchor[:2], wps[0][:2]) > .60 or abs(anchor[2]-wps[0][2]) > .35:
                    raise ValueError(issue or "起点与当前位置不符，请重新规划")
            start_dist_m = None
            rp = live_now.get("robot_pose")
            if rp is not None and live_now.get("odom_alive"):
                rx, ry, rz = float(rp.get("x", 0.0)), float(rp.get("y", 0.0)), float(rp.get("z", 0.0))
                out_of_bounds = (
                    not (math.isfinite(rx) and math.isfinite(ry) and math.isfinite(rz))
                    or max(abs(rx), abs(ry), abs(rz)) > 500.0
                )
                if not out_of_bounds and len(cache.points) > 0:
                    pmin, pmax = cache.bounds
                    out_of_bounds = (
                        rx < float(pmin[0]) - 10.0 or rx > float(pmax[0]) + 10.0
                        or ry < float(pmin[1]) - 10.0 or ry > float(pmax[1]) + 10.0
                        or rz < float(pmin[2]) - 5.0 or rz > float(pmax[2]) + 5.0
                    )
                if out_of_bounds:
                    self._audit_log("publish_path", f"blocked=pose_out_of_bounds pose=({rx:.2f},{ry:.2f},{rz:.2f})")
                    self._send_json(
                        {
                            "ok": False,
                            "error": (
                                f"安全拦截：当前 /lio/odom 位姿 ({rx:.2f}, {ry:.2f}, {rz:.2f}m) 已严重越界或发散，"
                                "禁止下发实机路线！请确认机器狗在对应先验地图现场并重启重定位。"
                            ),
                        },
                        HTTPStatus.BAD_REQUEST,
                    )
                    return
                drifting_now, drift_msg_now = _check_pose_drift(live_now)
                if drifting_now:
                    self._audit_log(
                        "publish_path",
                        f"blocked=odom_drifting speed={live_now.get('odom_speed_mps')} drift1s={live_now.get('odom_drift_1s_m')}",
                    )
                    self._send_json(
                        {
                            "ok": False,
                            "error": f"安全拦截：{drift_msg_now}",
                        },
                        HTTPStatus.BAD_REQUEST,
                    )
                    return
            start_dz_m = None
            if rp is not None and wps:
                blocked_prox, prox_msg, start_dist_m, start_dz_m = _check_route_start_proximity(
                    rp, wps, bh, max_dz_m=0.35, max_dist_m=0.60
                )
                if blocked_prox and live_now.get("odom_alive"):
                    self._audit_log(
                        "publish_path",
                        f"blocked=start_proximity dist={start_dist_m}m dz={start_dz_m}m wp0={tuple(round(v, 2) for v in wps[0])}",
                    )
                    self._send_json({"ok": False, "error": prox_msg}, HTTPStatus.BAD_REQUEST)
                    return
            with app_state.lock:
                if cache is not app_state.planning_cache:
                    raise ValueError("地图已变化，请重新规划")
                if bs_now.get("pct_profile_id") != profile_id(wps, zones, bh, speeds):
                    raise ValueError("步态确认已过期，请重试")
                subs = app_state.ros_bridge.publish_path(wps, frame_id=app_state.frame_id, patrol=mission,
                                                        resume_stamp=body.get("stamp") if resume else None)
            warnings_exec = []
            if subs == 0:
                warnings_exec.append("scan_planner_node 未订阅 /initial_path（请确认已启动 nav-dryrun 或 nav-live）")
            if not live_now.get("odom_alive"):
                warnings_exec.append("当前无活跃 /lio/odom，规划器在重定位收敛前会忽略本次路径")
            if start_dz_m is not None and start_dz_m > 0.45:
                warnings_exec.append(
                    f"首航点地面高程 ({wps[0][2]:.2f}m) 与机器狗当前地面 ({rp['z'] - bh:.2f}m) 相差 {start_dz_m:.2f}m，请重新规划"
                )
            elif start_dist_m is not None and start_dist_m > 1.5:
                warnings_exec.append(
                    f"机器狗当前位姿距路线起点 {start_dist_m:.2f}m，请核对起点是否与当前位置一致（若开始新路线请先点「全部清空」再选新点）"
                )
            if bs_now.get("dryrun") is True:
                warnings_exec.append("底盘桥接当前处于 DRYRUN 空跑模式（仅发 /cmd_vel_dryrun，狗不会实体移动）")
            self._audit_log(
                "publish_path",
                f"ok=True pts={len(wps)} subs={subs} start_dist={start_dist_m}m dz={start_dz_m}m "
                f"wp0={tuple(round(v, 2) for v in wps[0]) if wps else None} "
                f"wpN={tuple(round(v, 2) for v in wps[-1]) if wps else None} "
                f"warnings={len(warnings_exec)}",
            )
            self._send_json(
                {
                    "ok": True,
                    "published_points": len(wps),
                    "subscribers": subs,
                    "gait_sections": len(zones),
                    "odom_alive": bool(live_now.get("odom_alive")),
                    "start_dist_m": start_dist_m,
                    "bridge_dryrun": bs_now.get("dryrun"),
                    "warnings": warnings_exec,
                    "validation": report,
                }
            )
            return


        def do_POST(self):
            parsed = urllib.parse.urlparse(self.path)
            if parsed.path.startswith("/api/record/"):
                host_port = f"127.0.0.1:{self.server.server_port}"
                if (recorder is None or self.headers.get("Host") != host_port
                        or self.headers.get("Origin") != "http://" + host_port
                        or self.headers.get("X-M20-Recorder") != "1"
                        or self.headers.get_content_type() != "application/json"):
                    self._send_json({"ok": False, "error": "请从本机桌面控制台操作。"}, HTTPStatus.FORBIDDEN)
                    return
                try:
                    if not 0 < int(self.headers.get("Content-Length", 0)) <= 1024:
                        raise ValueError("录制请求大小无效。")
                    body = self._read_json_body()
                    if not isinstance(body, dict):
                        raise ValueError("录制请求格式无效。")
                    result = recorder.request(parsed.path[len("/api/record/"):], body,
                                              current=app_state.planning_cache)
                except (ValueError, RuntimeError) as exc:
                    result = {"ok": False, "error": str(exc)}
                except Exception:
                    result = {"ok": False, "error": "请求超时或本地连接异常，请重连查看机载任务状态。"}
                self._send_json(result)
                return
            try:
                body = self._read_json_body()
            except Exception as exc:
                self._send_json({"ok": False, "error": f"Invalid JSON: {exc}"}, HTTPStatus.BAD_REQUEST)
                return

            try:
                if body.get("map_id") and body["map_id"] != app_state.planning_cache.map_id:
                    raise ValueError("地图已经变化，请刷新后重新选点")
                if parsed.path == "/api/probe_point":
                    with app_state.lock:
                        pts = app_state.points
                        cache = app_state.planning_cache
                        zones = list(app_state.stairwell_zones)
                    px = float(body["x"])
                    py = float(body["y"])
                    res = estimate_ground_z_and_clearance(
                        pts,
                        x=px,
                        y=py,
                        z_min=float(body.get("z_min", -1.0)),
                        z_max=float(body.get("z_max", 5.0)),
                        z_hint=body.get("z_hint"),
                        flat_lock_z=body.get("flat_lock_z"), cache=cache,
                    )
                    in_z = find_active_stairwell_zone(px, py, res["z"] + app_state.body_height, zones, margin_xy=0.0, margin_z=0.35)
                    if res["point_count"] == 0:
                        surf = "无点云"
                    elif res["clearance_m"] is not None and res["clearance_m"] < GUARD_HALF_WIDTH:
                        surf = "近墙/障碍"
                    elif in_z is not None:
                        surf = "楼梯踏面"
                    else:
                        surf = "踏面"
                    res["surface_type"] = surf
                    self._send_json({"ok": True, **res})
                    return

                if parsed.path in ("/api/pct_surfaces", "/api/plan_pct"):
                    with app_state.lock:
                        cache = app_state.planning_cache
                        bh = app_state.body_height
                        frame = app_state.frame_id
                    if parsed.path == "/api/pct_surfaces":
                        surfaces = cache.pct().surfaces(float(body["x"]), float(body["y"]), surveyed=True)
                        result = dict(ok=True, map_id=cache.map_id, surfaces=surfaces)
                    else:
                        if body.get("baseline") or body.get("preference","wide") != "wide":
                            raise ValueError("控制台只支持净距优先的平滑路线")
                        with planning_cpu(app_state, cache):
                            result = plan_pct(cache, body["points"], bh, frame,
                                              stop_targets=body.get("stop_targets", []))
                    if cache is not app_state.planning_cache:
                        raise ValueError("地图已切换，请重新选点")
                    self._send_json(result)
                    return

                if parsed.path == "/api/validate_route":
                    with app_state.lock:
                        pts = app_state.points
                        cache = app_state.planning_cache
                    identity = None
                    expected = body.get("reference_id")
                    if body.get("desktop_reference") is True or expected is not None:
                        if body.get("map_id") != cache.map_id:
                            raise ValueError("桌面与机载地图不一致，请同步后重新规划")
                        identity = reference_digest(cache, body["waypoints"], app_state.frame_id,
                                                    body.get("via", []), body.get("checkpoints", []))
                        if expected is not None and expected != identity:
                            raise ValueError("地图、净空配置或原始航点不一致，已阻止载入。请核对双端配置。")
                    report = validate_waypoints_list(
                        body.get("waypoints", []), frame_id=app_state.frame_id, pcd_points=pts, cache=cache
                    )
                    check_pct_report(report, cache, body["waypoints"], app_state.body_height)
                    if cache is not app_state.planning_cache:
                        raise ValueError("地图已切换，请重新核对路线")
                    self._send_json({"ok": True, "validation": report,
                                     "reference_id": identity if report["passed"] else None})
                    return

                if parsed.path == "/api/save_route":
                    waypoints = [tuple(float(v) for v in p[:3]) for p in body.get("waypoints", [])]
                    if len(waypoints) < 2:
                        self._send_json({"ok": False, "error": "至少需要 2 个航点才能保存"}, HTTPStatus.BAD_REQUEST)
                        return
                    out_path = app_state.resolve_safe_path(
                        app_state.routes_dir, body.get("filename", "route_editor.yaml"), ".yaml"
                    )
                    yaml_text = build_reference_path_yaml(
                        waypoints, frame_id=app_state.frame_id, body_height=app_state.body_height
                    )
                    via = indices(body.get("via", []), len(waypoints))
                    stops = indices(body.get("checkpoints", []), len(waypoints))
                    if not set(stops).issubset(via):
                        raise ValueError("停车点必须是已选途经点")
                    if via:
                        doc = yaml.safe_load(yaml_text)
                        params = doc["reference_path_publisher"]["ros__parameters"]
                        params["m20_via"] = via
                        if stops:
                            params["m20_checkpoints"] = stops
                        yaml_text = yaml.safe_dump(doc, sort_keys=False)
                    atomic_write(out_path, yaml_text)

                    rev_path = ""
                    if body.get("also_reverse", False):
                        stem = os.path.splitext(os.path.basename(out_path))[0]
                        rev_name = "route_2f_1f.yaml" if stem == "route_1f_2f" else f"{stem}_rev.yaml"
                        rev_path = os.path.join(app_state.routes_dir, rev_name)
                        rev_text = build_reference_path_yaml(
                            list(reversed(waypoints)),
                            frame_id=app_state.frame_id,
                            body_height=app_state.body_height,
                        )
                        atomic_write(rev_path, rev_text)

                    self._send_json(
                        {
                            "ok": True,
                            "path": out_path,
                            "rev_path": rev_path,
                            "yaml_text": yaml_text,
                        }
                    )
                    return

                if parsed.path == "/api/load_route":
                    if "yaml_text" in body and body["yaml_text"]:
                        parsed_route = parse_route_yaml_text(body["yaml_text"])
                    else:
                        in_path = app_state.resolve_safe_path(
                            app_state.routes_dir, body.get("filename", ""), ".yaml"
                        )
                        with open(in_path, "r", encoding="utf-8") as handle:
                            parsed_route = parse_route_yaml_text(handle.read())
                    with app_state.lock:
                        pts = app_state.points
                        cache = app_state.planning_cache
                    report = validate_waypoints_list(
                        parsed_route["waypoints"], frame_id=parsed_route["frame_id"], pcd_points=pts, cache=cache
                    )
                    check_pct_report(report, cache, parsed_route["waypoints"], app_state.body_height)
                    self._send_json({"ok": True, **parsed_route, "validation": report})
                    return

                if parsed.path == "/api/refresh_maps":
                    sync_res = app_state.sync_maps_from_peers()
                    maps_list = app_state.list_available_maps()
                    self._send_json(
                        {
                            "ok": True,
                            "available_maps": maps_list,
                            "maps_dir": app_state.maps_dir,
                            "map_search_dirs": app_state.map_search_dirs,
                            "synced": sync_res,
                        }
                    )
                    return

                if parsed.path == "/api/load_pcd":
                    raw_name = body.get("filename", "")
                    cand = app_state.resolve_map_path(raw_name)
                    if (app_state.ros_bridge and app_state.pcd_path and
                            os.path.realpath(cand) != os.path.realpath(app_state.pcd_path) and
                            app_state.ros_bridge.get_live_state().get("planner_subscribers")):
                        self._send_json({"ok": False, "error": "规划器正在使用当前地图，请停机后用新地图重启导航"},
                                        HTTPStatus.BAD_REQUEST)
                        return
                    info = app_state.load_pcd(cand)
                    recent = os.environ.get("M20_LAST_MAP")
                    if recent and app_state.ros_bridge is None and os.path.dirname(cand) == app_state.maps_dir:
                        try:
                            atomic_write(recent, os.path.basename(cand))
                        except OSError as exc:
                            logging.warning("Cannot save last desktop map: %s", exc)
                    self._send_json({"ok": True, **info, "available_maps": app_state.list_available_maps()})
                    return

                if parsed.path == "/api/pause":
                    if app_state.ros_bridge is None:
                        raise ValueError("未连接机载端")
                    app_state.ros_bridge.pause(body.get("stamp"))
                    self._send_json({"ok": True})
                    return

                if parsed.path in ("/api/publish_path", "/api/resume"):
                    if not app_state.dispatch_lock.acquire(blocking=False):
                        raise ValueError("正在规划或下发巡检，请勿重复操作")
                    try:
                        self._dispatch(body, parsed.path == "/api/resume")
                    finally:
                        app_state.dispatch_lock.release()
                    return

                if parsed.path == "/api/publish_initialpose":
                    if app_state.ros_bridge is None:
                        self._send_json({"ok": False, "error": "离线模式无法发布 /initialpose"}, HTTPStatus.BAD_REQUEST)
                        return
                    x = float(body["x"])
                    y = float(body["y"])
                    yaw = float(body.get("yaw", 0.0))
                    if "z" in body and body["z"] is not None:
                        z = float(body["z"])
                    else:
                        z = float(body.get("ground_z", -app_state.body_height)) + app_state.body_height
                    subs = app_state.ros_bridge.publish_initialpose(x, y, z, yaw=yaw, frame_id=app_state.frame_id)
                    live_now = app_state.ros_bridge.get_live_state()
                    warn_msg = None
                    if subs == 0:
                        warn_msg = "BIEVR 定位节点尚未订阅 /initialpose，请等待定位服务就绪后重试。"
                    self._audit_log(
                        "publish_initialpose",
                        f"pose=({x:.2f},{y:.2f},{z:.2f},yaw={yaw:.2f}) subs={subs} warn={bool(warn_msg)}",
                    )
                    self._send_json(
                        {
                            "ok": True,
                            "pose": {"x": x, "y": y, "z": round(z, 3), "yaw": round(yaw, 3)},
                            "subscribers": subs,
                            "odom_alive": bool(live_now.get("odom_alive")),
                            "warning": warn_msg,
                        }
                    )
                    return

                if parsed.path == "/api/sim/start":
                    wps = body.get("waypoints") or app_state.initial_waypoints
                    if not wps or len(wps) < 2:
                        self._send_json({"ok": False, "error": "请先生成至少包含 2 个航点的完整路径再启动仿真"}, HTTPStatus.BAD_REQUEST)
                        return
                    with app_state.lock:
                        cache = app_state.planning_cache
                        bh, pts = app_state.body_height, cache.points
                    report = validate_waypoints_list(wps, pcd_points=pts, cache=cache)
                    check_pct_report(report, cache, wps, bh)
                    if not report["passed"]:
                        raise ValueError(" / ".join(report["errors"]))
                    zones = gait_zones(wps, bh, cache.pct())
                    app_state.simulator.start(
                        wps,
                        stairwell_zones=zones,
                        body_height=bh,
                        speed_flat=float(body.get("speed_flat", 0.55)),
                        speed_stair=float(body.get("speed_stair", 0.40)),
                        hz=float(body.get("hz", 20.0)),
                        checkpoints=body.get("checkpoints", []),
                    )
                    self._send_json({"ok": True, "sim": app_state.simulator.get_status(points=pts)})
                    return

                if parsed.path == "/api/sim/resume":
                    app_state.simulator.resume()
                    self._send_json({"ok": True, "sim": app_state.simulator.get_status()})
                    return

                if parsed.path == "/api/sim/stop":
                    reset = bool(body.get("reset", False))
                    app_state.simulator.stop(reset=reset)
                    with app_state.lock:
                        pts = app_state.points
                    self._send_json({"ok": True, "sim": app_state.simulator.get_status(points=pts)})
                    return

                if parsed.path == "/api/clear_view":
                    if app_state.ros_bridge is not None:
                        app_state.ros_bridge.clear_view_cache()
                    app_state.simulator.stop(reset=True)
                    self._send_json({"ok": True})
                    return

                if parsed.path == "/api/estop":
                    active = bool(body.get("active", True))
                    app_state.simulator.set_estop(active)
                    if app_state.ros_bridge is not None:
                        subs = app_state.ros_bridge.publish_estop(active)
                        live_now = app_state.ros_bridge.get_live_state()
                        bs_now = live_now.get("bridge_status") or {}
                        warn_msg = (
                            "底盘桥接当前未订阅 /m20/editor_estop，请同步使用实体遥控器急停！"
                            if (active and subs == 0 and not live_now.get("bridge_alive"))
                            else None
                        )
                        self._audit_log("estop", f"active={active} subs={subs} mode=ros2")
                        self._send_json(
                            {
                                "ok": True,
                                "editor_estop": active,
                                "sim_estop": active,
                                "subscribers": subs,
                                "bridge_confirmed": bool(bs_now.get("editor_estop")) == active if live_now.get("bridge_alive") else None,
                                "estop_wait_new_path": bool(bs_now.get("estop_wait_new_path")),
                                "warning": warn_msg,
                                "mode": "ros2",
                            }
                        )
                        return
                    self._audit_log("estop", f"active={active} mode=sim")
                    self._send_json({"ok": True, "editor_estop": active, "sim_estop": active, "mode": "sim"})
                    return

                self._send_json({"ok": False, "error": f"Unknown API: {parsed.path}"}, HTTPStatus.NOT_FOUND)
            except (ValueError, TypeError, KeyError, OverflowError) as exc:
                self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.INTERNAL_SERVER_ERROR)

    class ReusableThreadingHTTPServer(ThreadingHTTPServer):
        allow_reuse_address = True
        daemon_threads = True

    server = ReusableThreadingHTTPServer((host, int(port)), EditorHandler)
    return server


def main():
    parser = argparse.ArgumentParser(
        description="Lynx M20 Pro Mode 3 Web Map Point & Route Editor (offline + online ROS 2)."
    )
    parser.add_argument("--pcd", default="", help="Path to prior .pcd point cloud map")
    parser.add_argument("--maps-dir", default="", help="Directory of .pcd maps for switching in UI")
    parser.add_argument("--routes-dir", default="", help="Directory for saving/loading Mode 3 route YAMLs")
    parser.add_argument("--route", default="", help="Optional initial route YAML to preload in editor")

    parser.add_argument("--body-height", type=float, default=0.50, help="Robot standing base_link height (m)")
    parser.add_argument("--frame-id", default="world", help="Global coordinate frame (default: world)")
    parser.add_argument("--odom", default="/lio/odom", help="Live odometry topic in online mode")
    parser.add_argument("--host", default="0.0.0.0", help="HTTP bind address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8088, help="HTTP server port (default: 8088)")
    parser.add_argument("--offline", action="store_true", help="Force offline mode (no ROS 2 / rclpy)")
    parser.add_argument("--open-browser", action="store_true", help="Open local browser automatically (offline use)")

    try:
        from rclpy.utilities import remove_ros_args

        cli_args = remove_ros_args(args=sys.argv)[1:]
    except ImportError:
        cli_args = sys.argv[1:]

    args = parser.parse_args(cli_args)

    ros_bridge = None
    if not args.offline:
        try:
            ros_bridge = Ros2EditorBridge(
                frame_id=args.frame_id,
                odom_topic=args.odom,
                ros_argv=sys.argv,
            )
            print(f"[map_route_editor] Online ROS 2 bridge active (odom={args.odom}, pub=/initial_path)")
        except ImportError:
            print("[map_route_editor] rclpy not found; falling back to OFFLINE mode.")
            ros_bridge = None

    app_state = EditorAppState(
        pcd_path=args.pcd,
        maps_dir=args.maps_dir,
        routes_dir=args.routes_dir,
        body_height=args.body_height,
        frame_id=args.frame_id,
        initial_route_path=args.route,
        ros_bridge=ros_bridge,
    )

    server = create_http_server(app_state, host=args.host, port=args.port)
    display_host = "127.0.0.1" if args.host in ("0.0.0.0", "") else args.host
    mode_label = "ONLINE (ROS 2)" if ros_bridge is not None else "OFFLINE"
    print("========================================================================")
    print(f" M20 Pro Mode 3 Web 地图选点编辑器已启动 [{mode_label}]")
    print(f"   访问地址 : http://{display_host}:{args.port}")
    if args.host == "0.0.0.0" and ros_bridge is not None:
        print(f"   机载访问 : http://{os.environ.get('M20_GOS_DDS_IP', '10.21.31.104')}:{args.port}")
    print(f"   当前地图 : {app_state.pcd_path or '(未指定，可在页面选择)'} ({len(app_state.points)} pts)")
    print(f"   路线目录 : {app_state.routes_dir}")
    print("========================================================================")

    if args.open_browser:
        webbrowser.open(f"http://{display_host}:{args.port}")

    import signal

    def _request_shutdown(_signum, _frame):
        threading.Thread(target=server.shutdown, daemon=True).start()

    try:
        signal.signal(signal.SIGTERM, _request_shutdown)
        signal.signal(signal.SIGINT, _request_shutdown)
    except Exception:
        pass

    try:
        server.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt:
        print("\n[map_route_editor] Shutting down...")
    finally:
        server.server_close()
        app_state.simulator.shutdown()
        if ros_bridge is not None:
            ros_bridge.shutdown()


if __name__ == "__main__":
    main()
