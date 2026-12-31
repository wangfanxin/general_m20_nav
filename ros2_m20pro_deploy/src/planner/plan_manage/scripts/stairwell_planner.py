"""Read-only preview slices and geometric containment for automatic gait sections."""
import math

import numpy as np


DEFAULT_REF_HEIGHT_M = 0.50
DEFAULT_VOXEL_SIZE_M = 0.15
DEFAULT_INFLATE_HARD_M = 0.30
DEFAULT_INFLATE_SOFT_M = 0.58
DEFAULT_BODY_Z_LO_M = 0.40
DEFAULT_BODY_Z_HI_M = 1.05


def detect_floors_and_heights(points, bin_size=0.10):
    """基于点云 Z 高程分布 + 站立净空 + 墙体/天花板包围度自动分楼层并测量层高 ΔH。

    Returns:
      (floors, story_heights, landings)
        - floors: list[dict] 主平层列表（1F, 2F, 3F, ...），按高程升序排列
        - story_heights: list[dict] 相邻楼层间层高 ΔH 与中间折返平台高程
        - landings: list[dict] 识别出的半层折返平台列表
    """
    if points is None or len(points) == 0:
        return [], [], []

    zs = points[:, 2]
    z_lo = float(np.floor(np.percentile(zs, 0.2) / bin_size) * bin_size)
    z_hi = float(np.ceil(np.percentile(zs, 99.8) / bin_size) * bin_size)
    edges = np.arange(z_lo, max(z_hi, z_lo + bin_size) + bin_size * 0.5, bin_size)
    hist, edges = np.histogram(zs, bins=edges)
    centers = 0.5 * (edges[:-1] + edges[1:])
    if len(hist) >= 3:
        smooth = np.convolve(hist.astype(np.float64), [0.25, 0.5, 0.25], mode="same")
    else:
        smooth = hist.astype(np.float64)

    gx = np.floor(points[:, 0] / 0.25).astype(np.int64)
    gy = np.floor(points[:, 1] / 0.25).astype(np.int64)
    cell_id = gx * 1000000 + gy

    bx = np.floor(points[:, 0] / 1.0).astype(np.int64)
    by = np.floor(points[:, 1] / 1.0).astype(np.int64)
    blk_id = bx * 1000000 + by

    min_bin_pts = max(25.0, float(smooth.max()) * 0.08)
    cands = []
    for i in range(len(centers)):
        if smooth[i] < min_bin_pts:
            continue
        left = smooth[i - 1] if i > 0 else -1.0
        right = smooth[i + 1] if i + 1 < len(smooth) else -1.0
        if not (smooth[i] >= left and smooth[i] >= right):
            continue
        zc = float(centers[i])
        m_surf = (zs >= zc - 0.14) & (zs <= zc + 0.14)
        surf_cells = np.unique(cell_id[m_surf])
        if len(surf_cells) < 12:
            continue

        # 1) 站立净空检查：[zc+0.35, zc+1.85] 内无顶板阻挡
        m_head = (zs >= zc + 0.35) & (zs <= zc + 1.85)
        head_cells = np.unique(cell_id[m_head])
        walk_cells = surf_cells[~np.isin(surf_cells, head_cells)]
        walk_ratio = len(walk_cells) / float(max(1, len(surf_cells)))

        # 2) 上方墙体包围度（3x3 的 1m 粗网格，[zc+0.45, zc+1.85]）
        s_coords = np.unique(np.column_stack((bx[m_surf], by[m_surf])), axis=0)
        m_wa = (zs >= zc + 0.45) & (zs <= zc + 1.85)
        wa_set = set(np.unique(blk_id[m_wa]).tolist())
        has_wall_ab = sum(
            1
            for cx, cy in s_coords
            if any(
                (int(cx + dx) * 1000000 + int(cy + dy)) in wa_set
                for dx in (-1, 0, 1)
                for dy in (-1, 0, 1)
            )
        )
        wall_ab_ratio = has_wall_ab / float(max(1, len(s_coords)))

        # 3) 房间天花板/上层楼板检查：[zc+2.05, zc+4.50]（真实室内地面上方 2~4.5m 有顶板，而天花板自身上方无顶板）
        m_ca = (zs >= zc + 2.05) & (zs <= zc + 4.50)
        ca_set = set(np.unique(blk_id[m_ca]).tolist())
        has_ceil_ab = sum(1 for cx, cy in s_coords if (int(cx) * 1000000 + int(cy)) in ca_set)
        ceil_ab_ratio = has_ceil_ab / float(max(1, len(s_coords)))

        # 4) 局部高程峰显著度
        lo_win = max(0, i - 5)
        hi_win = min(len(smooth), i + 6)
        bg_med = float(np.median(smooth[lo_win:hi_win]))
        prom = float(smooth[i]) / max(1.0, bg_med)

        z_exact = float(np.median(zs[m_surf]))
        cands.append(
            {
                "z": z_exact,
                "smooth": float(smooth[i]),
                "prom": prom,
                "area_m2": round(len(surf_cells) * 0.0625, 2),
                "walk_m2": round(len(walk_cells) * 0.0625, 2),
                "walk_ratio": walk_ratio,
                "wall_ab_ratio": wall_ab_ratio,
                "ceil_ab_ratio": ceil_ab_ratio,
                "score": float(smooth[i]) * (0.5 + prom) * (0.3 + walk_ratio),
                "is_landing": False,
            }
        )

    # 判断点云是否包含室内天花板（纯地面合成点云或露天场景自动回退不过滤天花板）
    has_ceilings = any(c["ceil_ab_ratio"] >= 0.55 for c in cands)
    filtered = []
    for c in cands:
        if has_ceilings:
            if c["wall_ab_ratio"] < 0.70 or c["ceil_ab_ratio"] < 0.60:
                continue
            if c["prom"] < 1.25 and c["walk_ratio"] < 0.25:
                continue
            if c["walk_ratio"] < 0.08:
                continue
        filtered.append(c)
    if not filtered:
        filtered = cands

    if not filtered:
        z_fb = round(float(np.percentile(zs, 10)), 3)
        return (
            [
                {
                    "id": "floor_1",
                    "floor_index": 1,
                    "name": f"1F (z={z_fb:+.2f}m)",
                    "z_floor": z_fb,
                    "z_min": round(z_fb - 0.35, 2),
                    "z_max": round(z_fb + 1.55, 2),
                    "area_m2": 0.0,
                    "walk_m2": 0.0,
                }
            ],
            [],
            [],
        )

    # 第一轮 NMS（1.4 m）：保留主平层与半层折返平台
    filtered.sort(key=lambda c: c["score"], reverse=True)
    merged = []
    for c in filtered:
        if all(abs(c["z"] - m["z"]) >= 1.4 for m in merged):
            merged.append(c)
    merged.sort(key=lambda c: c["z"])

    # 识别双跑楼梯中间半层折返平台（对称夹在两主层中间，半高 1.4~2.75 m，整层 <= 5.5 m）
    if len(merged) >= 3:
        idx = 1
        while idx < len(merged) - 1:
            dz_lo = merged[idx]["z"] - merged[idx - 1]["z"]
            dz_hi = merged[idx + 1]["z"] - merged[idx]["z"]
            if (
                1.4 <= dz_lo <= 2.75
                and 1.4 <= dz_hi <= 2.75
                and (dz_lo + dz_hi) <= 5.5
                and abs(dz_lo - dz_hi) <= 0.85
            ):
                merged[idx]["is_landing"] = True
                idx += 2
                continue
            idx += 1

    # 第二轮主平层 NMS（2.2 m）：剔除距上层主楼板 < 2.2 m 的下层天花板残留
    main_cands = [c for c in merged if not c["is_landing"]]
    main_cands.sort(key=lambda c: c["score"], reverse=True)
    main_floors = []
    for c in main_cands:
        if all(abs(c["z"] - m["z"]) >= 2.2 for m in main_floors):
            main_floors.append(c)
    main_floors.sort(key=lambda c: c["z"])
    if not main_floors:
        main_floors = merged[:1]

    floors = []
    for idx, c in enumerate(main_floors):
        zf = round(c["z"], 3)
        floors.append(
            {
                "id": f"floor_{idx + 1}",
                "floor_index": idx + 1,
                "name": f"{idx + 1}F (z={zf:+.2f}m)",
                "z_floor": zf,
                "z_min": round(zf - 0.35, 2),
                "z_max": round(zf + 1.55, 2),
                "area_m2": c["area_m2"],
                "walk_m2": c["walk_m2"],
            }
        )

    landings = [
        {"z": round(c["z"], 3), "area_m2": c["area_m2"], "walk_m2": c["walk_m2"]}
        for c in merged
        if c["is_landing"]
    ]

    story_heights = []
    for idx in range(len(floors) - 1):
        za = floors[idx]["z_floor"]
        zb = floors[idx + 1]["z_floor"]
        dh = round(zb - za, 3)
        mid_lands = [
            l["z"] for l in landings if za + 0.8 < l["z"] < zb - 0.8
        ]
        story_heights.append(
            {
                "id": f"stair_{idx + 1}_{idx + 2}",
                "from_floor": floors[idx]["id"],
                "to_floor": floors[idx + 1]["id"],
                "from_index": idx + 1,
                "to_index": idx + 2,
                "label": f"{idx + 1}F→{idx + 2}F",
                "delta_h_m": dh,
                "z_lower": za,
                "z_upper": zb,
                "landings_z": mid_lands,
            }
        )

    return floors, story_heights, landings


# ==============================================================================
# 2. 楼梯间坐标范围自动提议与区域判定
# ==============================================================================
def auto_propose_stairwell_zones(points, floors, story_heights):
    """根据相邻两层楼之间的斜坡/层间点云自动提议初始楼梯间坐标范围框（支持前端手动微调）。"""
    zones = []
    if points is None or len(points) == 0 or not story_heights:
        return zones

    zs = points[:, 2]
    for st in story_heights:
        za = float(st["z_lower"])
        zb = float(st["z_upper"])
        # 取两层楼的中间高程带（避开下层地面与上层楼板，聚焦楼梯跑道与折返平台）
        z_mid_lo = za + 0.45 * (zb - za) - 0.50
        z_mid_hi = za + 0.55 * (zb - za) + 0.50
        z_band_lo = max(za + 0.65, z_mid_lo)
        z_band_hi = min(zb - 0.65, z_mid_hi)
        if z_band_hi <= z_band_lo:
            z_band_lo, z_band_hi = za + 0.30, zb - 0.30

        # 进一步要求该 XY 位置在楼梯上下两段中都有中间高度点（剔除单层走廊的普通立墙）
        m_lo = (zs >= za + 0.55) & (zs <= za + 0.45 * (zb - za))
        m_hi = (zs >= za + 0.55 * (zb - za)) & (zs <= zb - 0.45)
        pts_lo = points[m_lo]
        pts_hi = points[m_hi]

        # 0.5 m 粗栅格交集定位同时包含上下跑段的楼梯井核心区
        cand_xy = None
        if len(pts_lo) > 30 and len(pts_hi) > 30:
            c_lo = set(
                (
                    np.floor(pts_lo[:, 0] / 0.5).astype(np.int64) * 100000
                    + np.floor(pts_lo[:, 1] / 0.5).astype(np.int64)
                ).tolist()
            )
            keys_hi = (
                np.floor(pts_hi[:, 0] / 0.5).astype(np.int64) * 100000
                + np.floor(pts_hi[:, 1] / 0.5).astype(np.int64)
            )
            in_both = np.isin(keys_hi, list(c_lo))
            if np.sum(in_both) > 40:
                cand_xy = pts_hi[in_both, :2]

        if cand_xy is None or len(cand_xy) < 40:
            m_mid = (zs >= z_band_lo) & (zs <= z_band_hi)
            sub_mid = points[m_mid]
            cand_xy = sub_mid[:, :2] if len(sub_mid) > 20 else points[:, :2]

        # 用 2D 密度峰值附近的分位数稳健框定楼梯井（避免远处走廊杂点拉大外框）
        if len(cand_xy) > 0:
            # 找 1.0m 粗块密度最高核心区域，取与其连通的主簇
            bx = np.floor(cand_xy[:, 0] / 1.0).astype(np.int32)
            by = np.floor(cand_xy[:, 1] / 1.0).astype(np.int32)
            uniq, counts = np.unique(np.column_stack((bx, by)), axis=0, return_counts=True)
            # 只保留密度 >= 峰值的 15% 的块，再取包含最密块的 8-连通分量
            thr = max(3, int(counts.max() * 0.15))
            dense_blocks = {
                (int(u[0]), int(u[1])) for u, c in zip(uniq, counts) if c >= thr
            }
            seed_idx = int(np.argmax(counts))
            seed = (int(uniq[seed_idx, 0]), int(uniq[seed_idx, 1]))
            cluster = set()
            stack = [seed]
            while stack:
                cur = stack.pop()
                if cur in cluster:
                    continue
                cluster.add(cur)
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        nb = (cur[0] + dx, cur[1] + dy)
                        if nb in dense_blocks and nb not in cluster:
                            stack.append(nb)
            xs_blk = [b[0] for b in cluster]
            ys_blk = [b[1] for b in cluster]
            x_min = round(float(min(xs_blk)) - 0.3, 2)
            x_max = round(float(max(xs_blk) + 1.0) + 0.3, 2)
            y_min = round(float(min(ys_blk)) - 0.3, 2)
            y_max = round(float(max(ys_blk) + 1.0) + 0.3, 2)
            # 防止异常过大（单栋常规楼梯井 <= 12m x 12m）
            if (x_max - x_min) > 14.0:
                xm = float(np.median(cand_xy[:, 0]))
                x_min, x_max = round(xm - 4.0, 2), round(xm + 4.0, 2)
            if (y_max - y_min) > 14.0:
                ym = float(np.median(cand_xy[:, 1]))
                y_min, y_max = round(ym - 4.0, 2), round(ym + 4.0, 2)
        else:
            x_min, x_max, y_min, y_max = -2.0, 6.0, -2.0, 3.0

        zones.append(
            {
                "id": st["id"],
                "name": f"楼梯间 {st['label']}",
                "from_floor": st["from_floor"],
                "to_floor": st["to_floor"],
                "label": st["label"],
                "x_min": x_min,
                "x_max": x_max,
                "y_min": y_min,
                "y_max": y_max,
                "z_min": round(za - 0.25, 2),
                "z_max": round(zb + 0.35, 2),
                "entry_lower": None,
                "entry_upper": None,
                "ref_height_m": DEFAULT_REF_HEIGHT_M,
                "voxel_size_m": DEFAULT_VOXEL_SIZE_M,
                "inflate_hard_m": DEFAULT_INFLATE_HARD_M,
                "inflate_soft_m": DEFAULT_INFLATE_SOFT_M,
                "auto_path": [],
                "auto_com_path": [],
                "auto_metrics": None,
            }
        )
    return zones


def point_in_stairwell_zone(x, y, z, zone, margin_xy=0.0, margin_z=0.0):
    """判断 3D 坐标 (x, y, z) 是否位于指定楼梯间三维包围盒内（可选外扩预进入裕度）。"""
    if not zone:
        return False
    try:
        x_min = float(zone["x_min"]) - float(margin_xy)
        x_max = float(zone["x_max"]) + float(margin_xy)
        y_min = float(zone["y_min"]) - float(margin_xy)
        y_max = float(zone["y_max"]) + float(margin_xy)
        z_min = float(zone["z_min"]) - float(margin_z)
        z_max = float(zone["z_max"]) + float(margin_z)
    except (KeyError, TypeError, ValueError):
        return False
    if not (x_min <= x <= x_max and y_min <= y <= y_max and z_min <= z <= z_max):
        return False
    if "centerline" not in zone:
        return True
    # A diagonal approach or a switchback leaves a lot of unrelated flat
    # ground in a bounding box. Match height and XY at the *same* station.
    ground = z-zone["body_height"]
    return any(abs(ground-h) <= .13+margin_z and
               (x-sx)**2+(y-sy)**2 <= (.24+margin_xy)**2
               for sx,sy,h in zone["centerline"])


def zone_bounds(zones):
    """Compact, comparable snapshot of the exact boxes used by the gait bridge."""
    keys = ("x_min", "x_max", "y_min", "y_max", "z_min", "z_max")
    return [[z["id"], *(round(float(z[key]), 3) for key in keys)] for z in zones]


def find_active_stairwell_zone(x, y, z, zones, margin_xy=0.25, margin_z=0.35, previous_id=None):
    """返回包含当前机器人位姿 (x, y, z) 的首个楼梯间区域；不在楼梯间内时返回 None。"""
    for zone in zones or []:
        # One PCT cell of exit hysteresis prevents repeated stationary gait
        # changes if odometry jitters at an approach or landing.
        hold = .12 if previous_id and previous_id == zone.get("id") else 0.
        if point_in_stairwell_zone(x, y, z, zone, margin_xy=margin_xy+hold, margin_z=margin_z):
            return zone
    return None
