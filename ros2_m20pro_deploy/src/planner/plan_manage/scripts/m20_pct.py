"""Point-cloud-only routing. All inputs/outputs use ground XYZ in the PCD frame."""
import hashlib
import json
import logging
import math
import os
from pathlib import Path
import platform
import subprocess
import sys
import tempfile
import threading
from functools import lru_cache
from typing import NamedTuple

import numpy as np
import yaml


def _half_widths():
    """Use only machine-local calibration, never a route or browser override."""
    path = os.environ.get("M20_FOOTPRINT_FILE")
    if not path and Path("/ws/data/footprint.json").is_file():
        path = "/ws/data/footprint.json"
    if path:
        data = json.loads(Path(path).read_text())
        measured = float(data["measured_half_width_m"])
        plan = float(data["plan_half_width_m"])
        guard = float(data["guard_half_width_m"])
        if not (0 < measured <= plan <= guard <= .33 and plan >= .18):
            raise ValueError("外廓、规划和实时检查半宽配置无效，请核对 footprint.json（米）")
        return plan, guard

    here = Path(__file__).resolve().parent
    config = here.parent / "config" / "planner_m20.yaml"
    if not config.is_file():
        config = here.parents[1] / "share" / "scan_planner" / "config" / "planner_m20.yaml"
    params = yaml.safe_load(config.read_text())["scan_planner_node"]["ros__parameters"]
    width = float(params["grid_map.double_cylinder_radius"])
    if not .25 <= width <= .33:
        raise ValueError("M20 规划半宽超出允许范围")
    return width, .33


PLAN_HALF_WIDTH, GUARD_HALF_WIDTH = _half_widths()

RES = 0.12
PREFERRED_HEIGHT = .80
STOCK_TOP = .57  # M20 Pro standing specification, not base_link Z.
ROOF_MARGIN = .08  # Engineering allowance, in addition to measured peak travel.
_WORKER_LOCK = threading.Lock()
_CACHE_LOCK = threading.Lock()


class Envelope(NamedTuple):
    minimum: float
    above_base: float
    source: str


UNCALIBRATED = Envelope(PREFERRED_HEIGHT, .28, "unverified")
DESKTOP = Envelope(round(STOCK_TOP+ROOF_MARGIN, 3), .15, "simulation")


@lru_cache(maxsize=1)
def machine_envelope():
    """Machine-local walking envelope. Never accept geometry from HTTP or route YAML."""
    path = os.environ.get("M20_CLEARANCE_FILE")
    if not path:
        return UNCALIBRATED
    data = json.loads(Path(path).read_text())
    # Both maxima include equipment and movement, and are measured independently.
    top = float(data["peak_height_m"])
    above = float(data["peak_above_base_m"])
    margin = float(data["margin_m"])
    if (not STOCK_TOP <= top <= PREFERRED_HEIGHT or not STOCK_TOP-.50-1e-6 <= above <= .30
            or not ROOF_MARGIN <= margin <= .30 or data.get("verified_walking") is not True):
        raise ValueError("无效的整机动态外形标定，禁止启用低净空规划")
    required = math.ceil((max(top, .50+above)+margin)*1000-1e-8)/1000
    if required > PREFERRED_HEIGHT:
        raise ValueError("整机所需净空超过当前保护范围，需重新核实机载防碰撞模型")
    return Envelope(required, required-.50, "measured")


def _cached_build(points, minimum):
    """Content-addressed, bounded, non-executable cache of static PCT layers."""
    with _CACHE_LOCK:
        xyz = np.ascontiguousarray(points, dtype="<f4")
        signature = hashlib.sha256(b"pct-15xf32-v1")
        signature.update(_worker().read_bytes())
        signature.update(f"{RES}/{minimum}/{PLAN_HALF_WIDTH}".encode())
        signature.update(xyz)
        key = signature.hexdigest()
        directory = Path(os.environ.get("XDG_CACHE_HOME") or Path.home()/".cache")/"m20-pct"/"maps"
        dest = directory/(key+".pct")
        try:
            size = dest.stat().st_size - 64
            if 0 < size <= 120_000_000 and size % 60 == 0:
                with dest.open("rb") as f:
                    header = f.read(64)
                    raw = f.read(size)
                if (len(raw) == size and header[:32] == signature.digest()
                        and header[32:] == hashlib.sha256(raw).digest()):
                    return raw, True
        except OSError:
            pass
        raw = _run("build-v7", len(xyz), minimum, PLAN_HALF_WIDTH, data=xyz.tobytes())
        if raw:
            try:
                directory.mkdir(mode=0o700, parents=True, exist_ok=True)
                with tempfile.TemporaryDirectory(dir=directory) as temp:
                    stage = Path(temp)/"layers"
                    with stage.open("wb") as f:
                        f.write(signature.digest()+hashlib.sha256(raw).digest())
                        f.write(raw)
                    os.replace(stage, dest)
            except OSError as exc:
                logging.warning("PCT disk cache unavailable, using RAM: %s", exc)
        return raw, False


def _worker():
    here = Path(__file__).resolve().parent
    candidates = [here / "m20_pct"]
    if str(here).startswith("/ws/SCAN-Planner-Ros2/"):
        candidates.append(here.parents[3] / "build/scan_planner/m20_pct")
    if Path(sys.argv[0]).name in ("map_route_editor.py", "twist_to_nav_cmd_bridge.py"):
        candidates.insert(0, Path(sys.argv[0]).absolute().parent / "m20_pct")
    for exe in candidates:
        if exe.is_file() and os.access(exe, os.X_OK):
            return exe
    # Desktop runs directly from the checkout. Installed ROS packages use CMake.
    src = here.parent / "pct"
    if not (src / "worker.cpp").is_file():
        raise ValueError("缺少 m20_pct，请重新编译并安装 scan_planner")
    key = hashlib.sha256(platform.machine().encode())
    for path in sorted(src.rglob("*")):
        if path.suffix in (".h", ".cc", ".cpp"):
            key.update(path.read_bytes())
    directory = Path.home() / ".cache" / "m20-pct" / key.hexdigest()[:16]
    directory.mkdir(parents=True, exist_ok=True)
    exe = directory / "m20_pct"
    if not exe.exists():
        with tempfile.TemporaryDirectory(dir=directory) as work:
            binary = Path(work) / "m20_pct"
            try:
                subprocess.run(["g++", "-std=c++17", "-O3", "-DNDEBUG", "-I.",
                                "-isystem", "/usr/include/eigen3", "worker.cpp",
                                "a_star/a_star_search.cc", "-o", str(binary)],
                               cwd=src, timeout=100, check=True)
            except (OSError, subprocess.SubprocessError) as exc:
                raise ValueError("PCT 编译失败，请在 WSL 安装 g++ 和 libeigen3-dev") from exc
            os.replace(binary, exe)
    return exe


def _run(*args, data):
    # Only one peak memory allocation at a time, also on the RK3588.
    with _WORKER_LOCK:
        try:
            p = subprocess.run([str(_worker()), *map(str, args)], input=data,
                               capture_output=True, timeout=30)
        except subprocess.TimeoutExpired as exc:
            raise ValueError("PCT 搜索超时，请缩小地图范围") from exc
    if p.returncode:
        raise ValueError("PCT 计算失败 " + p.stderr.decode(errors="replace")[:160])
    return p.stdout


def _reference(raw):
    """Keep the original raw profile for validation, using identical XY for both."""
    p = raw.copy()
    if len(p) > 2:
        for col in (2, 3):
            p[1:-1, col] = np.convolve(np.pad(raw[:, col], 2, mode="edge"),
                                         [.1, .2, .4, .2, .1], "valid")[1:-1]
    keep = [0]
    while keep[-1] < len(p)-1:
        i = keep[-1]
        for j in range(min(i+6, len(p)-1), i, -1):
            d = p[j,:3]-p[i,:3]
            # Avoid leaving a tiny last leg pointing away from the corridor.
            if j > i+1 and len(p)-3 <= j < len(p)-1:
                continue
            if j == i+1:
                break
            length2 = d[:2] @ d[:2]
            if not .01 <= length2 <= .76**2:
                continue
            t = (p[i:j+1, :2]-p[i, :2]) @ d[:2] / length2
            # Remove only redundant near-collinear cells (under half a cell).
            err = raw[i:j+1,:3] - (p[i,:3]+t[:, None]*d)
            if (np.all(np.diff(t) > 0.) and np.max(np.linalg.norm(err[:, :2], axis=1)) <= .057
                    and np.max(np.abs(err[:, 2])) <= .105):
                break
        keep.append(j)
    legs = p[keep].round(5)
    return legs[:, :3].tolist(), legs[:, [0,1,3]].tolist()


class Tomogram:
    def __init__(self, points, track=None, height=.50, envelope=UNCALIBRATED):
        if not len(points):
            raise ValueError("请先加载点云地图")
        self.raw, self.cache_hit = _cached_build(points, envelope.minimum)
        self.cells = np.frombuffer(self.raw, dtype="f").reshape(-1, 15)
        self.patch = self.cells[:,8]
        self.floor_z = self.cells[:,9]
        if not len(self.cells):
            raise ValueError("点云中没有满足支撑和机身净空条件的表面")
        self.xyz = self.cells[:, :3].copy()
        self.xyz[:, :2] *= RES
        # Worker order is (row, column, layer). Index all measured heights,
        # including overlapping floors, once for batched route cross sections.
        self.row_y = np.ascontiguousarray(self.cells[:, 1], dtype=np.float64)
        self.columns = (self.cells[:, 1].astype(np.int64) << 20) + self.cells[:, 0].astype(np.int64)
        # Visibility is independent of search. A ceiling can also have an open
        # interval above it. Prefer surfaces connected to observed body poses.
        labels = self.cells[:, 4].astype(int)
        marked = np.zeros(len(labels), bool)
        seeds = track if track is not None else np.array([[0., 0., 0.]])
        for x, y, z in seeds[::max(1, len(seeds)//2000)]:
            ids, d = self._near(x, y, .60)
            dz = np.abs(self.xyz[ids, 2] - (z-height))
            if len(ids) and np.min(dz) < .31:
                marked[labels[ids[dz < .31]]] = True
        if track is None and not marked.any():
            # Unreferenced scans and synthetic maps may start at ground Z=0.
            ids, _ = self._near(0., 0., .60)
            marked[labels[ids[np.abs(self.xyz[ids, 2]) < .31]]] = True
        self.preferred = marked[labels] & (np.bincount(labels)[labels] >= 12)
        if not self.preferred.any():
            self.preferred[:] = True

    def terrain_profile(self, samples):
        """Measured cross sections, independent of fitted trajectory heights."""
        tangent = np.gradient(samples[:, :2], axis=0)
        normal = np.stack([-tangent[:, 1], tangent[:, 0]], axis=1)
        normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-6)
        xy = samples[:, None, :2] + normal[:, None, :] * (RES*np.arange(-2,3))[None,:,None]
        x, y = np.moveaxis(np.rint(xy/RES).astype(np.int64), 2, 0)
        keys = (y << 20) + x
        # A diagonal sample can round to the previous cell. Count it only once.
        unique = np.ones(keys.shape, bool)
        unique[:, 1:] = np.diff(keys, axis=1) != 0
        first = np.searchsorted(self.columns, keys)
        end = np.searchsorted(self.columns, keys, side="right")
        result = np.full(keys.shape, np.inf)
        # A short bridge between levels must never borrow the other deck.
        for k in range(int(np.max(end-first))):
            i, j = np.nonzero(unique & (first+k < end))
            rows = first[i,j]+k
            h = self.cells[rows, 2]
            use = np.abs(h-samples[i,2]) <= .20
            # A correction of at least 6.5 cm down is only produced for a
            # confirmed second band. Keep all other step measurements raw.
            ref = self.cells[rows, 5]
            h = np.where(h-ref >= .065-1e-6, ref, h)
            result[i[use], j[use]] = h[use]
        # Demand a quorum across the body. Missing cells remain unknown.
        count = np.isfinite(result).sum(axis=1)
        result.sort(axis=1)
        rows = np.arange(len(samples))
        median = .5*(result[rows, count//2] + result[rows, np.maximum(0,count-1)//2])
        return np.where(count >= 3, median, np.nan)

    def _near(self, x, y, radius):
        if not math.isfinite(x) or not math.isfinite(y) or max(abs(x), abs(y)) > 10000:
            raise ValueError("选点坐标无效")
        # The worker writes rows in ascending Y. Avoid a map scan per sample.
        lo, hi = self.row_y.searchsorted([(y-radius)/RES, (y+radius)/RES])
        v = self.xyz[lo:hi, :2] - [x, y]
        d = np.hypot(v[:, 0], v[:, 1])
        ok = d < radius
        return np.flatnonzero(ok)+lo, d[ok]

    def surfaces(self, x, y, surveyed=False):
        ids, dist = self._near(x, y, PLAN_HALF_WIDTH)
        result = []
        for i in ids[np.argsort(dist)]:
            if surveyed and not self.preferred[i]:
                continue
            z = self.xyz[i, 2]
            if not any(abs(z-other[2]) < .43 for other in result):
                result.append(self.xyz[i].astype(float).round(5).tolist())
        return sorted(result, key=lambda p: p[2])

    def _endpoint(self, point, index):
        if not isinstance(point, (list, tuple)) or len(point) not in (2, 3):
            raise ValueError("请按顺序提供 XY 或 XYZ 路径点")
        x, y = map(float, point[:2])
        if len(point) == 2:
            options = self.surfaces(x, y)
            if len(options) > 1:
                raise ValueError(f"点 {index} 上下重叠，请指定实际目标表面")
            if not options:
                raise ValueError(f"点 {index} 附近缺少可通行表面")
            z = options[0][2]
        else:
            z = float(point[2])
        ids, dist = self._near(x, y, PLAN_HALF_WIDTH)
        dz = np.abs(self.xyz[ids, 2]-z)
        ok = dz <= .32
        if not ok.any():
            raise ValueError(f"点 {index} 附近没有匹配高度的可通行表面，请在通道内选点")
        return ids[ok][np.argmin(dist[ok]+dz[ok])]

    def plan(self, points):
        return self.profiles(points)[1]

    def single_field(self, *, balance=False, preference="balanced"):
        """Static planning field. Keep observed Z and component ids unchanged."""
        field = self.cells.copy()
        level = self.patch>0
        field[:,3] = self.cells[:,11]
        field[level,5] = self.floor_z[level]
        field[:,7] = level
        if balance:
            # The worker adds .085 * cost to EVERY one-cell move. A
            # run of cost 10 would otherwise justify an 85% detour.
            # In open space cap that incentive at ~11% for cost 10.
            # Invert worker.cpp's inflation ramp (40 at PLAN_HALF_WIDTH,
            # 0 at .65 m). Restore full weight over the last cell before
            # the guard. Other high costs get the same protection.
            cost = field[:,3]
            metres_per_unit = (.65-PLAN_HALF_WIDTH)/40.
            margin = .65 - cost*metres_per_unit - GUARD_HALF_WIDTH
            cost *= np.clip(1.-margin/RES, 1./8., 1.)
        if preference == "wide":
            # Only distance sets the corridor preference. One grid cell
            # beyond the guard gets 1/4 cost, two cells get no extra cost.
            d = self.cells[:,13]
            wall = 40*(.65-GUARD_HALF_WIDTH)/(.65-PLAN_HALF_WIDTH)
            soft = np.clip(1+(GUARD_HALF_WIDTH-d)/(2*RES),0.,1.)
            field[:,3] = np.maximum(field[:,3],wall*soft**2)
        elif preference == "compact":
            # Offline ablation: end soft inflation at the guard. Keep the
            # same occupied volume, measured support and terrain penalties.
            width = max(1.e-6,GUARD_HALF_WIDTH-PLAN_HALF_WIDTH)
            soft = 40*np.clip((GUARD_HALF_WIDTH-self.cells[:,13])/width,0.,1.)
            field[:,3] = np.maximum(np.minimum(self.cells[:,14],field[:,3]),soft)
        elif preference != "balanced":
            raise ValueError("不支持的净距策略")
        return field

    def profiles(self, points, *, field=None, diagnostics=None):
        if not isinstance(points, (list, tuple)) or not 2 <= len(points) <= 128:
            raise ValueError("请选择 2 至 128 个点")
        ids = [self._endpoint(p, i) for i, p in enumerate(points, 1)]
        if any(a == b for a, b in zip(ids, ids[1:])):
            raise ValueError("相邻选点落在同一个栅格")
        for j, (a, b) in enumerate(zip(ids, ids[1:]), 1):
            if self.cells[a, 4] != self.cells[b, 4]:
                z = self.xyz[self.cells[:, 4] == self.cells[a, 4], 2]
                raise ValueError(f"点 {j} → {j+1} 之间没有连续可通行表面。"
                                 f"点 {j} 所在连通区域的地面高度为 {z.min():.2f} 至 {z.max():.2f} m。"
                                 "请检查断口附近的机身净空与踏面支撑。")
        return self._search(points,ids,field,directed=field is not None,diagnostics=diagnostics)

    def _search(self, points, ids, field=None, *, directed=False, diagnostics=None):
        graph = self.raw if field is None else field.tobytes()
        operation = "directed-v2" if directed else ("search-v6" if field is None else "refine-v4")
        turn = [2*PLAN_HALF_WIDTH] if directed else []
        lines = iter(_run(operation, len(self.cells), len(ids), *turn,
                          data=graph + np.asarray(ids, dtype=np.uint32).tobytes()).splitlines())
        measured, result = [], []
        for j in range(1, len(ids)):
            header = next(lines)
            if header.startswith(b"BLOCKED"):
                raise ValueError(f"点 {j} → {j+1} 之间没有连续可通行表面，请核对净空、踏面和点云断口")
            raw = np.array([list(map(float, next(lines).split())) for _ in range(int(header))])
            if diagnostics is not None:
                steps = np.diff(raw[:,:2],axis=0)
                diagnostics["grid_turns"] += int(np.any(np.diff(steps,axis=0)!=0,axis=1).sum())
                diagnostics["grid_xy_m"] += float(np.linalg.norm(steps,axis=1).sum()*RES)
                if directed:
                    x,y=raw[:,:2].astype(np.int64).T
                    keys=(y<<20)+x
                    lo=np.searchsorted(self.columns,keys)
                    hi=np.searchsorted(self.columns,keys,side="right")
                    for k in range(int(np.max(hi-lo))):
                        match=np.flatnonzero(lo+k<hi)
                        idx=lo[match]+k
                        idx=idx[np.abs(self.cells[idx,2]-raw[match,2])<.01]
                        diagnostics["bump_cells"] += int(np.count_nonzero(self.cells[idx,12]))
                        diagnostics["relieved_cells"] += int(np.count_nonzero(
                            self.cells[idx,3]-field[idx,3]>.01))
            raw[:, :2] *= RES
            for row, query in [(0, points[j-1]), (-1, points[j])]:
                if math.dist(raw[row, :2], query[:2]) <= .09:
                    raw[row, :2] = query[:2]
            original, leg = _reference(raw)
            measured.extend(original[int(j > 1):])
            result.extend(leg[int(j > 1):])
            if len(result) > 4096:
                raise ValueError("路线过长，请分段规划")
        return measured, result

    def route_planes(self, path, body_height):
        """Infer horizontal runs from one search, without mutating the map.

        Resample by distance, not A* node count. Each pass measures the
        immutable observations again, never the output of its own fit.
        """
        p = np.asarray(path, dtype=float)
        s = np.r_[0.,np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1).cumsum()]
        if s[-1] < 1.5:
            return None, []
        u = np.linspace(0.,s[-1],1+math.ceil(s[-1]/RES))
        samples = np.stack([np.interp(u,s,v) for v in p.T],axis=1)
        component = self.cells[self._endpoint(p[0].tolist(),1),4]
        # Sample a disc around the coarse route. An overpass at the same
        # XY has to match both the component and the local height.
        x,y = np.rint(samples[:,:2]/RES).astype(np.int64).T
        def neighbours(radius):
            offsets = np.array([(dy<<20)+dx for dx in range(-radius,radius+1)
                                for dy in range(-radius,radius+1) if dx*dx+dy*dy<=radius*radius])
            for start in range(0,len(u),512):
                sl = slice(start,start+512)
                keys = ((y[sl]<<20)+x[sl])[:,None]+offsets
                index = np.searchsorted(self.columns,keys)
                stop = np.searchsorted(self.columns,keys,side="right")
                for k in range(int(np.max(stop-index))):
                    i,j = np.nonzero(index+k < stop)
                    idx = index[i,j]+k
                    i += start
                    valid = ((self.cells[idx,4]==component) & (self.cells[idx,7]>0)
                             & (abs(self.cells[idx,5]-samples[i,2])<=.16))
                    yield i[valid], j[valid], idx[valid]

        # Vote on static patches at each station. A single anomalous
        # return must not invalidate metres of otherwise continuous floor.
        h = np.full((len(u),13),np.nan)  # 13 cell centres within radius 2
        patch = np.zeros(h.shape,dtype=np.int32)
        rows = np.full(h.shape,-1,dtype=np.int32)
        for i,j,idx in neighbours(2):
            h[i,j] = self.cells[idx,5]
            patch[i,j] = self.patch[idx]
            rows[i,j] = idx
        known = np.isfinite(h).sum(axis=1)>=3
        if not known.any():
            return None, []
        z = np.interp(u,u[known],np.nanmedian(h[known],axis=1))
        # A ramp can be too shallow to trigger stair gait. Keep its trend
        # as well as every previously detected riser and the entry/exit.
        # Use a full window even at a tap. A single sample at either end
        # of a shortened window used to split an entire flat approach.
        width = min(16,len(u)-1)
        starts = np.clip(np.arange(len(u))-width//2,0,len(u)-1-width)
        windows = np.lib.stride_tricks.sliding_window_view(z,width+1)
        sep = (width+1)//2
        grade = np.median(windows[:,sep:]-windows[:,:-sep],axis=1)/u[sep]
        level = known & (abs(grade[starts])<=.025)
        for zone in gait_zones(path,body_height,self):
            level &= (u<zone["start_m"]-.45) | (u>zone["end_m"]+.45)
        # Strict majority among the measured neighbours, with a quorum.
        # A candidate is found by the median of the sorted nonzero votes.
        sorted_votes = np.sort(patch,axis=1)
        count = (patch>0).sum(axis=1)
        labels = sorted_votes[np.arange(len(u)),-1-count//2]
        votes = (patch==labels[:,None]).sum(axis=1)
        labels[~level | (votes<3) | (2*votes<=np.isfinite(h).sum(axis=1))] = 0
        limits = np.r_[0,1+np.flatnonzero(np.diff(labels)),len(u)]
        target = np.zeros(len(u),dtype=np.int32)
        planes = []
        for first,end in zip(limits,limits[1:]):
            key = labels[first]
            if not key or u[end-1]-u[first]<1.5:
                continue
            # Reuse the same horizontal plane for every route on this patch.
            floor = float(self.floor_z[rows[first,np.argmax(patch[first]==key)]])
            target[first:end] = key
            planes.append(dict(start_m=round(float(u[first]),2), end_m=round(float(u[end-1]),2),
                               patch=int(key),ground_z=round(floor,4), body_z=round(floor+body_height,4)))
        if not planes:
            return None, []
        # Each cell inherits only its closest station. In particular a
        # neighbouring landing cannot overwrite the base of a flight.
        owner = np.full(len(self.cells),-1,dtype=int)
        best = np.full(len(self.cells),np.inf)
        for i,j,idx in neighbours(7):
            d2 = np.sum((self.xyz[idx,:2]-samples[i,:2])**2,axis=1)
            np.minimum.at(best,idx,d2)
            keep = d2==best[idx]
            owner[idx[keep]] = i[keep]
        valid = (owner>=0) & (self.patch>0) & (target[owner]==self.patch)
        if not valid.any():
            return None, []
        field = self.cells.copy()
        field[valid,5] = self.floor_z[valid]
        field[valid,3] = self.cells[valid,6]
        # Only the request-local copy uses column 7 as the plane mask.
        # The static map keeps its measured/inferred flag unchanged.
        field[:,7] = valid
        return field,planes

    def project_planes(self, path, field):
        """Return candidate XY with plane Z only near confirmed patch cells."""
        component = self.cells[self._endpoint(list(path[0]),1),4]
        result = []
        for x,y,z in path:
            ids, dist = self._near(x,y,RES*1.1)
            ok = ((field[ids,7]>0) & (field[ids,4]==component) &
                  (np.abs(field[ids,5]-z)<=RES/2))
            if ok.any():
                idx = ids[ok][np.argmin(dist[ok])]
                z = round(float(field[idx,5]),5)
            result.append([x,y,z])
        return result

    def level_reference(self, path, nearby):
        """Extend a dominant static level only over a measured continuous band.

        The top return used for slicing can jump between bands even on a
        flat floor. Inspect the points before that reduction, one vote per
        XY column. No search feedback, new supports or changes to the map.
        The caller must recheck the entire proposed path and its guard.
        """
        route = np.asarray(path, dtype=float)
        heights, counts = np.unique(route[:, 2], return_counts=True)
        if len(heights) == 1 or counts.max()*2 <= len(route):
            return None
        level = float(heights[counts.argmax()])
        if np.max(np.abs(route[:, 2]-level)) > RES:
            return None
        # An optimizer plateau by itself is not proof of a horizontal floor.
        start = self._endpoint(list(path[0]), 1)
        anchors = ((self.patch > 0) & (self.cells[:, 4] == self.cells[start, 4]) &
                   (np.abs(self.floor_z-level) < 1.e-5))
        if not anchors.any():
            return None
        s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(route[:, :2], axis=0), axis=1))]
        stations = np.linspace(0., s[-1], 1+math.ceil(s[-1]/RES))
        xx, yy = (np.interp(stations, s, v) for v in route[:, :2].T)
        anchored = 0
        radius = 2*RES
        for x, y in zip(xx, yy):
            ids, _ = self._near(x, y, RES*1.1)
            anchored += int(anchors[ids].any())
            points = nearby(x, y, radius)
            dx, dy, dz = (points - [x, y, level]).T
            d2 = dx*dx + dy*dy
            use = (d2 <= radius**2) & (np.abs(dz) <= .15)
            agree = np.abs(dz[use]) <= .025
            # No extrapolation over a missing strip or a raised tread.
            if not np.any(agree & (d2[use] <= RES**2)):
                return None
            i, j = np.rint(points[use, :2]/RES).astype(np.int64).T
            keys = (j << 20) + i
            support = len(np.unique(keys[agree]))
            if support < 6 or 2*support <= len(np.unique(keys)):
                return None
        if 2*anchored <= len(stations):
            return None
        return [[x, y, level] for x, y, _ in path]

    def support_offsets(self, x, y, z):
        """Height interval relative to the planned surface at each XY.

        A horizontal reference must not lift the lower edge of the body
        test above a low obstacle, or lower its top below an overhang.
        """
        keys = (np.rint(y/RES).astype(np.int64)<<20)+np.rint(x/RES).astype(np.int64)
        start = np.searchsorted(self.columns,keys)
        end = np.searchsorted(self.columns,keys,side="right")
        low, high = np.zeros_like(z),np.zeros_like(z)
        for k in range(int(np.max(end-start,initial=0))):
            rows = np.flatnonzero(start+k<end)
            idx = start[rows]+k
            keep = (self.patch[idx]>0) & (np.abs(self.xyz[idx,2]-z[rows])<=.16)
            rows,idx = rows[keep],idx[keep]
            low[rows] = np.minimum(0.,np.minimum(self.cells[idx,5],self.xyz[idx,2])-z[rows])
            high[rows] = np.maximum(0.,np.maximum(self.cells[idx,5],self.xyz[idx,2])-z[rows])
        return low,high

    def replan(self, points, field):
        ids = [self._endpoint(p,i) for i,p in enumerate(points,1)]
        return self._search(points,ids,field)

    def supported(self, path):
        """Also check imported paths, including shortcuts across missing treads."""
        # The same 10 cm stations as the scalar check. Probe the PCT columns
        # in batches; each column can contain multiple overlapping floors.
        if len(path)<2:
            return ""
        segments = [np.linspace(a,b,1+math.ceil(math.dist(a,b)/.10))
                    for a,b in zip(path,path[1:])]
        ends = np.cumsum([len(v) for v in segments])
        samples = np.concatenate(segments)
        if not np.isfinite(samples).all() or np.any(abs(samples[:,:2])>10000):
            raise ValueError("选点坐标无效")
        radius = .135
        r = math.ceil(radius/RES)
        offsets = np.arange(-r,r+1,dtype=np.int64)
        common = None
        for base in range(0,len(samples),512):
            part=samples[base:base+512]
            x,y=np.rint(part[:,:2]/RES).astype(np.int64).T
            # One inclusive X interval for each candidate Y row. The
            # original open radial test below discards rectangle corners.
            keys=((y[:,None]+offsets)<<20)+x[:,None]
            lo=self.columns.searchsorted(keys-r).ravel()
            count=self.columns.searchsorted(keys+r,side="right").ravel()-lo
            group=np.repeat(np.arange(len(lo)),count)
            ids=lo[group]+np.arange(len(group))-np.repeat(count.cumsum()-count,count)
            idx=group//len(offsets)
            delta=self.xyz[ids]-part[idx]
            keep=(np.hypot(delta[:,0],delta[:,1])<radius)&(np.abs(delta[:,2])<=.16)
            stations=idx[keep]
            labels=self.cells[ids[keep],4]
            # A component must cover every sample, not just each pair.
            if common is None:
                common=np.unique(labels[stations==0])
            longest=0
            retain=[]
            for label in common:
                seen=np.zeros(len(part)+1,dtype=bool)
                seen[stations[labels==label]]=True
                prefix=int(np.argmin(seen))
                if prefix==len(part):
                    retain.append(label)
                longest=max(longest,prefix)
            if not retain:
                k=int(ends.searchsorted(base+longest,side="right"))+1
                px,py=part[longest,:2]
                return f"段 {k} 在 ({px:.2f}, {py:.2f}) 附近缺少连续可通行表面"
            common=retain
        return ""


def _terrain_edges(height, xy):
    """A high step needs two supported rows on both sides, never one isolated spike."""
    edges = np.zeros(len(height), dtype=float)
    if len(height) >= 4:
        # Stations are 10 cm apart but cells are 12 cm. A single noisy
        # row can be visited twice. Look up the nearest distinct row
        # on each side instead of counting the same observation twice.
        changed = np.any(np.diff(np.rint(xy/RES),axis=0)!=0,axis=1)
        rows = np.arange(len(height))
        prev = np.maximum.accumulate(np.where(np.r_[True,changed],rows-1,-1))
        nxt = np.minimum.accumulate(np.where(np.r_[changed,True],rows+1,len(rows))[::-1])[::-1]
        padded = np.r_[height,np.nan]
        a,b = padded[prev[1:-2]],height[1:-2]
        c,d = height[2:-1],padded[nxt[2:-1]]
        # Compare disjoint 20 cm strips. Require the gap between both strips,
        # so even an isolated extreme observation cannot raise the score.
        up = np.minimum(c,d) - np.maximum(a,b)
        down = np.minimum(a,b) - np.maximum(c,d)
        edges[2:-1] = np.where(up >= .085, up, np.where(down >= .085, -down, 0.))
    # Reject an isolated moderate discontinuity. Keep a full-height riser
    # or multiple supported changes. A smooth bump can have no sharp edge,
    # so also test for opposite sustained excursions within one body length.
    if len(height) >= 11:
        strips = np.stack((height[:-1],padded[nxt[:-1]]),axis=1)
        h0, hm, h1 = strips[:-9], strips[4:-5], strips[9:]
        high = hm.min(axis=1)-np.maximum(h0.max(axis=1), h1.max(axis=1))
        low = np.minimum(h0.min(axis=1), h1.min(axis=1))-hm.max(axis=1)
        for mask, sign in ((high >= .14, 1.), (low >= .14, -1.)):
            k = np.flatnonzero(mask)
            edges[k+3], edges[k+7] = sign*.14, -sign*.14
    ix = np.flatnonzero(edges)
    gaps = np.diff(np.r_[-100, ix, len(height)+100])
    single = (gaps[:-1] > 18) & (gaps[1:] > 18)
    edges[ix[single & (np.abs(edges[ix]) < .13)]] = 0.
    return edges


def _major_grades(u, z, rise):
    """Union of minimal intervals changing >50 cm in <=10 horizontal metres.

    Looking forward is for classification only. Mark the contributing slope,
    not the flat approach. Test all intermediate crests, not just z(s+10).
    """
    delta = np.zeros(len(u)+1, dtype=int)
    # Process only the shortest qualifying interval ending at each station.
    # A later start dominates earlier flat or noisy points before the grade.
    latest = np.full(len(u), -1, dtype=int)
    for i in range(1, min(len(u), 101)):
        match = (np.abs(z[i:]-z[:-i]) > .50+1e-6) & (latest[i:] == -1)
        end = np.flatnonzero(match)+i
        latest[end] = end-i
    # Include exactly 10 m even when the arc-length grid spacing is <10 cm.
    far = np.searchsorted(u, u-10.-1e-8)
    missed = (latest < 0) & (np.abs(z-np.interp(u-10., u, z)) > .50+1e-6)
    latest[missed] = far[missed]
    end = np.flatnonzero(latest > np.maximum.accumulate(np.r_[-1, latest[:-1]]))
    np.add.at(delta, latest[end], 1)
    delta[end+1] -= 1
    return (np.cumsum(delta[:-1]) > 0) & (np.abs(rise) >= .045-1e-6)


def gait_zones(path, body_height, terrain=None):
    """Detect grades and large steps, including bumps with zero net rise."""
    if len(path) < 2:
        return []
    p = np.asarray(path, dtype=float)
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1))]
    if not np.isfinite(p).all() or np.any(np.diff(s) < .001):
        raise ValueError("路线含无效点或垂直跳变")
    if s[-1] > 2000:
        raise ValueError("路线超过 2 km，请分段规划")
    u = np.linspace(0., s[-1], max(2, math.ceil(s[-1]/.1)+1))
    samples = np.stack([np.interp(u, s, col) for col in p.T], axis=1)
    z = np.median(np.lib.stride_tricks.sliding_window_view(
        np.pad(samples[:, 2], 1, mode="edge"), 3), axis=1)
    rise = np.interp(u+.45, u, z)-np.interp(u-.45, u, z)
    if np.max(np.abs(rise)) > .63:
        raise ValueError("局部连续坡度过大，禁止执行")
    # A low obstacle or alternating treads can be invisible in net elevation.
    # Only use cross-section evidence for this exception, never route noise.
    edges = (np.zeros_like(z) if terrain is None else
             _terrain_edges(terrain.terrain_profile(samples),samples[:,:2]))
    major = _major_grades(u, z, rise)
    active = np.flatnonzero(major | (edges != 0.))
    zones = []
    # Short flat gaps are shorter than the body and the approach margins.
    # Keep stair gait through these instead of cycling at each step.
    gaps = np.diff(u[active])
    # Distinguish two flights separated by a landing. Their approach/exit
    # margins may still overlap so this need not cause a gait change.
    split = (gaps > 1.8) | ((gaps > .85) & major[active[:-1]] & major[active[1:]])
    for group in np.split(active, np.flatnonzero(split)+1):
        if not len(group):
            continue
        span = samples[max(0, group[0]-4):group[-1]+5]
        steps = edges[group]
        low = span.min(axis=0) - [.24, .24, .13]
        high = span.max(axis=0) + [.24, .24, body_height+.13]
        if steps.min() < 0 < steps.max():
            kind, label = "rough", "连续起伏"
        elif np.any(steps):
            kind, label = "steps", "台阶"
        else:
            kind, label = "grade", "连续升降"
        zone = {"id": f"pct_{len(zones)+1}", "name": f"{label} {len(zones)+1}",
                "kind": kind, "start_m": round(float(u[group[0]]),2),
                "end_m": round(float(u[group[-1]]),2),
                "centerline": span.round(4).tolist(), "body_height": body_height}
        for i, key in enumerate("xyz"):
            zone[key+"_min"] = round(float(low[i]), 3)
            zone[key+"_max"] = round(float(high[i]), 3)
        zones.append(zone)
    if len(zones) > 64:
        raise ValueError("梯段过多，请分段规划")
    return zones


def cruise_limits(values):
    """Forward cruise caps in m/s. The second applies only to a verified ascent."""
    if values is None:
        return None
    if (not isinstance(values, (list, tuple)) or len(values) != 2 or
            any(type(v) not in (float, int) for v in values) or
            not (.15 <= values[0] <= .55 and .15 <= values[1] <= .40)):
        raise ValueError("速度超出范围，平地 0.15–0.55，直梯上行 0.15–0.40 m/s")
    return tuple(map(float, values))


def profile_id(path, zones, body_height, speeds=None):
    """Compare the bridge's independently computed gait profile before publishing."""
    points = np.asarray(path, dtype="<f8")
    if points.ndim != 2 or points.shape[1] != 3 or not 2 <= len(points) <= 4096:
        raise ValueError("PCT 路线点数无效")
    digest = hashlib.sha256(points.tobytes())
    digest.update(json.dumps(machine_envelope()).encode())
    digest.update(json.dumps([PLAN_HALF_WIDTH, GUARD_HALF_WIDTH]).encode())
    digest.update(json.dumps([zones, body_height], sort_keys=True).encode())
    if speeds is not None:
        digest.update(json.dumps(cruise_limits(speeds)).encode())
    return digest.hexdigest()
