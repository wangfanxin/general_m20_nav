"""Measured floor outlines for display only. No control or planning imports."""
import hashlib
import json
import math
from pathlib import Path

import numpy as np


def read_track(path):
    """Never associate poses with a PCD by filename alone."""
    if not path:
        return None
    pcd = Path(path)
    try:
        meta = json.loads(pcd.with_suffix('.bievr.json').read_text())
        track = np.asarray(meta['xyz'], dtype=float)
        if (track.ndim != 2 or track.shape[1] != 3 or not 3 <= len(track) <= 100000
                or not np.isfinite(track).all() or np.linalg.norm(track[0]) > .01):
            return None
        digest = hashlib.sha256()
        with pcd.open('rb') as src:
            for block in iter(lambda: src.read(1 << 20), b''):
                digest.update(block)
        if digest.hexdigest() == meta['sha256']:
            return track
    except (OSError, ValueError, TypeError, KeyError, OverflowError):
        pass
    return None


def relative_cloud(points, poses):
    """Estimate local ground under the recording, retaining world XY.

    Only for a single 2D overview. Reject overlapping storeys. Never turn
    trajectory samples into observed ground or change the planning cloud.
    """
    pts = points[np.isfinite(points).all(axis=1), :3]
    if len(pts) < 30:
        return None
    # Work on 20 cm bins, with original returns for plane fitting and display.
    cells, index = np.unique(np.floor(pts[:, :2]/.20).astype(np.int64),
                             axis=0, return_inverse=True)
    index = index.ravel()
    centers = (cells+.5)*.20
    # Decimate spinning / stationary samples.
    _, keep = np.unique(np.floor(poses/.35), axis=0, return_index=True)
    ref = poses[np.sort(keep)]
    if len(ref) > 4000:
        return None
    near = np.empty(len(centers), dtype=int)
    for offset in range(0, len(centers), 512):
        c = centers[offset:offset+512]
        d = (c[:, 0, None]-ref[:, 0])**2 + (c[:, 1, None]-ref[:, 1])**2
        near[offset:offset+len(c)] = np.argmin(d, axis=1)
    # Candidate floor returns within 0.95 m of each reference. Sorting on
    # the longer axis makes this cheap even in long corridors.
    axis = np.ptp(ref[:, :2], axis=0).argmax()
    ordered = pts[pts[:, axis].argsort()]
    planes = np.full((len(ref), 3), np.nan)
    for i, p in enumerate(ref):
        if np.any(((ref[:, 0]-p[0])**2+(ref[:, 1]-p[1])**2 < .75**2)
                  & (np.abs(ref[:, 2]-p[2]) > 1.2)):
            return None
        lo, hi = np.searchsorted(ordered[:, axis], p[axis]+np.array([-1., 1.]))
        q = ordered[lo:hi]-p
        q = q[(q[:, 0]**2+q[:, 1]**2 < .95**2) & (q[:, 2] > -.90) & (q[:, 2] < -.22)]
        if len(q) < 15:
            continue
        a = np.column_stack((q[:, :2], np.ones(len(q))))
        beta, _, rank, _ = np.linalg.lstsq(a, q[:, 2], rcond=None)
        ok = np.abs(a @ beta-q[:, 2]) < .105
        if rank < 3 or ok.sum() < max(12, len(q)*.5):
            continue
        beta, _, rank, _ = np.linalg.lstsq(a[ok], q[ok, 2], rcond=None)
        if rank == 3 and np.linalg.norm(beta[:2]) < .5 and -.80 < beta[2] < -.28:
            planes[i] = beta
    valid = np.isfinite(planes[:, 2])
    if valid.mean() < .6:
        return None
    j = near[index]
    dx, dy = (pts[:, :2]-ref[j, :2]).T
    ground = ref[j, 2]+planes[j, 2]+planes[j, 0]*dx+planes[j, 1]*dy
    keep = valid[j] & (dx**2+dy**2 < 5.**2)
    relative = pts[keep].copy()
    relative[:, 2] -= ground[keep]
    return relative, (float(planes[0, 2]) if valid[0] else None)


def body_preview(points, plan, poses, single_level):
    local = relative_cloud(points, poses) if single_level and poses is not None else None
    if local is not None:
        p, start = local
        body = floor_preview(p, 0.)
        body.update(relative=True, start_ground=start, track=poses.tolist())
        dz = p[:, 2]
    else:
        body = dict(relative=False)
        p, dz = points, points[:, 2]-plan['z']
    # Preserve measured points and direction, including diagonal walls.
    hits = p[(np.abs(dz-.45) <= .12) & np.isfinite(p).all(axis=1), :2]
    body['hits'] = np.round(hits[::max(1, math.ceil(len(hits)/60000))].astype(float), 3).tolist()
    return body


def _dominant_angle(xy):
    # Concentrated projections in two orthogonal directions indicate parallel walls.
    if len(xy) < 80:
        return 0.
    x, y = xy[::max(1, len(xy)//8500)].T
    def score(degrees):
        c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
        total = 0.
        for u in (c*x+s*y, c*y-s*x):
            hist = np.bincount(np.floor((u-u.min())/.09).astype(int))
            total += np.dot(hist, hist)
        return total
    angles = np.arange(-45, 45, 1.)
    scores = [score(a) for a in angles]
    if max(scores) < 1.10*np.median(scores):
        return 0.
    best = angles[np.argmax(scores)]
    return math.radians(max(np.arange(best-.9, best+1., .15), key=score))


def _sum(a, n=1):
    # Box sums with zero padding. Avoid dependencies on scipy or a specific cv2 ABI.
    b = np.pad(a, ((n+1, n), (n+1, n))).cumsum(0, dtype=np.int32).cumsum(1, dtype=np.int32)
    w = n*2+1
    return b[w:, w:] - b[:-w, w:] - b[w:, :-w] + b[:-w, :-w]


def _close(a, n=1):
    return _sum(_sum(a, n) > 0, n) == (n*2+1)**2


def _components(mask, minimum, fraction=0.):
    """Filter small islands using connected row runs, not every pixel in Python."""
    changes = np.diff(np.pad(mask, ((0, 0), (1, 1))).astype(np.int8), axis=1)
    rows, starts = np.where(changes > 0)
    ends = np.where(changes < 0)[1]
    if not len(rows):
        return mask
    roots = list(range(len(rows)))
    def root(i):
        while roots[i] != i:
            roots[i] = roots[roots[i]]
            i = roots[i]
        return i
    first = 0
    for i, (y, a, b) in enumerate(zip(rows, starts, ends)):
        while first < i and (rows[first] < y-1 or (rows[first] == y-1 and ends[first] < a)):
            first += 1
        j = first
        while j < i and rows[j] == y-1 and starts[j] <= b:
            roots[root(j)] = root(i)
            j += 1
    groups = [root(i) for i in range(len(rows))]
    areas = np.bincount(groups, weights=ends-starts)
    keep = areas >= max(minimum, fraction * areas.max())
    out = np.zeros_like(mask)
    for y, a, b, k in zip(rows, starts, ends, groups):
        if keep[k]:
            out[y, a:b] = True
    return out


def _simplify(loop, tolerance):
    # Split the closed loop at distant corners before Douglas-Peucker.
    p = np.asarray(loop, float)
    mid = np.argmax(np.sum((p-p[0])**2, axis=1))
    keep = {0, int(mid)}
    stack = [(0, mid), (mid, len(p)-1)]
    while stack:
        i, j = stack.pop()
        if j <= i+1:
            continue
        dx, dy = p[j]-p[i]
        x, y = (p[i+1:j]-p[i]).T
        distances = np.abs(x*dy-y*dx)
        k = int(np.argmax(distances))
        if distances[k] > tolerance * math.hypot(dx, dy):
            k += i+1
            keep.add(k)
            stack.extend([(i,k), (k,j)])
    p = p[sorted(keep)]
    # Straighten almost horizontal/vertical edges only in the local building frame.
    for i in range(len(p)):
        dx, dy = np.abs(p[i]-p[i-1])
        if dx >= 5 and dy <= min(1.5, .12*dx):
            p[i,1] = p[i-1,1] = (p[i,1]+p[i-1,1])*.5
        elif dy >= 5 and dx <= min(1.5, .12*dy):
            p[i,0] = p[i-1,0] = (p[i,0]+p[i-1,0])*.5
    return p


def _outlines(mask, origin, cell, rot, tolerance):
    # Directed exposed edges. Traverse each closed ring, including interior holes.
    edges = {}
    for axis, delta, x0, y0, dx, dy in ((0,1,0,0,1,0), (1,-1,1,0,0,1),
                                        (0,-1,1,1,-1,0), (1,1,0,1,0,-1)):
        y, x = np.where(mask & ~np.roll(mask, delta, axis=axis))
        for i, j in zip((x+x0).tolist(), (y+y0).tolist()):
            edges.setdefault((i, j), []).append((i+dx, j+dy))
    out = []
    while edges:
        start = at = next(iter(edges))
        loop = [start]
        while True:
            steps = edges[at]
            if len(steps) > 1 and len(loop) > 1:
                u, v = loop[-2]
                turn = (at[0]-at[1]+v, at[1]+at[0]-u)
                if steps[0] == turn:
                    steps.reverse()
            nxt = steps.pop()
            if not steps:
                del edges[at]
            loop.append(nxt)
            if nxt == start:
                break
            at = nxt
        p = _simplify(loop, tolerance)
        if len(p) >= 3:
            out.append(np.round((p*cell+origin) @ rot.T, 3).tolist())
    return out


def _wall_runs(mask):
    """Fit long straight runs in the dominant frame. Keep large gaps between runs."""
    segments = []
    for vertical in (False, True):
        a = mask.T if vertical else mask
        # Accept slight lateral scatter and short gaps along the wall.
        band = a | np.roll(a, 1, axis=0) | np.roll(a, -1, axis=0)
        run = band.copy()
        for d in (1, 2):
            run |= np.roll(band, d, axis=1) & np.roll(band, -1, axis=1)
            run |= np.roll(band,-d, axis=1) & np.roll(band, 1, axis=1)
        changes = np.diff(np.pad(run, ((0,0),(1,1))).astype(np.int8), axis=1)
        rows, left = np.where(changes > 0)
        right = np.where(changes < 0)[1]
        candidates = []
        for y, x0, x1 in zip(rows, left, right):
            if x1-x0 < 8:
                continue
            score = a[y,x0:x1].sum() + .3*band[y,x0:x1].sum()
            if score > .62*(x1-x0):
                candidates.append((score,int(y),int(x0),int(x1)))
        claimed = np.zeros_like(a)
        for _, y, x0, x1 in sorted(candidates, reverse=True):
            fresh = ~claimed[y,x0:x1]
            if fresh.sum() < max(7, .45*(x1-x0)):
                continue
            x0, x1 = x0+int(fresh.argmax()), x1-int(fresh[::-1].argmax())
            claimed[y-3:y+4, x0:x1] = True
            segments.append((vertical, y+.5, x0, x1))
    rects = []
    intersections = {}
    for vertical, mid, lo, hi in segments:
        for k in range(lo-2, hi+3):
            intersections.setdefault((vertical, k), []).append(mid)
    for vertical, mid, lo, hi in segments:
        cross = [y for y in intersections.get((not vertical, int(mid)), ()) if lo-2 <= y <= hi+2]
        if not cross and hi-lo < 10:
            continue
        # Snap a small overhang only at supported perpendicular junctions.
        if cross:
            left = min(cross, key=lambda x: abs(x-lo))
            right = min(cross, key=lambda x: abs(x-hi))
            if abs(left-lo) <= 3:
                lo = left-1.
            if abs(right-hi) <= 3:
                hi = right+1.
        q = np.array([[lo,mid-1.],[hi,mid-1.],[hi,mid+1.],[lo,mid+1.]])
        rects.append(q[::-1, ::-1] if vertical else q)
    return rects


def floor_preview(points, z_floor, ceiling=2.25, zones=()):
    """2D and 3D share metric world coordinates. Empty space remains unknown."""
    z = float(z_floor)
    blank = dict(ok=True, z=z, ground=[], walls=[], objects=[], cell=.1)
    if not len(points):
        return blank
    dz = points[:, 2]-z
    p = points[(dz >= -.16) & (dz <= ceiling) & np.isfinite(points).all(axis=1)]
    if len(p) < 10:
        return blank
    dz = p[:, 2]-z
    # Bound memory use for sparse outliers in large indoor scans.
    xy = p[:, :2].astype(float)
    center = np.median(xy, axis=0)
    local = (np.abs(xy-center) <= 1000.).all(axis=1)
    xy, dz = xy[local], dz[local]
    if not len(xy):
        return blank
    yaw = _dominant_angle(xy[dz > .45])
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, -s], [s, c]])
    uv = xy @ rot
    cell = max(.10, float(np.ptp(uv, axis=0).max())/1040.)
    origin = uv.min(axis=0) - 12*cell
    x, y = np.floor((uv-origin)/cell).astype(int).T
    shape = (int(y.max()+13), int(x.max()+13))
    def mask(selected):
        m = np.zeros(shape, bool)
        m[y[selected], x[selected]] = True
        return m

    # Near-floor support is independent of clutter above the floor.
    measured = mask(dz <= .27)
    base = measured & (_sum(measured, 2) >= 7)
    # Limit visual gap closing to four grid cells.
    ground = _close(base, 2)
    ground = _sum(_sum(ground) >= 7) >= 2
    ground &= _sum(ground, 3) >= 22
    ground = _components(ground, 115 if ground.sum() > 220 else 16, .035)
    # Grazing beams produce fewer floor hits at the edges of a corridor.
    # Only grow out of a dense patch and into locally supported cells.
    fringe = _close(measured & (_sum(measured, 2) >= 4), 2)
    fringe &= _sum(fringe, 3) >= 25
    for _ in range(max(1, round(.5/cell))):
        ground |= fringe & (_sum(ground, 3) > 0)
    near = _sum(ground, max(2, round(.65/cell))) > 0
    if not ground.any():
        near[:] = True

    # A chair, a passing person or a single bright beam should not become a wall.
    bands = [mask((dz >= a) & (dz < b)) for a,b in
             ((.25,.60),(.60,.95),(.95,1.3),(1.3,1.65),(1.65,1.95),(1.95,2.26))]
    votes = sum(m.astype(np.uint8) for m in bands)
    tall = (_sum(bands[4] | bands[5]) >= 2) if ceiling >= 1.8 and (bands[4] | bands[5]).sum() >= 10 else votes >= 3
    # A wall can still be visible where the scanner did not see its foot.
    support = _sum(ground, max(2, round(1.35/cell))) > 0 if ground.any() else near
    wall_cells = (votes >= 2) & tall
    walls = wall_cells & support
    walls = _close(walls, 1)
    walls = _components(walls & (_sum(walls) >= 3), 8)
    # Overlapping flights in the stair shaft are drawn separately, never as partitions.
    inside = np.zeros_like(walls)
    for zone in zones:
        margin = min(.48, .2*(zone["x_max"]-zone["x_min"]), .2*(zone["y_max"]-zone["y_min"]))
        core = ((xy[:, 0] > zone["x_min"]+margin) & (xy[:, 0] < zone["x_max"]-margin)
                & (xy[:, 1] > zone["y_min"]+margin) & (xy[:, 1] < zone["y_max"]-margin))
        inside |= mask(core)
    outside = _sum(inside) == 0
    linear = walls & (_sum(walls, 3) < 32) & outside
    # Follow thin, multi-height returns up to another 2 m. Keep the limits on
    # gap length and corner snapping in _wall_runs, including at doorways.
    edges = _components(wall_cells & outside & (_sum(wall_cells, 3) < 28), 6)
    for _ in range(max(1, round(1./cell))):
        linear |= edges & (_sum(linear, 2) > 0)
    rects = _wall_runs(linear)
    clutter = mask((dz > .28) & (dz < 1.3)) & near & (_sum(linear, 2) == 0)
    clutter = _components(_close(clutter & (_sum(clutter) >= 4)), 12)
    def rings(m, eps):
        return _outlines(m, origin, cell, rot, eps)
    return dict(ok=True, z=z, cell=round(cell, 4), ground=rings(ground, 1.95),
                walls=[np.round((r*cell+origin) @ rot.T, 3).tolist() for r in rects],
                objects=rings(clutter, 1.5))
