# SPDX-License-Identifier: GPL-2.0-or-later
"""Shared desktop and GOS PCT solver. The editor owns the final safety checks."""
import copy
import json
import logging
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import threading

import numpy as np

from . import archive, centerline
from m20_pct import GUARD_HALF_WIDTH, RES, gait_zones


HERE = Path(__file__).resolve().parent
NATIVE = Path(os.environ.get("XDG_CACHE_HOME") or Path.home()/".cache")/"m20-pct/navigation/planner-v1"
ONBOARD = Path(os.environ.get("M20_PCT_RUNTIME", HERE.parents[1]/"build/m20_pct_runtime"))/"planner-v1"
if ONBOARD.is_file():
    NATIVE = ONBOARD
LOCK = threading.Lock()
_build_attempted = False


def _solver_env():
    # Keep the factory GTSAM and its matching Boost libraries confined
    # to the solver subprocess. ROS and BIEVR have independent ABIs.
    env = os.environ.copy()
    env.pop("LD_LIBRARY_PATH", None)
    if NATIVE == ONBOARD:
        env["LD_LIBRARY_PATH"] = str(ONBOARD.parent/"lib")
    return env


def verify_onboard():
    if (NATIVE != ONBOARD and (os.uname().machine == "aarch64" or HERE.is_relative_to("/ws"))) or not NATIVE.is_file():
        raise RuntimeError("缺少机载 PCT 优化器，请先运行 pct/preprocess/build_gos.sh")
    result = subprocess.check_output([str(NATIVE),"--version"],env=_solver_env(),timeout=8)
    if result.strip()!=b"PCT 35cd73f / GPMP / OSQP v1":
        raise RuntimeError("机载 PCT 优化器版本不匹配")


def _ensure_native():
    """Build once on first use. A missing dependency must not break map viewing."""
    global _build_attempted
    if not NATIVE.is_file() and not _build_attempted:
        _build_attempted = True
        subprocess.run(["bash", str(HERE/"build_planner.sh")], check=True,
                       timeout=240, stdout=subprocess.DEVNULL)
    if not NATIVE.is_file():
        raise RuntimeError("请运行 bash pct/preprocess/build_planner.sh")


def _native(grid, resolution, *, path=None, endpoints=None):
    """Run the upstream solver out of process, with a bounded local volume."""
    layers, rows, cols = grid[0].shape
    n = len(path) if path is not None else 0
    if layers*rows*cols > 2_000_000 or n > 2048:
        return None
    buf = struct.pack("<4id", rows, cols, layers, n, resolution)
    buf += b"".join(np.asarray(a, dtype="<f4").tobytes() for a in grid)
    buf += (np.asarray(path, dtype="<f8").tobytes() if n else
            np.asarray(endpoints, dtype="<i4").tobytes())
    with tempfile.TemporaryDirectory() as folder:
        out = Path(folder)/"trajectory"
        # ROS environments may include a different ABI of libgtsam.so.4.
        env = _solver_env()
        run = subprocess.run([str(NATIVE), str(out)], input=buf, timeout=30, env=env,
                             stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        if run.returncode in (126,127):
            raise RuntimeError(run.stderr[:240])
        if run.returncode or not out.is_file() or not out.stat().st_size:
            if run.returncode != 2:
                logging.warning("PCT solver %d: %s", run.returncode, run.stderr[:180])
            return None
        p = np.loadtxt(out, ndmin=2)
    return p if p.shape[1] == 3 and np.isfinite(p).all() else None


def _stations(p, spacing):
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1))]
    u = np.linspace(0, s[-1], 1+math.ceil(s[-1]/spacing))
    return np.column_stack([np.interp(u, s, v) for v in p.T])


def _turns(p):
    d = np.diff(p[:, :2], axis=0)
    return np.abs(np.diff(np.unwrap(np.arctan2(d[:, 1], d[:, 0]))))


def _variation(p):
    return _turns(_stations(p, .32)).sum()


def _length(p):
    return np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1).sum()


def _flat_curves(part):
    """Straight chord first, then cubic lateral offsets in increasing bend order.

    Two independent endpoint tangents allow a shallow S through an aisle.
    Offsets are in grid units. This generates candidates, never new support.
    """
    direction = part[-1,:2]-part[0,:2]
    d = np.linalg.norm(direction)
    if d < 1.:
        return
    normal = np.array([-direction[1],direction[0]])/d
    line = _stations(part[[0,-1]],2*RES)
    u = np.linspace(0.,1.,len(line))
    basis = (4*RES*u*(1-u))[:,None]*normal
    options = [(a,b) for a in range(-10,11) for b in range(-10,11) if abs(a)+abs(b)<=14]
    options.sort(key=lambda p:4*(p[0]-p[1])**2+(p[0]+p[1])**2)
    for a,b in options[:140]:
        q = line.copy()
        q[:,:2] += basis*(a*(1-u)+b*u)[:,None]
        q[1:-1] = q[1:-1].round(5)
        yield q


class DesktopPlanner:
    def __init__(self, cache, src, digest):
        self.cache, self.src, self.digest = cache, Path(src), digest
        self.meta = self.layers = None
        self.field = None
        self.wide = False

    def floor(self):
        return (self.cache.pct().cells if self.field is None else self.field)[:,5]

    def _load(self):
        if self.meta is not None:
            return
        proc = subprocess.run([sys.executable, str(HERE/"build.py"), str(self.src)],
                              capture_output=True, timeout=180, check=True)
        info = json.loads(proc.stdout)
        if info["identity"]["pcd_sha256"] != self.digest:
            raise ValueError("PCD 已改变，请重新载入地图")
        self.meta, self.layers = archive.load(info["path"], info["identity"])

    def _search(self, a, b):
        """Try original A* on a crop of the cached ten-centimetre slices."""
        f, meta = self.layers, self.meta
        d = meta["resolution"]
        depth, nx, ny = meta["shape"]
        origin = np.asarray(meta["center"])-np.array([nx//2,ny//2])*d
        ends = []
        for p in (a,b):
            i,j = np.rint((p[:2]-origin)/d).astype(int)
            if not (0 <= i < nx and 0 <= j < ny):
                return None
            delta = np.abs(f["ground"][:,i,j].astype(float)-p[2])
            ok = (delta <= .12) & (f["cost"][:,i,j] <= 20)
            if not ok.any():
                return None
            ends.append([np.argmin(np.where(ok,delta,np.inf)),i,j])
        ends = np.array(ends)
        lo = np.maximum(ends[:,1:].min(0)-30,0)
        hi = np.minimum(ends[:,1:].max(0)+31,[nx,ny])
        if depth*np.prod(hi-lo) > 2_000_000:
            return None
        ends[:,1:] -= lo
        box = np.s_[:,lo[0]:hi[0],lo[1]:hi[1]]
        z = f["ground"][box].astype("f")
        c = np.where(np.isfinite(z), f["cost"][box], 50.).astype("f")
        gate = np.zeros_like(c)
        dz = np.abs(np.diff(z, axis=0)) < .1
        dc = np.diff(c, axis=0)
        gate[:-1][dz & (dc < -8)] = 2
        gate[1:][dz & (dc > 8)] = -2
        p = _native([a.transpose(0,2,1) for a in (c,np.nan_to_num(z,nan=-100),gate)],
                    d, endpoints=ends)
        if p is None or len(p)<2:
            return None
        p[:,:2] = (p[:,:2]+lo)*d+origin
        # Upstream GetPathPoints excludes the start.
        p = np.vstack((a,p))
        p[-1] = b
        return p

    def _fit(self, p, soften=12):
        """GPMP in one unambiguous patch. Shift Z for the upstream OSQP lower bound."""
        t = self.cache.pct()
        z0 = p[:,2].min()
        lo = np.floor(p[:,:2].min(0)/RES).astype(int)-12
        hi = np.ceil(p[:,:2].max(0)/RES).astype(int)+13
        nx,ny = hi-lo
        if nx*ny > 400000:
            return None
        idx = t._endpoint(p[0].tolist(),1)
        mask = (t.cells[:,4]==t.cells[idx,4]) & (t.cells[:,2]>=z0-.16) & (
            t.cells[:,2] <= p[:,2].max()+.16) & np.all(
            (t.cells[:,:2]>=lo) & (t.cells[:,:2]<hi),axis=1)
        x,y = (t.cells[mask,:2].astype(int)-lo).T
        if not len(x):
            return None
        # The hard mask comes from the M20 envelope. Suppress small terrain
        # costs inside it; spread the remaining risk over the footprint.
        base = np.full((ny,nx),50.,dtype="f")
        cost_cells = t.cells if self.field is None else self.field
        base[y,x] = np.clip((cost_cells[mask,3]-18.)*1.6,0,45)
        kernel = np.array([1,4,6,4,1],dtype="f")/16
        soft = base
        for axis in (0,1):
            soft = sum(w*np.roll(soft,k-2,axis=axis) for k,w in enumerate(kernel))
        cost = np.maximum(base, np.minimum(50.,soft*1.15))
        height = np.full_like(base,-100.)
        height[y,x] = self.floor()[mask]-z0
        seed = _stations(p, RES)
        if soften:
            # Remove grid heading noise in the starting guess. Endpoint
            # extrapolation preserves a straight chord even at a tap.
            r = min(int(soften), len(seed)//2)
            pad = np.pad(seed[:,:2], ((r,r),(0,0)), mode="reflect", reflect_type="odd")
            seed[:,:2] = np.mean(np.lib.stride_tricks.sliding_window_view(pad,2*r+1,axis=0),axis=2)
        # DenseElevationMap samples heights by truncation, and evaluates
        # obstacle costs around floor(x-.5). Supply actual cell centres.
        seed[:,:2] = seed[:,:2]/RES-lo+.5
        seed[:,2] -= z0
        # OSQP uses a relative height profile only. Raw PCD overhead checks
        # are repeated after optimization at the actual new positions.
        sol = _native([a[None] for a in (cost,height,np.full_like(base,1e6))],
                      RES,path=seed)
        if sol is None or len(sol)<3:
            return None
        sol[:,:2]=(sol[:,:2]+lo-.5)*RES
        sol[:,2]+=z0
        if np.any(sol[:,2]<z0-.16) or np.any(sol[:,2]>p[:,2].max()+.16):
            return None
        # Preserve the exact height at each pin without putting all the
        # correction into the very last segment.
        s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(sol[:,:2],axis=0),axis=1))]
        for end, length in [(0,s),(-1,s[-1]-s)]:
            u = np.clip(length/min(1.5,max(.001,s[-1])),0.,1.)
            sol[:,2] += (p[end,2]-sol[end,2])*(1.-3*u*u+2*u*u*u)
        sol[[0,-1]]=p[[0,-1]]
        result = _stations(sol,.28).round(5)
        result[[0,-1]]=p[[0,-1]]
        return result

    def _supported_surface(self, q, component, gaps=None):
        """Test the actual traversed cells, including samples between waypoints."""
        t = self.cache.pct()
        a = _stations(q, RES/3)
        x,y = np.rint(a[:,:2]/RES).astype(np.int64).T
        k = (y << 20)+x
        # Match the M20 search's no-corner-cut rule. A diagonal must have
        # support in both orthogonal cells, even between sample stations.
        diag = np.flatnonzero((np.diff(x)!=0) & (np.diff(y)!=0))
        keys = np.r_[k, (y[diag] << 20)+x[diag+1], (y[diag+1] << 20)+x[diag]]
        z = np.r_[a[:,2], np.tile((a[diag,2]+a[diag+1,2])*.5, 2)]
        lo = np.searchsorted(t.columns,keys)
        hi = np.searchsorted(t.columns,keys,side="right")
        raw = np.full(len(keys),np.nan)
        for l in range(int(np.max(hi-lo))):
            i = np.flatnonzero(lo+l<hi)
            v = lo[i]+l
            ok = (t.cells[v,4]==component)&(np.abs(t.xyz[v,2]-z[i])<=.16)
            raw[i[ok]] = t.xyz[v[ok],2]
        blocked = ~np.isfinite(raw)
        if gaps is not None:
            # A sharp measured rise can invalidate a flat shortcut even
            # in a supported column. Steer round the outlier and retest
            # the original (unsmoothed) elevations before accepting.
            jump = np.flatnonzero(np.abs(np.diff(raw[:len(k)])) > .12)
            if len(jump):
                around = np.clip(jump[:, None]+np.arange(-9, 11), 0, len(k)-1)
                level = np.nanmedian(raw[around], axis=1)
                bad = jump + (np.abs(raw[jump]-level) < np.abs(raw[jump+1]-level))
                blocked[bad] = True
        if blocked.any():
            if gaps is not None:
                # Recover the segment and cell of each distinct missed
                # crossing, including both neighbours of a diagonal step.
                stations = np.r_[np.arange(len(a)), diag, diag]
                ix = np.flatnonzero(blocked)
                s = np.r_[0., np.linalg.norm(np.diff(q[:, :2], axis=0), axis=1).cumsum()]
                u = stations[ix]*s[-1]/(len(a)-1)
                segment = np.clip(np.searchsorted(s, u)-1, 0, len(q)-2)
                gaps.append(np.unique(segment))
            return None
        sides = raw[len(k):].reshape(2,-1)
        raw = raw[:len(k)]
        if (np.any(abs(np.diff(raw))>.225) or np.any(abs(sides-raw[diag])>.225)
                or np.any(abs(sides-raw[diag+1])>.225)):
            return None
        # Keep every re-entry and transition, including the start/end.
        change = np.r_[True,k[1:]!=k[:-1]]
        keep = change | np.r_[change[1:],True]
        a[:,2] = raw
        return a[keep]

    def center(self, route, via, stops, check):
        """Move ordinary visits in the original order on verified flat spans."""
        p = np.asarray(route, dtype=float)
        t = self.cache.pct()
        frozen = np.zeros(len(p)-1, dtype=bool)
        near = []
        check(self.cache, p, guard_segments=near)
        frozen[near] = True
        s = np.r_[0., np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1).cumsum()]
        for zone in gait_zones(p, self.cache.height, t):
            frozen |= (s[:-1] < zone["end_m"]+.45) & (s[1:] > zone["start_m"]-.45)
        component = t.cells[t._endpoint(p[0].tolist(), 1), 4]

        def surface(part, gaps=None):
            return self._supported_surface(part, component, gaps)

        result = p.copy()
        # Fixed stops also separate the two patrol legs. Footprint checks
        # at either side of the stop are still performed independently.
        cuts = np.unique(np.r_[0, np.flatnonzero(frozen[:-1] != frozen[1:])+1,
                               np.asarray(stops, dtype=int), len(p)-1])
        for a, b in zip(cuts, cuts[1:]):
            if frozen[a] or b-a < 2 or s[b]-s[a] < 1.:
                continue
            seed = p[a:b+1]
            movable = [i-a for i in via if a < i < b]
            best = math.inf
            for q, measured, error in centerline.candidates(self.cache, seed, movable, component, surface):
                delta = np.diff(q[:, :2], axis=0)
                # Even a straight seed may need a gentle approach and exit
                # to move away from the wall. Bound the extra heading change
                # as well as the peak turn and length of the new path.
                transition = 2*math.atan2(2*centerline.VIA_RADIUS, centerline.HORIZON)
                if (np.min(np.linalg.norm(delta, axis=1)) < .05 or
                        np.any((delta*np.diff(seed[:, :2], axis=0)).sum(1) <= 0) or
                        _length(q) > _length(seed)*1.03 or
                        _turns(q).max() > max(_turns(seed).max(), math.radians(10)) or
                        _variation(q) > _variation(seed)+transition):
                    continue
                # Do not let a nearby parallel lane substitute for a tap
                # across a divider. Check the connection as well as the path.
                if any(surface(np.vstack((seed[i], q[i]))) is None
                       or check(self.cache, [seed[i], q[i]]) for i in movable
                       if np.linalg.norm(seed[i, :2]-q[i, :2]) > .01):
                    continue
                stats, old = {}, {}
                if check(self.cache, q, stats) or stats["near_guard"]:
                    continue
                if stats["corridor_m"] < GUARD_HALF_WIDTH+RES and (
                        check(self.cache, seed, old) or stats["corridor_m"] < old["corridor_m"]):
                    continue
                if check(self.cache, measured, stats) or stats["near_guard"]:
                    continue
                # Integrate squared lateral error and squared heading
                # changes at equal arc intervals, plus excess path length.
                turns = _turns(_stations(q, .32))
                score = error + np.sum(turns**2) + max(0., _length(q)-_length(seed))
                if score < best:
                    best = score
                    result[a:b+1] = q
        return result.tolist()

    def _acceptable(self, q, p, check, *, seed=False):
        if q is None or len(q)>4096 or (not seed and _variation(q)>_variation(p)+.025):
            return False
        # Restrict solutions to a local corridor around the verified seed.
        def scaled(v):
            s = np.r_[0.,np.linalg.norm(np.diff(v[:,:2],axis=0),axis=1).cumsum()]
            return np.stack([np.interp(np.linspace(0,s[-1],100),s,w) for w in v.T],axis=1)
        delta = scaled(q)-scaled(p)
        if np.max(np.linalg.norm(delta[:,:2],axis=1))>.85 or np.max(abs(delta[:,2]))>.16:
            return False
        t = self.cache.pct()
        component = t.cells[t._endpoint(p[0].tolist(),1),4]
        surface = self._supported_surface(q,component)
        if surface is None:
            return False
        # Fail fast on the same raw discontinuities that the full body
        # check will reject, before doing expensive point-cloud queries.
        diff = np.abs(np.diff(surface,axis=0))
        if np.any((diff[:,2]>.12)&(diff[:,2]>.85*np.hypot(diff[:,0],diff[:,1]))):
            return False
        stats = {}
        if check(self.cache,q,stats) or stats["near_guard"]:
            return False
        if self.wide and stats["corridor_m"] < GUARD_HALF_WIDTH+RES:
            # Don't trade a bottleneck for a straighter line. Above the
            # target margin allow shortcuts past alcoves and side rooms.
            old = {}
            if check(self.cache,p,old) or stats["corridor_m"] < old["corridor_m"]:
                return False
        # A lower fitted Z must never erase a return inside the body envelope.
        if check(self.cache,surface,stats) or stats["near_guard"]:
            return False
        return True

    def _level_candidate(self, span, check, budget):
        """Try one or two visibility-checked arcs only on a verified plane."""
        def fit(part):
            length = _length(part)
            for candidate in _flat_curves(part):
                if budget[0]<=0:
                    break
                budget[0]-=1
                if (_length(candidate)<=length+1e-5
                        and self._acceptable(candidate,part,check)):
                    return candidate
            return None

        whole = fit(span)
        if whole is not None:
            return whole
        # Keep the largest necessary detour as a temporary anchor. Try
        # both extremes when a straight side is parallel to the chord.
        delta = span[-1,:2]-span[0,:2]
        distance = abs((span[:,:2]-span[0,:2])@np.array([delta[1],-delta[0]]))
        ends = np.flatnonzero(distance>=distance.max()-1e-6)
        for i in dict.fromkeys((ends[0],ends[-1],len(span)//2)):
            if i<2 or i>=len(span)-2 or budget[0]<=0:
                continue
            left = fit(span[:i+1])
            if left is None:
                continue
            right = fit(span[i:])
            if right is None:
                continue
            joined = np.vstack((left[:-1],right))
            # Round the join only if the complete replacement still passes.
            p = _stations(joined,RES)
            for r in (7,5,3,1,0):
                trial = joined
                if r:
                    padded = np.pad(p,((r,r),(0,0)),mode="reflect",reflect_type="odd")
                    trial = _stations(np.mean(np.lib.stride_tricks.sliding_window_view(
                        padded,2*r+1,axis=0),axis=2),.28).round(5)
                    trial[[0,-1]] = span[[0,-1]]
                if self._acceptable(trial,span,check):
                    return trial
        return None

    def _straighten(self, path, check, budget):
        """Pull the sharpest bends toward visible chords at decreasing scales.

        Work between fixed pins only. Keep the Z samples and station order,
        even if the spans cross several ground patches. A failed chord is
        local: other windows can still be improved independently.
        """
        q = path.copy()
        radius = .5
        while 2*radius < _length(q):
            radius *= 2
        while radius >= .5 and budget[0]:
            s = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(q[:,:2],axis=0),axis=1))]
            turns = _turns(q)
            moved = np.zeros(len(q),bool)
            for i in 1+np.argsort(-turns,kind="stable"):
                if turns[i-1]<.04 or not budget[0]:
                    break
                if moved[i]:
                    continue
                a = min(i-1, np.searchsorted(s,s[i]-radius))
                b = max(i+2, np.searchsorted(s,s[i]+radius,side="right"))
                part = q[a:b]
                u = ((s[a:b]-s[a])/(s[b-1]-s[a]))[:,None]
                chord = part[0,:2]+u*(part[-1,:2]-part[0,:2])
                delta = chord-part[:,:2]
                # Avoid trying to pull a U-turn through its inside wall.
                if np.max(np.linalg.norm(delta,axis=1))>2.:
                    continue
                # Include both joins when scoring a replacement.
                joined = q[max(0,a-1):b+1].copy()
                before = _turns(joined).sum()
                for fraction in (1., .65, .30, .13):
                    if not budget[0]:
                        break
                    trial = part.copy()
                    trial[1:-1,:2] += fraction*delta[1:-1]
                    joined[int(a>0):int(a>0)+len(part)] = trial
                    if (_turns(joined).sum() >= before-.005 or
                            np.min(np.linalg.norm(np.diff(trial[:,:2],axis=0),axis=1)) < .05):
                        continue
                    budget[0] -= 1
                    if self._acceptable(trial,path[a:b],check):
                        q[a:b] = trial
                        moved[a+1:b-1] = True
                        break
            radius *= .5
        return q

    def _relax(self, path, check):
        """Reduce heading changes within the available lateral clearance.

        Restrict each vertex by the nearer of its two incident segments.
        Distances are for proposing XY changes only. Retest the actual
        polyline, including measured support, before accepting any change.
        """
        if len(path)<4:
            return path
        step = np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1)
        if np.min(step)<.05:
            return path
        freedom = np.full(len(path),2*RES)
        freedom[[0,-1]] = 0.
        target = GUARD_HALF_WIDTH+RES
        for i,(a,b) in enumerate(zip(path,path[1:])):
            delta = b-a
            local = self.cache.nearby(*(a[:2]+.5*delta[:2]),.5*step[i]+target+2*RES)-a
            u = np.clip((local[:,:2] @ delta[:2])/step[i]**2,0.,1.)
            h = local[:,2]-u*delta[2]
            hits = (h>=.29)&(h<=self.cache.envelope.minimum)
            if hits.any():
                offsets = local[hits,:2]-u[hits,None]*delta[:2]
                margin = max(0.,np.linalg.norm(offsets,axis=1).min()-target)
                freedom[i:i+2] = np.minimum(freedom[i:i+2],margin)
        # Arc-length weights leave an unevenly sampled straight line fixed.
        p = path[:,:2]
        q = p.copy()
        f = (step[:-1]/(step[:-1]+step[1:]))[:,None]
        for _ in range(64):
            # Descent on squared deviations from the two neighbouring
            # secants. Spread a turn before/after a constrained vertex,
            # even when the vertex itself is at the clearance limit.
            err = q[1:-1]-q[:-2]-f*(q[2:]-q[:-2])
            q[1:-1] -= .25*err
            q[:-2] += .25*(1.-f)*err
            q[2:] += .25*f*err
            scale = np.minimum(1.,freedom/np.maximum(1.e-9,np.linalg.norm(q-p,axis=1)))
            q = p+scale[:,None]*(q-p)
        for strength in (1.,.5,.25):
            trial = path.copy()
            trial[:,:2] += strength*(q-p)
            if (_length(trial)<=_length(path)+1.e-5 and _variation(trial)+.005<_variation(path)
                    and np.max(_turns(trial))<=np.max(_turns(path))+1.e-6
                    and self._acceptable(trial,path,check)):
                return trial
        return path

    def _relax_spans(self, path, check, budget):
        # A single unverified step elsewhere must not veto smoothing in
        # a different bend. Revalidate only changed pieces, with fixed
        # end points. Include the two joins in the turn objective.
        q = path.copy()
        def visit(a,b):
            if b-a<4 or not budget[0] or _variation(q[a:b])<.01:
                return
            budget[0] -= 1
            trial = self._relax(q[a:b],check)
            lo,hi = max(0,a-1),min(len(q),b+1)
            joined = q[lo:hi].copy()
            joined[a-lo:b-lo] = trial
            t0,t1 = _turns(q[lo:hi]),_turns(joined)
            if t1.sum()<t0.sum()-.005 and t1.max()<=t0.max()+1.e-6:
                q[a:b] = trial
            elif b-a>=7:
                mid = (a+b)//2
                visit(a,mid+1)
                visit(mid,b)
        visit(0,len(q))
        return q

    def optimize(self, route, taps, check, *, field=None, wide=False):
        with LOCK:
            _ensure_native()
            # The static map is shared. Never publish a request's plane to
            # another tab, route, or the measured-support validator.
            try:
                self._load()
            except (OSError,ValueError,subprocess.SubprocessError) as e:
                if getattr(self.cache, "onboard", False):
                    raise
                logging.warning("PCT offline preprocessing failed: %s",e)
            planner = copy.copy(self)
            planner.field = field
            planner.wide = wide
            return planner._optimize(np.asarray(route,dtype=float),taps,check)

    def _optimize(self, p, taps, check):
        t = self.cache.pct()
        fixed = [0]
        for j,tap in enumerate(taps[1:-1],2):
            target = t.xyz[t._endpoint(tap,j)].astype(float)
            if math.dist(target[:2],tap[:2])<=.09:
                target[:2] = tap[:2]
            choices = np.where((np.linalg.norm(p[:,:2]-target[:2],axis=1)<.0001)
                               & (np.abs(p[:,2]-target[2])<.16)
                               & (np.arange(len(p))>fixed[-1]))[0]
            if not choices.size:
                raise ValueError("无法定位必经点")
            fixed.append(int(choices[0]))
        fixed.append(len(p)-1)
        info = dict(upstream_legs=0, legs=len(fixed)-1, fitted=0, guarded=0, straightened=0,
                    level_curves=0)
        if self.layers is None:
            info["preprocess_failed"] = True
        s = np.r_[0.,np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1).cumsum()]
        frozen = np.zeros(len(p)-1,dtype=bool)
        near = []
        check(self.cache,p,guard_segments=near)
        frozen[near] = True
        # Never fit one surface across flights or separated decks.
        for zone in gait_zones(p,self.cache.height,t):
            frozen |= (s[:-1] < zone["end_m"]+.45)&(s[1:] > zone["start_m"]-.45)
        info["guarded"] = int(frozen.sum())
        # Reserve part of the solver budget for chord seeds. Otherwise
        # a difficult first corner can consume all trials in one direction.
        budget = 48
        def fit(part,level=0):
            nonlocal budget
            if len(part)<3 or budget<=0:
                return part
            length = np.linalg.norm(np.diff(part[:,:2],axis=0),axis=1).sum()
            if length<1.0:
                return part
            if length<=30 and np.ptp(part[:,2])<.22:
                best = None
                for window in (12,6,0):
                    if budget<=0:
                        break
                    budget-=1
                    trial = self._fit(part,window)
                    if self._acceptable(trial,part,check):
                        if best is None or _variation(trial)<_variation(best):
                            best = trial
                        if _variation(trial) < .18*length:
                            break
                if best is not None:
                    info["fitted"] += 1
                    return best
            if level>=4 or length<2.0:
                return part
            mid = len(part)//2
            left, right = fit(part[:mid+1],level+1), fit(part[mid:],level+1)
            joined = np.vstack((left[:-1],right))
            # A subdivision anchor is not a user tap. Refit across it if
            # the two independent optimizations left a kink there.
            for radius in (10,5):
                if budget<=0:
                    break
                i = max(0,len(left)-1-radius)
                j = min(len(joined),len(left)+radius)
                overlap = joined[i:j]
                if len(overlap)<5 or np.ptp(overlap[:,2])>=.22 or _variation(overlap)<.30:
                    continue
                budget-=1
                trial = self._fit(overlap,12)
                if self._acceptable(trial,overlap,check):
                    proposed = np.vstack((joined[:i],trial,joined[j:]))
                    if _variation(proposed)+.05 < _variation(joined):
                        info["fitted"]+=1
                        return proposed
            return joined
        result = [p[:1]]
        choices = []
        def append(span, current):
            if len(span)>2:
                choices.append((len(result),span,current))
            result.append(current[1:])

        for a,b in zip(fixed,fixed[1:]):
            original = p[a:b+1]
            if self.layers is not None and not frozen[a:b].any():
                initial = self._search(p[a],p[b])
                if initial is not None and self._acceptable(initial,original,check,seed=True):
                    previous = info["fitted"]
                    candidate = fit(initial)
                    if self._acceptable(candidate,original,check):
                        info["upstream_legs"] += 1
                        append(original,candidate)
                        continue
                    info["fitted"] = previous
            edges = frozen[a:b]
            split = np.r_[a,np.flatnonzero(edges[1:]!=edges[:-1])+a+1,b]
            for i,j in zip(split,split[1:]):
                v = p[i:j+1]
                if frozen[i]:
                    result.append(v[1:])
                else:
                    append(v,fit(v))
        q = np.vstack(result)
        budget += 16
        # Try straight-line initialization independently of the grid seed.
        # Allow a shallow arc to either side if an isolated missing cell
        # blocks the chord. Preserve pins and check the entire joined route.
        original_gaits = [r["kind"] for r in gait_zones(p,self.cache.height,t)]
        curve_budget = [768]
        # Budget wide, nearly straight passages first. Always try both
        # orientations before spending calls on lateral alternatives.
        for index,span,current in sorted(choices,key=lambda item:-np.linalg.norm(
                item[1][-1,:2]-item[1][0,:2])):
            delta = span[-1,:2]-span[0,:2]
            d = np.linalg.norm(delta)
            if (not 1. <= d <= 30. or np.ptp(span[:,2])>=.22 or _variation(current)<.01):
                continue
            # If a narrow endpoint blocks a long shortcut, retain its
            # verified approach and optimize the remaining straight run.
            def seeds():
                yield 0,len(current),0
                if d>=6.:
                    arc = np.r_[0.,np.linalg.norm(np.diff(current[:,:2],axis=0),axis=1).cumsum()]
                    yield int(np.searchsorted(arc,arc[-1]/6)),len(current),0
                    yield 0,int(np.searchsorted(arc,5*arc[-1]/6))+1,0
                for offset in (1,-1,2,-2):
                    yield 0,len(current),offset

            best = current
            if self.field is not None and np.ptp(span[:,2])<.0001 and curve_budget[0]:
                trial = self._level_candidate(span,check,curve_budget)
                if (trial is not None and _length(trial)<=_length(best)+1e-5
                        and _variation(trial)+.01<_variation(best)):
                    proposal = np.vstack([*result[:index],trial[1:],*result[index+1:]])
                    try:
                        same = [r["kind"] for r in gait_zones(proposal,self.cache.height,t)]==original_gaits
                    except ValueError:
                        same = False
                    if same and len(proposal)<=4096 and _variation(proposal)<_variation(q):
                        best,q = trial,proposal
                        result[index] = best[1:]
                        info["level_curves"]+=1
                        info["straightened"]+=1
                        continue
            for start,end,offset in seeds():
                if budget<=0 or _variation(best)<.15:
                    break
                part = current[start:end]
                if len(part)<3:
                    continue
                seed = part[[0,-1]]
                if offset:
                    normal = np.array([-delta[1],delta[0]])/d
                    seed = _stations(seed,2*RES)
                    u = np.linspace(0.,1.,len(seed))
                    seed[:,:2] += (offset*RES*4*u*(1-u))[:,None]*normal
                for order in (1,-1):
                    if budget<=0:
                        break
                    budget-=1
                    segment = self._fit(seed[::order],0)
                    if segment is None:
                        continue
                    segment = segment[::order]
                    trial = np.vstack((current[:start],segment,current[end:]))
                    if (_variation(trial)+.01 >= _variation(best)
                            or np.linalg.norm(np.diff(trial[:,:2],axis=0),axis=1).sum()
                            > np.linalg.norm(np.diff(best[:,:2],axis=0),axis=1).sum()+1e-5
                            or not self._acceptable(segment,part,check)):
                        continue
                    proposal = np.vstack([*result[:index],trial[1:],*result[index+1:]])
                    if len(proposal)>4096 or _variation(proposal)>=_variation(q):
                        continue
                    try:
                        if [r["kind"] for r in gait_zones(proposal,self.cache.height,t)]!=original_gaits:
                            continue
                    except ValueError:
                        continue
                    result[index] = trial[1:]
                    best, q = trial, proposal
                    info["straightened"]+=1
                    info["fitted"]+=1
        # _level_candidate requires a short leg on a single exact plane.
        # A long aisle can cross several patches and end in a real turn.
        # Reuse only the non-frozen spans, never bridge a guard hit or gait.
        if self.field is not None:
            remaining = [768]
            relaxation = [64]
            for index,span,_ in choices:
                if not remaining[0]:
                    break
                part = np.vstack((span[:1],result[index]))
                if len(part)<3 or _variation(part)<.04:
                    continue
                trial = self._straighten(part,check,remaining)
                if self.wide:
                    trial = self._relax_spans(trial,check,relaxation)
                if _length(trial)>_length(part)+1e-5 or _variation(trial)+.01>=_variation(part):
                    continue
                proposal = np.vstack([*result[:index],trial[1:],*result[index+1:]])
                if _variation(proposal)>=_variation(q):
                    continue
                try:
                    if [r["kind"] for r in gait_zones(proposal,self.cache.height,t)]!=original_gaits:
                        continue
                except ValueError:
                    continue
                result[index] = trial[1:]
                q = proposal
                info["corridor_spans"] = info.get("corridor_spans",0)+1
        if len(q)>4096 or _variation(q)>_variation(p)+.025:
            return p.tolist(), dict(info, fitted=0, straightened=0, level_curves=0,
                                    corridor_spans=0, upstream_legs=0, rejected=True)
        return q.tolist(),info
