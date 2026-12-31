# SPDX-License-Identifier: GPL-2.0-or-later
"""Bounded, same-deck XY refinement of a validated PCT path (NumPy only)."""
import numpy as np

from m20_pct import RES, GUARD_HALF_WIDTH

VIA_RADIUS = 5 * RES
MAX_SHIFT = 7 * RES
# Distances below are in metres, independent of vertex density.
_BODY_HALF = .42
HORIZON = 3.0


def _sections(cache, p, s):
    """Measure both sides normal to travel, ignoring unbounded openings."""
    def at(u):
        return np.column_stack([np.interp(u, s, x) for x in p[:, :2].T])

    along = at(s + 4*RES) - at(s - 4*RES)
    norm = np.linalg.norm(along, axis=1)
    along /= np.maximum(1.e-6, norm)[:, None]
    normal = np.column_stack((-along[:, 1], along[:, 0]))
    sides = np.full((len(p), 2), np.inf)
    for i, (v, fwd, side) in enumerate(zip(p, along, normal)):
        if norm[i] < RES:
            continue
        d = cache.nearby(*v[:2], HORIZON + _BODY_HALF) - v
        d = d[(d[:, 2] >= .29) & (d[:, 2] <= cache.envelope.minimum), :2]
        lateral = d[np.abs(d @ fwd) < _BODY_HALF] @ side
        sides[i, 0] = np.min(-lateral[lateral < 0], initial=np.inf)
        sides[i, 1] = np.min(lateral[lateral > 0], initial=np.inf)
    return sides, normal


def _band_solve(diag, first, second, rhs, pinned, values):
    """Symmetric pentadiagonal system with exact fixed values, O(n) space/time."""
    a, b, c, y = diag.copy(), first.copy(), second.copy(), rhs.copy()
    for k, band in ((1, b), (2, c)):
        y[k:] -= (band*pinned[:-k])[:, None] * values[:-k]
        y[:-k] -= (band*pinned[k:])[:, None] * values[k:]
        band[pinned[k:] | pinned[:-k]] = 0.
    a[pinned] = 1.
    y[pinned] = values[pinned]
    for i in range(len(a)-1):
        f = b[i]/a[i]
        a[i+1] -= f*b[i]
        y[i+1] -= f*y[i]
        if i < len(c):
            g = c[i]/a[i]
            b[i+1] -= f*c[i]
            a[i+2] -= g*c[i]
            y[i+2] -= g*y[i]
    for i in range(len(a)-1, -1, -1):
        if i < len(c):
            y[i] -= c[i]*y[i+2]
        if i < len(b):
            y[i] -= b[i]*y[i+1]
        y[i] /= a[i]
    return y


def _smoothness(ds, mass, bend, horizon=HORIZON):
    """Integrated squared speed and curvature on non-uniform arc stations."""
    # Shorter smoothing length on real bends avoids shaving inside corners.
    tension = horizon**2 / ds
    stiffness = (horizon*(1.-.72*bend[1:-1]))**4 / mass[1:-1]
    l, r = 1./ds[:-1], 1./ds[1:]
    mid = -l-r
    diag = np.r_[tension, 0.] + np.r_[0., tension]
    diag[:-2] += stiffness*l*l
    diag[1:-1] += stiffness*mid*mid
    diag[2:] += stiffness*r*r
    first = -tension
    first[:-1] += stiffness*l*mid
    first[1:] += stiffness*mid*r
    return diag, first, stiffness*l*r


def _height_and_margin(t, component, keys, z):
    """Reject cells on another storey even if connected via distant stairs."""
    lo = np.searchsorted(t.columns, keys)
    hi = np.searchsorted(t.columns, keys, side="right")
    raw = np.full(len(keys), np.nan)
    gap = np.zeros(len(keys))
    for layer in range(int(np.max(hi-lo, initial=0))):
        i = np.flatnonzero(lo+layer < hi)
        v = lo[i]+layer
        ok = ((t.cells[v, 4] == component) & (np.abs(t.xyz[v, 2]-z[i]) <= .16)
              & (t.cells[v, 13] >= GUARD_HALF_WIDTH+RES))
        raw[i[ok]] = t.xyz[v[ok], 2]
        gap[i[ok]] = t.cells[v[ok], 13]
    return raw, gap


def _edges(t, component, points, z, allowed, offsets, ds):
    """Score short lateral alternatives. Never fill missing surface cells."""
    reach = np.maximum(RES/6, .18*ds[:, None, None])
    n, i, j = np.nonzero(allowed[:-1, :, None] & allowed[1:, None, :] &
                         (np.abs(offsets[:, None]-offsets[None, :]) <= reach+1.e-6))
    costs = np.full((len(ds), len(offsets), len(offsets)), np.inf)
    if not n.size:
        return costs
    a, b = points[n, i], points[n+1, j]
    longest = np.linalg.norm(b-a, axis=1).max()
    u = np.linspace(0., 1., int(np.ceil(longest/(RES/4)))+1)
    xy = a[:, None, :]+(b-a)[:, None, :]*u[:, None]
    x, y = np.moveaxis(np.rint(xy/RES).astype(np.int64), -1, 0)
    height = z[n, None]+(z[n+1, None]-z[n, None])*u
    raw, margin = _height_and_margin(t, component, ((y << 20)+x).ravel(), height.ravel())
    raw = raw.reshape(x.shape)
    ok = np.max(np.abs(np.diff(raw, axis=1)), axis=1) <= .12
    ix, jx = np.nonzero((np.diff(x, axis=1) != 0) & (np.diff(y, axis=1) != 0))
    for key in ((y[ix, jx] << 20)+x[ix, jx+1], (y[ix, jx+1] << 20)+x[ix, jx]):
        side, _ = _height_and_margin(t, component, key, height[ix, jx])
        good = np.maximum(abs(side-raw[ix, jx]), abs(side-raw[ix, jx+1])) <= .225
        ok[ix[~good]] = False
    risk = np.maximum(GUARD_HALF_WIDTH+2*RES-margin.reshape(x.shape).min(1), 0.)**2
    costs[n[ok], i[ok], j[ok]] = 40.*risk[ok]
    return costs


def _detour(t, component, xy, q, z, limit):
    """Find a continuous offset sequence if the centre runs over map holes.

    State includes the last two offsets so a succession of left/right
    detours costs more than a single smooth change. Work in small batches
    to bound temporary point/surface arrays on the onboard computer.
    """
    ds = np.linalg.norm(np.diff(q, axis=0), axis=1)
    if np.min(ds) < .01:
        return None
    tangent = np.gradient(q, axis=0)
    normal = tangent[:, ::-1]*[-1, 1]/np.maximum(np.linalg.norm(tangent, axis=1)[:, None], 1.e-8)
    offsets = np.arange(-18, 19)*(RES/6)
    points = q[:, None, :]+offsets[None, :, None]*normal[:, None, :]
    allowed = np.linalg.norm(points-xy[:, None, :], axis=2) <= limit[:, None]+1.e-6
    allowed[[0, -1]] = offsets == 0.
    diff = offsets[None, :]-offsets[:, None]
    parent = []
    for start in range(0, len(ds), 24):
        sl = slice(start, start+25)
        edges = _edges(t, component, points[sl], z[sl], allowed[sl], offsets, ds[start:start+24])
        for i, risk in enumerate(edges, start):
            cost = ds[i]*(offsets[None, :]**2+risk)+HORIZON**2*diff**2/ds[i]
            if i:
                turn = diff[None, :, :]/ds[i]-diff[:, :, None]/ds[i-1]
                scores = prev[:, :, None]+2.**4*turn**2/(.5*(ds[i-1]+ds[i]))
                parent.append(scores.argmin(0).astype(np.int8))
                cost += scores.min(0)
            if not np.isfinite(cost).any():
                return None
            prev = cost
    last = np.unravel_index(prev.argmin(), prev.shape)
    indices = list(last[::-1])
    for row in reversed(parent):
        indices.append(row[indices[-1], indices[-2]])
    return points[np.arange(len(q)), indices[::-1]]


def _refit(t, component, xy, q, z, via, limit, support):
    detour = _detour(t, component, xy, q, z, limit)
    if detour is None:
        return None
    # Smooth the quantized lateral correction, pinning only the intervals
    # needed to keep every measured crossing. Never change vertex order.
    ds = np.linalg.norm(np.diff(q, axis=0), axis=1)
    mass = (np.r_[0., ds]+np.r_[ds, 0.])*.5
    diag, first, second = _smoothness(ds, mass, np.zeros(len(q)), 1.2)
    pinned = np.zeros(len(q), dtype=bool)
    pinned[[0, -1, *via]] = True
    delta = detour-q
    for _ in range(8):
        correction = _band_solve(diag+mass, first, second, mass[:, None]*delta, pinned, delta)
        result = np.column_stack((q+correction, z))
        gaps = []
        surface = support(result, gaps)
        if surface is not None:
            return result, surface
        if not gaps:
            break
        bad = gaps[0]
        if np.all(pinned[bad] & pinned[bad+1]):
            break
        pinned[bad] = pinned[bad+1] = True
    return None


def candidates(cache, path, via, component, support):
    """Yield independently checked proposals with a common score. Never modify the seed or its Z."""
    xy = path[:, :2]
    ds = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    if len(path) < 3 or np.min(ds) < .01:
        return
    s = np.r_[0., ds.cumsum()]
    sides, normal = _sections(cache, path, s)
    bounded = sides.max(axis=1) < HORIZON
    if not bounded.any():
        return
    right, left = np.where(bounded[:, None], sides, HORIZON/2).T
    shift = np.clip((left-right)*.5, -MAX_SHIFT, MAX_SHIFT)
    center = xy + shift[:, None]*normal
    mass = (np.r_[0., ds]+np.r_[ds, 0.])*.5
    # A bend is a local change in direction per metre. Distance to the
    # nearest bend is sufficient, even in long, tightly folded passages.
    sharp = np.linalg.norm(np.diff(normal, axis=0), axis=1)/ds > .48
    turns = ((s[1:]+s[:-1])*.5)[sharp]
    bend = np.zeros(len(path))
    if len(turns):
        j = np.searchsorted(turns, s)
        gap = np.minimum(abs(s-turns[np.maximum(j-1, 0)]), abs(s-turns[np.minimum(j, len(turns)-1)]))
        bend = np.exp(-(gap/1.3)**2)

    # Narrow cross-sections carry more information than door recesses.
    # Protect close walls over the whole footprint, not just at one vertex.
    narrow = np.clip((2.4/(left+right))**4, .2, 9.)
    close = np.clip((6*RES-np.minimum(left, right))/(3*RES), 0., 1.)
    pressure = 16*bend+64*(1-bend)*close**2
    # Consider a balanced aisle and a bottleneck-focused fit. A side
    # opening can bias the former, while a broad hall needs it. Both
    # compete using the same measured centre error and angular smoothness.
    modes = [narrow]
    if np.any(bounded & (narrow < 1.)):
        modes.append(np.maximum(narrow, 1.))
    for mode in modes:
        weight = (mode+pressure)*bounded
        proposal = _fit(cache, path, via, component, support, ds, mass, bend, center, weight)
        if proposal is None:
            continue
        result, surface = proposal
        lateral = ((result[:, :2]-center)*normal).sum(1)
        if np.sum(mass*weight*lateral**2) < np.sum(mass*weight*shift**2):
            yield result, surface, np.sum(mass*bounded*lateral**2)


def _fit(cache, path, via, component, support, ds, mass, bend, center, weight):
    xy = path[:, :2]
    tether = .10+6*bend
    diag, first, second = _smoothness(ds, mass, bend)
    diag += mass*(weight+tether)
    rhs = mass[:, None]*(weight[:, None]*center+tether[:, None]*xy)
    diag[via] += VIA_RADIUS
    rhs[via] += VIA_RADIUS*xy[via]
    limit = np.full(len(path), MAX_SHIFT)
    limit[via] = VIA_RADIUS
    pinned = np.zeros(len(path), dtype=bool)
    pinned[[0, -1]] = True
    q = xy.copy()
    for _ in range(8):
        q = _band_solve(diag, first, second, rhs, pinned, q)
        distance = np.linalg.norm(q-xy, axis=1)
        hit = (distance > limit) & ~pinned
        if not hit.any():
            break
        q[hit] = xy[hit]+(q-xy)[hit]*(limit[hit]/distance[hit])[:, None]
        pinned |= hit
    if not np.isfinite(q).all() or np.max(abs(q-xy)) < .005:
        return
    result = np.column_stack((q, path[:, 2]))
    surface = support(result, [])
    if surface is None:
        corrected = _refit(cache.pct(), component, xy, q, path[:, 2], via, limit, support)
        if corrected is None:
            return
        result, surface = corrected
    if np.any(np.linalg.norm(result[:, :2]-xy, axis=1) > limit+1.e-6):
        return
    return result, surface
