"""Final M20 velocity check against recent filtered base_link returns (no ROS dependency)."""

from collections import deque
import math

import numpy as np

from m20_stair_terrain import rotation_matrix
from m20_pct import GUARD_HALF_WIDTH


def cloud_xyz(msg):
    """Read the packed output of base_link_cloud_filter, including non-XYZ fields."""
    if (msg.header.frame_id != "base_link" or msg.height != 1 or not msg.width
            or msg.point_step < 12 or msg.width * msg.point_step != len(msg.data)):
        raise ValueError("expected nonempty packed base_link cloud")
    fields = {f.name: f for f in msg.fields}
    arrays = []
    for name in ("x", "y", "z"):
        f = fields.get(name)
        if f is None or f.datatype not in (7, 8):
            raise ValueError("expected floating point XYZ")
        dtype = np.dtype((">" if msg.is_bigendian else "<") + ("f4" if f.datatype == 7 else "f8"))
        if f.offset + dtype.itemsize > msg.point_step:
            raise ValueError("invalid point field")
        arrays.append(np.ndarray((msg.width,), dtype, msg.data, f.offset, (msg.point_step,)))
    points = np.column_stack(arrays)
    if not np.isfinite(points).all():
        raise ValueError("non-finite point")
    return points


def scan_heads(msg):
    """Only the synchronized XYZIRT stream identifies the real ray origins."""
    if msg.point_step != 26 or msg.is_bigendian:
        return None
    fields = {f.name: (f.offset, f.datatype, f.count) for f in msg.fields}
    if fields.get("ring") != (16, 4, 1) or fields.get("timestamp") != (18, 8, 1):
        return None
    rings = np.ndarray((msg.width,), "<u2", msg.data, 16, (msg.point_step,))
    return rings >= 96 if np.all(rings < 192) else None


def _observed_clear(target, points, rear):
    """Require a measured beam through the old hit, not just an empty voxel."""
    # Same two head origins as M20ScanWindows. Never infer a free ray from
    # base_link, a missing return, or a far endpoint clamped to 5.3 m.
    back = target[0] < 0.
    origin = np.array([-.32028 if back else .32028, 0., -.013])
    v = target - origin
    length = np.linalg.norm(v)
    if abs(target[0]) < .46 or length < .12:
        return False
    # A clear ray may land on the opposite wall beyond the 2 m hit
    # history. Only use real endpoints below the 5.3 m far-ray clamp.
    ends = points[rear == back]
    rays = ends[np.einsum("ij,ij->i", ends, ends) < 5.2**2] - origin
    along = np.einsum("ij,j->i", rays, v / length)
    # Two 5 cm voxels past the hit. Perpendicular distance is measured
    # at the old hit, not at the beam endpoint.
    far = along > length + .10
    if not far.any():
        return False
    delta = rays[far] * (length / along[far, None]) - v
    return bool(np.any((delta*delta).sum(axis=1) < .025**2))


class CollisionGuard:
    """Independent of the SCAN executor. All times here are monotonic seconds."""

    def __init__(self, timeout=0.35, memory=4.0, decel=0.65, reaction=0.25, isolated_hold=.8):
        if not all(math.isfinite(v) and v > 0 for v in (timeout, memory, decel, reaction)):
            raise ValueError("invalid guard limits")
        self.timeout, self.memory = timeout, memory
        self.decel, self.reaction = decel, reaction
        if not math.isfinite(isolated_hold) or isolated_hold < 0:
            raise ValueError("invalid isolated return hold")
        self.isolated_hold = isolated_hold
        self._unmatched = None
        self._head_by_frame = {}
        self._review = {}
        self._cleared = {}
        self.cleared_count = 0
        # Expire by capture time rather than frame count: 4 s is already
        # 40 frames at 10 Hz, and the merged scanner can run faster.
        self.frames = deque()
        self.last_hit = None
        self.pose = None
        self.flights = []
        self.reach = 0.
        self.poses = deque(maxlen=64)
        self.confirmed = None
        self.matches = 0
        self.extra_hits = 0
        self.zone_id = None
        self.stamp = None
        self.fault = "waiting_cloud"
        self.flat_top = None
        self.flat_confirmed = False
        self.cloud_synced = False

    def update_pose(self, xyz, yaw, quaternion=None, stamp=None):
        jumped = self.pose is not None and (math.dist(self.pose[:3], xyz) > 0.45 or
                                      abs(math.remainder(yaw - self.pose[3], 2*math.pi)) > 0.45)
        if jumped:
            self.frames.clear()
            self._unmatched = None
            self._head_by_frame.clear()
            self._review.clear()
            self._cleared.clear()
            self.poses.clear()
            self.confirmed = None
            self.fault = "pose_jump"
        self.pose = (*xyz, yaw)
        if quaternion is not None and stamp is not None:
            self.poses.append((stamp, self.pose, quaternion))
            if (self._unmatched is not None and self.frames and not self.fault
                    and self.zone_id is None and abs(stamp-self.stamp) <= .05):
                self._match_late_pose(quaternion)
        return jumped

    def _match_late_pose(self, quaternion):
        # A control tick may have consumed this cloud before its odometry
        # arrived. Correct only that latest flat frame, without extending
        # its capture time, counting it twice, or waiting to brake.
        points, heads = self._unmatched
        self._unmatched = None
        rotation = rotation_matrix(quaternion)
        local = points @ rotation.T
        near = (local[:, 0]**2 + local[:, 1]**2 <= 2.**2)
        raw = near & (local[:, 2] >= -.35) & (local[:, 2] <= .32)
        hits = local[raw] + self.pose[:3]
        captured = self.frames[-1][0]
        self.frames[-1] = (captured, hits, None, hits, None)
        self._head_by_frame[id(hits)] = heads[raw]
        self.cloud_synced = True
        if self._review:
            self._reobserve(points, heads, self.pose, rotation,
                            self.stamp, captured)

    def flight_state(self):
        f = self.confirmed
        if f is not None and f.zone_id == self.zone_id and f in self.flights:
            return f.position(self.pose)
        return None

    def stays_centered(self):
        """Coast straight only if the current heading stays inside the lane."""
        state = self.flight_state()
        if not state:
            return False
        x, y, _, angle = state
        remaining = self.confirmed.length - x
        end_y = y+math.tan(self.pose[3]-self.confirmed.heading)*remaining
        return angle < .10 and max(abs(y), abs(end_y)) < .08

    def up_limit(self, now, cruise, slow):
        state = self.flight_state()
        if (not state or cruise <= slow or self.health(now) or
                now-self.frames[-1][0] > .16):
            return slow
        x, y, dz, angle = state
        if x < -.15 or abs(y) > .10 or abs(dz) > .10 or angle > .15:
            return slow
        # Return to the slow profile before the landing, even when a local
        # spline still commands a straight line. Allow for command latency.
        # Measure from the leading edge, not the centre. Reserve 10 cm
        # for sampling at the last observed tread and command discretization.
        if self.reach-x < .80 and self.confirmed.length-x > 1.:
            return slow
        room = min(self.confirmed.length, self.reach)-x-.49-.10
        t = self.reaction + now-self.frames[-1][0]
        dv = t*self.decel
        return max(slow, min(cruise, math.sqrt(dv*dv+2*self.decel*max(0., room)+slow**2)-dv))

    def observe(self, points, stamp, now, age, heads=None):
        if self.pose is None or not len(points):
            self.fault = "waiting_pose_or_points"
            return
        if not math.isfinite(age) or not -0.10 <= age <= self.timeout:
            self.fault = "cloud_stamp"
            return
        if self.stamp is not None and stamp <= self.stamp:
            self.fault = "cloud_not_advancing"
            return
        if self._unmatched is not None:
            # No matching pose before the next cloud. This unverified frame
            # remains in the regular history, and cannot support clearance.
            self._unmatched = None
            for *_, votes in self._review.values():
                votes.clear()
        self.stamp = stamp
        self.fault = ""
        self.confirmed = None
        self.matches = self.extra_hits = 0
        pose = self.pose
        rotation = None
        synced = False
        if self.poses:
            when, pose, q = min(self.poses, key=lambda sample: abs(sample[0]-stamp))
            synced = abs(when-stamp) <= .05
            rotation = rotation_matrix(q)
        self.cloud_synced = synced
        if rotation is None:
            c, s = math.cos(pose[3]), math.sin(pose[3])
            rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        # Apply pitch and roll before the height gate. A yaw-only transform
        # writes treads and rails into memory at the wrong height on a slope.
        local = points @ rotation.T
        near = (local[:, 0]**2 + local[:, 1]**2 <= 2.**2)
        local = local[near]
        world = local + pose[:3]
        raw = (local[:, 2] >= -.35) & (local[:, 2] <= .32)
        flight, terrain, extra = None, None, None
        if synced and self.flights:
            candidates = [(f, f.position(pose, preview=True)) for f in self.flights]
            active = [(f, p) for f, p in candidates if p is not None]
            if len(active) == 1:
                flight, state = active[0]
                terrain, extra, confident, self.reach = flight.classify(world, state[0])
                if confident:
                    self.confirmed = flight
                    self.matches = int(terrain.sum())
                self.extra_hits = int(extra.sum())
        hits = world[raw]
        # Keep the unmodified returns for the fallback guard. Never relabel
        # hits from another flight or an earlier route as known terrain.
        reduced = hits if self.confirmed is None else world[raw & ~terrain]
        obstacles = None if extra is None or not extra.any() else world[extra]
        self._expire(now)
        captured = now - max(0., age)
        self.frames.append((captured, hits, flight, reduced, obstacles))
        # Keep the identity of the original array. Estimated capture times can
        # coincide after a delayed callback and are not unique frame IDs.
        eligible = heads is not None and flight is None and self.zone_id is None
        if eligible and not synced and not self.flights:
            # Do not reinterpret flight/landing returns using the flat model.
            self._unmatched = (points, heads)
            return
        eligible = eligible and synced
        if eligible:
            self._head_by_frame[id(hits)] = heads[near][raw]
        if self._review:
            self._reobserve(points, heads if eligible else None,
                            pose, rotation, stamp, captured)

    def _consider(self, stamp, points, index):
        # Bound work per tick. Do not clear any hit unless its entire
        # recorded neighborhood is isolated in both space and time.
        key = (id(points), index)
        heads = self._head_by_frame.get(key[0])
        if (heads is None or not self.isolated_hold or self.isolated_hold >= self.memory
                or key in self._review or len(self._review) >= 6):
            return
        point = points[index]
        # Most stops are real surfaces. Stop searching at the first neighbor.
        for _, raw, *_ in reversed(self.frames):
            d = raw - point
            if np.count_nonzero((d*d).sum(axis=1) <= .10**2) > int(raw is points):
                return
        self._review[key] = (point.copy(), stamp, heads[index], [])

    def _reobserve(self, points, heads, pose, rotation, stamp, captured):
        for key, (point, original, rear, votes) in list(self._review.items()):
            target = (point - pose[:3]) @ rotation
            d = points - target
            if np.any(np.einsum("ij,ij->i", d, d) <= .10**2):
                # A repeat or a neighbor is evidence for a real surface.
                del self._review[key]
                continue
            if heads is None or (votes and stamp - votes[-1] > .25):
                votes.clear()
            if heads is None or rear != (target[0] < 0.) or not _observed_clear(target, points, heads):
                continue
            # Count distinct sensor windows, never control ticks or ray count.
            if not votes or stamp - votes[-1] >= .075:
                votes.append(stamp)
            if (captured - original >= self.isolated_hold and len(votes) >= 3
                    and stamp - votes[0] >= .15):
                self._cleared.setdefault(key[0], set()).add(key[1])
                self.cleared_count += 1
                del self._review[key]

    def _expire(self, now):
        while self.frames and now - self.frames[0][0] > self.memory:
            expired = id(self.frames.popleft()[1])
            self._head_by_frame.pop(expired, None)
            self._cleared.pop(expired, None)
            for key in list(self._review):
                if key[0] == expired:
                    del self._review[key]

    def health(self, now):
        if self.fault:
            return self.fault
        if not self.frames or now - self.frames[-1][0] > self.timeout:
            return "cloud_timeout"
        return ""

    def _record_hit(self, now, groups, index, source, review=False):
        """Describe one triggering return in the current body frame, even after a turn."""
        px, py, pz, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        for stamp, points in groups:
            if index < len(points):
                if review:
                    self._consider(stamp, points, index)
                dx, dy, dz = points[index] - (px, py, pz)
                self.last_hit = dict(x=round(float(c*dx+s*dy), 3), y=round(float(-s*dx+c*dy), 3),
                                     z=round(float(dz), 3), age_s=round(max(0., now-stamp), 3),
                                     latest=bool(stamp == self.frames[-1][0]), source=source)
                return
            index -= len(points)

    def _swept(self, x, y, velocity, age, match=None):
        vx, vy, yaw_rate = velocity
        v = math.hypot(vx, vy)
        # Travel during command latency plus constant-deceleration stopping distance.
        dt = self.reaction + age + max(v / (2*self.decel), abs(yaw_rate) / 2.0)
        # No point farther away than the body radius plus arc length
        # can enter the sweep. Cull once before iterating over poses.
        nearby = x*x + y*y <= (math.hypot(0.49, GUARD_HALF_WIDTH) + v*dt)**2
        if not np.any(nearby):
            return False
        x, y = x[nearby], y[nearby]
        # Sweep the padded rectangle, including the corners during pure rotation.
        steps = max(1, math.ceil((v + 0.55*abs(yaw_rate)) * dt / 0.05))
        for i in range(steps + 1):
            t = dt * i / steps
            angle = yaw_rate * t
            c, s = math.cos(angle), math.sin(angle)
            if abs(yaw_rate) < 1e-5:
                dx, dy = vx*t, vy*t
            else:
                dx = (vx*s - vy*(1-c)) / yaw_rate
                dy = (vy*s + vx*(1-c)) / yaw_rate
            u, w = x - dx, y - dy
            inside = (np.abs(c*u + s*w) <= 0.49) & (np.abs(-s*u + c*w) <= GUARD_HALF_WIDTH)
            if np.any(inside):
                if match is not None:
                    match.append(int(np.flatnonzero(nearby)[np.flatnonzero(inside)[-1]]))
                return True
        return False

    def check(self, now, command, measured, stair=False):
        self.last_hit = None
        reason = self.health(now)
        if reason or not any(command):
            return reason
        if not all(math.isfinite(v) and abs(v) <= 2.5 for v in (*command, *measured)):
            return "invalid_velocity"
        self._expire(now)
        if not self.frames:
            return "cloud_timeout"
        px, py, pz, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        # Reproject recent hits in all directions. An obstacle seen only once
        # can move from the front to the blind side while the body turns.
        lower = -0.10 if stair else -0.32
        active = self.confirmed if stair and self.flight_state() else None
        groups = [(stamp, reduced if active is not None and active is f else raw)
                  for stamp, raw, f, reduced, _ in self.frames]
        wx, wy, wz = np.concatenate([pts for _, pts in groups]).T
        # Reduce the upper bound only with a calibrated, moving envelope
        # and confirmed flat gait. Rotate the padded footprint into world Z.
        # The full detection band is still retained in every history frame.
        top = max(.28, self.flat_top or 0.)
        if (not stair and self.flat_confirmed and self.cloud_synced and self.poses
                and self.flat_top is not None and .15 <= self.flat_top <= .30+1e-6):
            row = rotation_matrix(self.poses[-1][2])[2]
            if row[2] > 0:
                top = min(.32, self.flat_top+.49*abs(row[0])+GUARD_HALF_WIDTH*abs(row[1]))
        keep = (wz - pz >= lower) & (wz - pz <= top+1e-6)
        if not stair and self._cleared:
            offset = 0
            for stamp, points in groups:
                for index in self._cleared.get(id(points), ()):
                    keep[offset+index] = False
                offset += len(points)
        more = [(stamp, obs) for stamp, _, _, _, obs in self.frames if obs is not None]
        if np.any(keep) or more:
            dx, dy = wx[keep] - px, wy[keep] - py
            if more:
                hits = np.concatenate([pts for _, pts in more])
                # Do not creep up to a low obstacle by repeatedly reducing
                # the speed request after a stop. Retain a 15 cm front gap.
                if stair and command[0] > 0.:
                    ax, ay = hits[:, 0]-px, hits[:, 1]-py
                    front = c*ax + s*ay
                    inside = (front >= 0.) & (front < .64) & (np.abs(-s*ax+c*ay) < GUARD_HALF_WIDTH)
                    if np.any(inside):
                        self._record_hit(now, more, int(np.flatnonzero(inside)[-1]), "stair_gap")
                        return "obstacle"
                dx, dy = np.r_[dx, hits[:, 0]-px], np.r_[dy, hits[:, 1]-py]
            x, y = c*dx + s*dy, -s*dx + c*dy
            age = now - self.frames[-1][0]
            match = []
            for source, velocity in (("command", command), ("measured", measured)):
                if any(velocity) and self._swept(x, y, velocity, age, match):
                    index = match[0]
                    n = int(np.count_nonzero(keep))
                    if index < n:
                        self._record_hit(now, groups, int(np.flatnonzero(keep)[index]), source,
                                         review=not stair and self.zone_id is None)
                    else:
                        self._record_hit(now, more, index-n, source)
                    return "obstacle"
        return ""
