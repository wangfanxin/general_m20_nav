"""Onboard itinerary. Only the current leg is ever given to SCAN.
The caller serializes observations and actions under the ROS bridge lock.
"""
from bisect import bisect_right
import math
import time


def indices(values, count):
    if (not isinstance(values, list) or any(type(i) is not int or not 0 < i < count-1
                                           for i in values) or sorted(set(values)) != values):
        raise ValueError("途经点或停车点序号无效，请重新规划")
    return list(values)


def route_marks(path, taps, stops):
    """Bind typed targets to ordered vertices, including on out-and-back paths."""
    indices(stops, len(taps))
    via, park = [], []
    for i, point in enumerate(taps[1:-1], 1):
        lo = via[-1]+1 if via else 1
        # Called before centering, while every tap is still a fixed pin.
        # A nearby parallel or return leg must not steal the visit.
        def matches(k):
            return (math.dist(point[:2], path[k][:2]) <= .0001 and
                    (len(point) == 2 or abs(point[2]-path[k][2]) <= .32))
        k = next((j for j in range(lo, len(path)-1) if matches(j)), None)
        if k is None:
            raise ValueError("途经点未精确落在可通行地面，请重新选点")
        via.append(k)
        if i in stops:
            park.append(k)
    return via, park


class Patrol:
    def __init__(self, path, via, stops, speeds, session, height, map_id):
        self.path = tuple(tuple(p) for p in path)
        self.via = indices(via, len(path))
        self.stops = indices(stops, len(path))
        if not set(self.stops).issubset(self.via):
            raise ValueError("停车点必须是已选途经点")
        self.speeds, self.session, self.height, self.map_id = speeds, session, height, map_id
        self.s = [0.]
        for a,b in zip(path,path[1:]):
            self.s.append(self.s[-1] + math.dist(a,b))
        self.index = self.start = 0
        self.end = (stops or [len(path)-1])[0]
        self.phase, self.stamp = 'PENDING', ''
        self.progress = self.started = 0.

    def arm(self, stamp):
        self.stamp, self.started = stamp, time.monotonic()
        self.phase = 'PENDING'

    def observe(self, pose):
        if self.phase not in ('TRACKING','REOBSERVING','PAUSING'):
            return
        p = (pose['x'],pose['y'],pose['z']-self.height)
        # Only project forward in a short ordered neighborhood. A nearby
        # parallel corridor, next storey or return leg must not skip a stop.
        best = float('inf')
        upto = min(self.end, bisect_right(self.s, self.progress+1.0))
        for i in range(self.index, upto):
            a,b = self.path[i:i+2]
            d = self.s[i+1]-self.s[i]
            if d < 1e-6:
                continue
            u = min(1.,max(0.,sum((x-y)*(z-y) for x,y,z in zip(p,a,b))/(d*d)))
            gap = math.dist(p, tuple(x+u*(y-x) for x,y in zip(a,b)))
            pos = self.s[i]+d*u
            if gap < min(best,.60) and pos <= self.progress+1.0:
                best, candidate = gap, pos
        if best < .60:
            self.progress = max(self.progress, candidate)
            self.index = min(self.end-1, bisect_right(self.s,self.progress)-1)

    def report(self, result, pose):
        if self.phase not in ('PENDING','TRACKING','REOBSERVING'):
            return
        if result == 'REACHED':
            goal = self.path[self.end]
            if (not pose or math.hypot(pose['x']-goal[0],pose['y']-goal[1]) > .25
                    or abs(pose['z']-self.height-goal[2]) > .35):
                self.phase = 'GOAL_MISSED'
            else:
                self.phase = 'SETTLING'
        else:
            self.phase = result

    def feedback(self, status):
        if self.phase in ('REACHED','GOAL_MISSED','STALLED','BLOCKED','ODOM_LOST','START_MISMATCH','CONTROL_LOST'):
            return
        if (any(status.get(k) for k in ('editor_estop','hard_estop','soft_estop')) or
                self.session and status.get('control_session') != self.session):
            self.phase = 'CONTROL_LOST'
        elif self.phase == 'PAUSING' and status.get('paused_stamp') == self.stamp and status.get('stationary'):
            self.phase = 'PAUSED'
        elif self.phase == 'SETTLING' and status.get('stationary'):
            self.index = self.end
            self.progress = self.s[self.end]
            self.phase = 'REACHED' if self.end == len(self.path)-1 else 'CHECKPOINT'
        elif self.phase == 'PENDING' and time.monotonic()-self.started > 4:
            self.phase = 'UNCONFIRMED'
        elif (self.phase in ('TRACKING','REOBSERVING') and status.get('estop_wait_new_path')
              and not status.get('waiting_for_route') and time.monotonic()-self.started > 1):
            self.phase = 'CONTROL_LOST'

    def resume(self, stamp, session, map_id):
        if (self.stamp != stamp or self.phase not in ('CHECKPOINT','PAUSED')
                or not session or session != self.session or self.map_id != map_id):
            raise ValueError("当前不能直接继续，请重新规划剩余路线")
        result = Patrol(self.path,self.via,self.stops,self.speeds,session,self.height,map_id)
        result.progress = self.progress
        result.index = result.start = self.index
        if self.phase == 'PAUSED' and self.index+1 < self.end and self.progress > self.s[self.index]+.10:
            result.start += 1
        result.end = next((k for k in self.stops if k > self.index),len(self.path)-1)
        return result

    def summary(self):
        return dict(stamp=self.stamp, phase=self.phase, speeds=self.speeds,
                    progress=round(self.progress,2), length=round(self.s[-1],2),
                    remaining=round(self.s[-1]-self.progress,2),
                    stops_passed=sum(k<=self.index for k in self.stops), stops=len(self.stops))

    def details(self):
        left = [k for k in self.via if k > self.index] + [len(self.path)-1]
        return dict(**self.summary(), waypoints=self.path, via=self.via, checkpoints=self.stops,
                    targets=[self.path[k] for k in left],
                    pending_stops=[i for i,k in enumerate(left) if k in self.stops])
