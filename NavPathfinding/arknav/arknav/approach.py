"""Capsule approach: home on the capsule by the camera's bearing and stop short of it.

The first build of the approach and handoff rows in NEXT.md (decided 3 Nov
2026), started from the helm page. Changed 5 Nov 2026 after the first floor
runs ended with the capsule off to one side: the heading is now the bearing
Vision sees the capsule at (the newest sighting), so the capsule stays in the
middle of the frame and is not lost, instead of a map point that gyro drift
moves. The speed request comes from the range: CRUISE, SLOW inside slow_m of
the standoff, then STOP at the standoff while still turning to face it
(handoff). In handoff, a capsule that moves rearm_m past the standoff starts
the approach again (his call 5 Nov 2026).

Interim reactions (OPEN_ITEMS.md): during the approach a lost track or silent
Vision stops the vessel with a latch. The plan is that a lost track goes back
to the last known position and searches; that waits for the mission phase layer.

Navigation still outputs only a heading and a speed request (and a waypoint for
the record): how the vessel turns to face while stopped is the vessel side's.
"""

import math
from dataclasses import dataclass, replace

from arknav.guidance import CRUISE, SLOW, STOP

APPROACH, HANDOFF = "approach", "handoff"


@dataclass(frozen=True)
class ApproachParams:
    standoff_m: float = 0.5      # stop this far from the capsule (UNCONFIRMED); 0 drives up to it
    slow_m: float = 0.6          # SLOW when this close to the standoff
    rearm_m: float = 0.30        # in handoff, the capsule this much past the standoff approaches again
    fresh_s: float = 0.6         # a sighting newer than this gives the bearing; older uses the track


def standoff_point(x, y, cx, cy, standoff_m):
    """The point standoff_m short of the capsule on the line from the vessel; None if already inside."""
    dx, dy = cx - x, cy - y
    d = math.hypot(dx, dy)
    if d <= standoff_m or d == 0:
        return None
    k = (d - standoff_m) / d
    return x + dx * k, y + dy * k


class Approach:
    def __init__(self, params=ApproachParams()):
        self.params = params
        self.state = None        # None, approach, handoff
        self.target_xy = None    # the standoff point on the map, for the record
        self.range_m = None
        self.bearing_true = None
        self.reason = None       # why the last approach ended

    @property
    def active(self):
        return self.state == APPROACH

    def start(self, standoff_m=None):
        """standoff_m, when given, is kept for this and later approaches."""
        if standoff_m is not None:
            self.params = replace(self.params, standoff_m=standoff_m)
        self.reason = None
        self.state = APPROACH

    def where(self, now, x, y, capsule):
        """Range and bearing true to the capsule: the newest sighting when fresh, else the track."""
        last = capsule.last
        if last is not None and capsule.last_t is not None and now - capsule.last_t <= self.params.fresh_s:
            return last.range_m, last.bearing_true
        dx, dy = capsule.x - x, capsule.y - y
        return math.hypot(dx, dy), math.degrees(math.atan2(dx, dy)) % 360.0

    def steer(self, now, x, y, capsule):
        """(heading true, speed request) this tick, with the capsule tracked."""
        p = self.params
        rng, brg = self.where(now, x, y, capsule)
        self.range_m, self.bearing_true = rng, brg
        self.target_xy = standoff_point(x, y, capsule.x, capsule.y, p.standoff_m) or (x, y)
        gap = rng - p.standoff_m
        if self.state == APPROACH and gap <= 0:
            self.state = HANDOFF
        elif self.state == HANDOFF and gap > p.rearm_m:
            self.state = APPROACH
        if self.state == HANDOFF:
            return brg, STOP
        return brg, SLOW if gap <= p.slow_m else CRUISE

    def end(self, reason):
        self.state, self.reason = None, reason

    def snapshot(self):
        return {"state": self.state, "standoff_m": self.params.standoff_m, "target_xy": self.target_xy,
                "capsule_range_m": self.range_m, "capsule_bearing_true": self.bearing_true,
                "ended": self.reason}
