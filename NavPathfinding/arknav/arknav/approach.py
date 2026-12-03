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

Silent Vision during the approach stops the vessel with a latch.

Out of sight (18 Nov 2026, his note of 17 Nov: "it kind of remembers where the
capsule was last seen ... and then it could look there again"): vision.py drops
its track 5 s after the last sighting, but CapsuleMemory keeps the last known
position for keep_s (90 s on the rover). While it is fresh, losing the track does
not end the approach: the vessel heads for the remembered spot at cruise (going
round any obstacle on the way, like any other heading), and once within look_m it
stops, faces the spot and looks for look_s. A sighting that forms a track again
carries the approach on as normal. Only after looking at the spot from inside
look_m with nothing seen, or once the memory is older than keep_s, is the capsule
lost: in a mission that starts the small search around the remembered spot, on
its own it is a latched stop. In handoff, out of sight, the vessel holds still
facing the remembered spot.

Navigation still outputs only a heading and a speed request (and a waypoint for
the record): how the vessel turns to face while stopped is the vessel side's.
"""

import math
from dataclasses import dataclass, replace

from arknav.guidance import CRUISE, SLOW, STOP, wrap180

APPROACH, HANDOFF = "approach", "handoff"


@dataclass(frozen=True)
class ApproachParams:
    standoff_m: float = 0.5      # stop this far from the capsule (UNCONFIRMED); 0 drives up to it
    slow_m: float = 0.6          # SLOW when this close to the standoff
    rearm_m: float = 0.30        # in handoff, the capsule this much past the standoff approaches again
    fresh_s: float = 0.6         # a sighting newer than this gives the bearing; older uses the track


@dataclass(frozen=True)
class MemoryParams:
    keep_s: float = 90.0         # the last known capsule position is kept this long after the last sighting
    seen_s: float = 1.0          # a sighting this recent means Vision is seeing it now
    look_m: float = 5.0          # close enough that the camera should see the remembered spot
    look_s: float = 6.0          # how long to face the spot and look before declaring the capsule lost
    face_deg: float = 15.0       # facing the spot: within this of its bearing


# Rover outdoors (GPS presets): 90 s. Odometry is good to 3 to 6% of the distance driven (encoders, 20 and 21 Oct) and the
# Pixhawk heading wandered up to 13 deg in 40 s after turns (17 Nov). In 90 s at 0.30 m/s (27 m)
# that is 1 to 2 m of error on a spot 5 m off, well inside the camera's view (50 deg each side,
# about 4 m wide at 5 m). look_m 5 m: inside the capsule fit (7.8 m) with margin; look_s 6 s:
# about 60 processed frames, ten times what the persistence rule needs to form a track.
ROVER_MEMORY = MemoryParams()
# Rover on the floor (odometry presets: a 1 m orbit, a camera test range of 3 m).
FLOOR_MEMORY = MemoryParams(keep_s=90.0, seen_s=1.0, look_m=1.5, look_s=5.0, face_deg=15.0)
SEA_MEMORY = MemoryParams(keep_s=300.0, seen_s=2.0, look_m=100.0, look_s=20.0, face_deg=15.0)


class CapsuleMemory:
    """Where the capsule was last seen, kept apart from whether Vision sees it now.

    Positions are in the base frame (odometry), like the obstacles: steady over the
    distances of an approach, and not moved by the GPS wandering. update() is given the
    capsule track each tick; the memory keeps the last track position for keep_s
    after the last sighting (vision.py drops its track after lost_s, 5 s).
    """

    def __init__(self, params=ROVER_MEMORY):
        self.params = params
        self.clear()

    def clear(self):
        self.bx = self.by = None
        self.last_t = None          # helm clock of the last sighting
        self.far = False

    def update(self, capsule):
        """capsule: vision's Capsule (track bx, by and last_t), or None."""
        if capsule is not None and capsule.bx is not None and capsule.last_t is not None:
            self.bx, self.by, self.last_t, self.far = capsule.bx, capsule.by, capsule.last_t, capsule.far

    @property
    def known(self):
        return self.bx is not None

    def age(self, now):
        return None if self.last_t is None else now - self.last_t

    def fresh(self, now):
        return self.known and self.age(now) <= self.params.keep_s

    def seen(self, now):
        return self.known and self.age(now) <= self.params.seen_s

    def range_bearing(self, bx, by):
        """Range and bearing (degrees, base frame) from (bx, by) to the remembered spot."""
        dx, dy = self.bx - bx, self.by - by
        return math.hypot(dx, dy), math.degrees(math.atan2(dx, dy)) % 360.0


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
        self.mode = None         # while out of sight: "recall" (heading for the remembered spot) or "look"
        self.look_since = None   # when the look at the remembered spot began (facing it)

    @property
    def active(self):
        return self.state == APPROACH

    def start(self, standoff_m=None):
        """standoff_m, when given, is kept for this and later approaches."""
        if standoff_m is not None:
            self.params = replace(self.params, standoff_m=standoff_m)
        self.reason = None
        self.state = APPROACH
        self.mode = self.look_since = None

    def where(self, now, x, y, capsule, track_rb=None):
        """Range and bearing true to the capsule: the newest sighting when fresh, else the track.
        track_rb, when given, is the track's (range, bearing true) worked out by the caller in the base
        frame (odometry), which a GPS jump does not move; else it is taken from the track and (x, y)."""
        last = capsule.last
        if last is not None and capsule.last_t is not None and now - capsule.last_t <= self.params.fresh_s:
            return last.range_m, last.bearing_true
        if track_rb is not None:
            return track_rb
        dx, dy = capsule.x - x, capsule.y - y
        return math.hypot(dx, dy), math.degrees(math.atan2(dx, dy)) % 360.0

    def steer(self, now, x, y, capsule, track_rb=None):
        """(heading true, speed request) this tick, with the capsule tracked."""
        p = self.params
        rng, brg = self.where(now, x, y, capsule, track_rb)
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

    def recall(self, now, rng, brg, heading_true, mem):
        """Out of sight, with a fresh memory: (heading true, speed request) toward the remembered spot,
        rng metres off on bearing brg; or None once the look there has found nothing."""
        self.range_m, self.bearing_true = rng, brg
        if rng > mem.look_m and self.look_since is None:
            self.mode = "recall"
            return brg, CRUISE
        self.mode = "look"
        facing = heading_true is not None and abs(wrap180(brg - heading_true)) <= mem.face_deg
        if facing and self.look_since is None:
            self.look_since = now
        if self.look_since is not None and now - self.look_since >= mem.look_s:
            return None
        return brg, STOP

    def in_sight(self):
        """A track again: back to the normal approach. True if it had been out of sight."""
        was = self.mode is not None
        self.mode = self.look_since = None
        return was

    def end(self, reason):
        self.state, self.reason = None, reason
        self.mode = self.look_since = None

    def snapshot(self):
        return {"state": self.state, "standoff_m": self.params.standoff_m, "target_xy": self.target_xy,
                "capsule_range_m": self.range_m, "capsule_bearing_true": self.bearing_true,
                "ended": self.reason, "out_of_sight": self.mode}
