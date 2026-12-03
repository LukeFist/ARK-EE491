"""The mission: the phases of a recovery run, in order, on top of guidance and the approach.

His mission flow of 5 Nov 2026 (Ben agreed), built 10 Nov 2026:

    transit   to the drop point (Point Nemo), on the route given
    orbit     circles the drop point, clockwise, until the operator says the capsule is down
    search    an expanding square around where the capsule came down
    approach  a capsule track seen in orbit or search: the capsule approach (approach.py) takes over
    handoff   stopped at the standoff facing the capsule; the only manual step is getting it aboard
    return    home, once the operator says the capsule is aboard
    arrived   home; speed request stop

Operator steps: start (drop point, optional home), "dropped" (optionally with
where, e.g. a KRUPS fix), "aboard", cancel. Everything else moves on by itself.

Vision in each phase follows the 3 Nov table in NEXT.md: transit logs a
capsule and does not divert; orbit and search start the approach on a capsule
track; return ignores it. Out of sight during the approach, the vessel goes back
and looks where the capsule was last seen (approach.py); only if it is not
there does it search a small square around that spot. A capsule seen in transit
and still remembered at the drop point is looked for there first (18 Nov 2026,
the orchestrator's default, OPEN_ITEMS.md); the orbit starts if nothing is
there. Silent Vision stops the vessel (the approach's latch).

Navigation still outputs only waypoints, a heading and a speed request: every
phase is a route handed to guidance.py, or the approach's heading. The mission
holds no clock of its own; the caller ticks it. Nothing here moves while the
helm is latched or under manual control: the phase waits, and carries on once
the autopilot has the helm again.

Every number in the presets is UNCONFIRMED (OPEN_ITEMS.md).
"""

import math
from dataclasses import dataclass

from arknav.frames import M_PER_DEG_LAT

TRANSIT, ORBIT, SEARCH, APPROACH, HANDOFF, RETURN, ARRIVED = (
    "transit", "orbit", "search", "approach", "handoff", "return", "arrived")


@dataclass(frozen=True)
class MissionParams:
    orbit_radius_m: float       # circle around the drop point
    orbit_points: int           # waypoints on the circle
    search_spacing_m: float     # expanding square: distance between passes, about twice what the camera finds reliably
    search_radius_m: float      # how far out the square goes; must cover the GPS error
    reacquire_radius_m: float   # the small square after a lost capsule track


# Every number here is UNCONFIRMED, see OPEN_ITEMS.md.
# Odometry on the floor: centimetre position, short distances.
ROVER = MissionParams(orbit_radius_m=1.0, orbit_points=8, search_spacing_m=1.0, search_radius_m=3.0,
                      reacquire_radius_m=1.0)
# GPS outdoors: arrival 3 m and the fix 8 to 9 m off on 5 Nov; Vision ranges to 7.8 m.
# orbit_points 12 (was 8, 18 Nov 2026): on 8 points each corner is a 45 deg turn, past the rover drive's
# 40 deg turn in place threshold, so the rover pivoted at every corner (scene simulator: 8 pivots a lap,
# 7 with GPS wander). 12 points make 30 deg corners: 2 to 3 pivots a lap with GPS wander, still at cruise.
# 16 points (22.5 deg) were no better with GPS wander: legs of 3.9 m are shorter than the GPS error.
ROVER_GPS = MissionParams(orbit_radius_m=10.0, orbit_points=12, search_spacing_m=6.0, search_radius_m=9.0,
                          reacquire_radius_m=6.0)
# The 17 Nov preset, with --dodge legacy (its drive turns in place past 20 deg anyway, and slows at every waypoint).
ROVER_GPS_LEGACY = MissionParams(orbit_radius_m=10.0, orbit_points=8, search_spacing_m=6.0, search_radius_m=9.0,
                                 reacquire_radius_m=6.0)
SEA = MissionParams(orbit_radius_m=200.0, orbit_points=12, search_spacing_m=20.0, search_radius_m=200.0,
                    reacquire_radius_m=40.0)


def move(lat, lon, east_m, north_m):
    """The point east_m and north_m from (lat, lon), flat at that latitude."""
    return (lat + north_m / M_PER_DEG_LAT,
            lon + east_m / (M_PER_DEG_LAT * max(math.cos(math.radians(lat)), 1e-9)))


def orbit_route(centre, radius_m, n, start=None):
    """n waypoints on a circle round centre, clockwise (right hand turns), from the one nearest start."""
    lat, lon = centre
    first = 0
    if start is not None:
        dn = (start[0] - lat) * M_PER_DEG_LAT
        de = (start[1] - lon) * M_PER_DEG_LAT * math.cos(math.radians(lat))
        if dn or de:
            first = round((math.degrees(math.atan2(de, dn)) % 360.0) / (360.0 / n)) % n
    pts = []
    for k in range(n):
        b = math.radians((first + k + 1) * 360.0 / n)    # the next point round, not the one we are at
        pts.append(move(lat, lon, radius_m * math.sin(b), radius_m * math.cos(b)))
    return pts


def expanding_square(centre, spacing_m, radius_m):
    """Expanding square search from centre: legs north, east, south, west of 1, 1, 2, 2, 3, 3 ... spacings,
    until it has been radius_m out on all four sides. The first waypoint is the centre itself."""
    lat, lon = centre
    pts = [centre]
    e = n = 0.0
    lo_e = hi_e = lo_n = hi_n = 0.0
    dirs = [(0, 1), (1, 0), (0, -1), (-1, 0)]
    k = 0
    while min(-lo_e, hi_e, -lo_n, hi_n) < radius_m - 1e-9:
        length = spacing_m * (k // 2 + 1)
        de, dn = dirs[k % 4]
        e, n = e + de * length, n + dn * length
        lo_e, hi_e, lo_n, hi_n = min(lo_e, e), max(hi_e, e), min(lo_n, n), max(hi_n, n)
        pts.append(move(lat, lon, e, n))
        k += 1
    return pts


class Mission:
    """The phase and what each phase asks for. The station calls tick() every helm tick."""

    def __init__(self, params=ROVER):
        self.params = params
        self.phase = None
        self.drop = None          # (lat, lon) the transit goes to and the orbit circles
        self.home = None
        self.transit = []         # waypoints before the drop point
        self.search_centre = None
        self.capsule_at = None    # (lat, lon) where the capsule was last placed
        self.laps = 0             # orbits or search passes completed in this phase
        self.capsule_logged = False
        self.look_first = False   # the approach came from a transit sighting: orbit, not search, if nothing is there
        self.ended = None         # why the last mission ended

    @property
    def active(self):
        return self.phase is not None

    def start(self, drop, home, transit=()):
        self.drop, self.home, self.transit = tuple(drop), tuple(home), [tuple(w) for w in transit]
        self.phase, self.search_centre, self.capsule_at = TRANSIT, None, None
        self.laps, self.capsule_logged, self.ended, self.look_first = 0, False, None, False
        return self.transit + [self.drop]

    def orbit(self, here):
        self.phase, self.laps = ORBIT, 0
        return orbit_route(self.drop, self.params.orbit_radius_m, self.params.orbit_points, here)

    def search(self, centre, radius_m=None):
        self.phase, self.laps = SEARCH, 0
        self.search_centre = tuple(centre)
        return expanding_square(self.search_centre, self.params.search_spacing_m,
                                radius_m or self.params.search_radius_m)

    def go_home(self):
        self.phase = RETURN
        return [self.home]

    def end(self, reason):
        self.phase, self.ended = None, reason

    def snapshot(self):
        return {"phase": self.phase, "drop": self.drop, "home": self.home,
                "search_centre": self.search_centre, "capsule_at": self.capsule_at,
                "laps": self.laps, "ended": self.ended,
                "orbit_radius_m": self.params.orbit_radius_m,
                "search_spacing_m": self.params.search_spacing_m,
                "search_radius_m": self.params.search_radius_m}
