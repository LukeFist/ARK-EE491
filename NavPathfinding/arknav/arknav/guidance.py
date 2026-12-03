"""Navigation: from where we are to the next waypoint, as a heading and a speed request.

Written for the boat at sea. It takes a Fix (what the sensors say about us)
and a route of lat/lon waypoints, and gives back a NavCommand: the waypoint,
the heading to hold in degrees true, and one of three speed requests. How the
vessel makes that heading and speed (one propeller or two, thrust, rudder) is
the vessel side's business: the partner team on the boat, vessel.py and
rover.py in this project.

Decided with the team on 20 Oct 2026. Steering is line of sight along the leg
from where the waypoint was set to the waypoint, so the cross track error is
the deviation data ER13 alerts on. A waypoint is done when the vessel gets
inside the accept radius, or crosses the line square to the leg at the
waypoint within the pass radius. Crossing it farther out builds a new leg
from where the vessel is. Either way the next leg starts from where the
vessel actually is: no arcing back to hit a waypoint exactly.
"""

import math
from dataclasses import dataclass

from arknav.frames import M_PER_DEG_LAT

# Speed requests: the whole vocabulary. What they mean in m/s is the vessel's business.
STOP = "stop"       # make no way
SLOW = "slow"       # the lowest speed at which the vessel still steers
CRUISE = "cruise"   # normal transit speed

AUTO, MANUAL, STOPPED = "AUTO", "MANUAL", "STOPPED"


def range_bearing(lat1, lon1, lat2, lon2):
    """Metres and degrees true from the first position to the second.

    FLAT MATH, a prototype choice (OPEN_ITEMS.md): a flat step at the mean
    latitude. Good to well under 1% over a few kilometres; wrong over ocean
    transit distances. This is the one function to replace with great circle
    math, so nothing else here assumes flatness.
    """
    mean_lat = math.radians((lat1 + lat2) / 2.0)
    dlon = (lon2 - lon1 + 180.0) % 360.0 - 180.0
    east = dlon * M_PER_DEG_LAT * math.cos(mean_lat)
    north = (lat2 - lat1) * M_PER_DEG_LAT
    return math.hypot(east, north), math.degrees(math.atan2(east, north)) % 360.0


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def offset(lat1, lon1, lat2, lon2):
    """Metres east and north of the first position to the second, through range_bearing."""
    rng, brg = range_bearing(lat1, lon1, lat2, lon2)
    return rng * math.sin(math.radians(brg)), rng * math.cos(math.radians(brg))


@dataclass
class Fix:
    lat: float
    lon: float
    heading_true: float   # degrees true, where the bow points; None when unknown
    yaw_rate: float       # rad/s, positive turning left
    sog: float            # m/s
    t: float = None       # when it was measured, on the caller's clock; None means now


@dataclass
class NavCommand:
    """What Navigation hands the vessel side every tick, in every mode."""
    mode: str                          # AUTO, MANUAL, STOPPED
    speed_request: str = None          # STOP, SLOW, CRUISE; None in MANUAL
    heading_cmd_deg_true: float = None  # heading to hold; None when nothing is asked
    heading_error_deg: float = None    # heading_cmd minus measured, starboard positive; None if unknown
    waypoint: tuple = None             # (lat, lon) the heading leads to
    waypoint_index: int = None
    waypoint_count: int = 0
    drive: dict = None                 # MANUAL only, rover path only: {"thrust", "steer"}
    seq: int = 0
    timestamp_utc: str = None

    def to_dict(self):
        return {
            "seq": self.seq, "timestamp_utc": self.timestamp_utc, "mode": self.mode,
            "speed_request": self.speed_request,
            "heading_cmd_deg_true": self.heading_cmd_deg_true,
            "heading_error_deg": self.heading_error_deg,
            "waypoint": None if self.waypoint is None else {"lat": self.waypoint[0], "lon": self.waypoint[1]},
            "waypoint_index": self.waypoint_index, "waypoint_count": self.waypoint_count,
            "drive": self.drive,
        }


@dataclass
class GuidanceParams:
    lookahead_m: float       # line of sight distance along the leg
    accept_radius_m: float   # inside this the waypoint is reached
    pass_radius_m: float     # crossing the perpendicular inside this counts as passed
    freeze_radius_m: float   # inside this the heading holds the leg course
    slow_radius_m: float     # inside this the speed request is SLOW
    slow_every_waypoint: bool = False   # True: SLOW before every waypoint, not only the last (before 18 Nov)


# Every number here is UNCONFIRMED, see OPEN_ITEMS.md.
ROVER = GuidanceParams(lookahead_m=1.0, accept_radius_m=0.10, pass_radius_m=0.40,
                       freeze_radius_m=0.30, slow_radius_m=0.60)
# The rover steering by GPS (about 2 m error) instead of wheel odometry (centimetres):
# the lookahead is several times the GPS error so the heading does not chase it.
# slow_radius_m 3.5 (was 6.0, 18 Nov 2026): the rover coasts 7 cm from cruise (21 Oct), so with
# a 3 m arrival radius slowing 3 m early only cost time (25 s at 0.12 m/s on 17 Nov).
ROVER_GPS = GuidanceParams(lookahead_m=8.0, accept_radius_m=3.0, pass_radius_m=6.0,
                           freeze_radius_m=4.0, slow_radius_m=3.5)
# Yesterday's GPS preset, restored by the helm's --dodge legacy.
ROVER_GPS_LEGACY = GuidanceParams(lookahead_m=8.0, accept_radius_m=3.0, pass_radius_m=6.0,
                                  freeze_radius_m=4.0, slow_radius_m=6.0, slow_every_waypoint=True)
ROVER_LEGACY = GuidanceParams(lookahead_m=1.0, accept_radius_m=0.10, pass_radius_m=0.40,
                              freeze_radius_m=0.30, slow_radius_m=0.60, slow_every_waypoint=True)
SEA = GuidanceParams(lookahead_m=25.0, accept_radius_m=10.0, pass_radius_m=30.0,
                     freeze_radius_m=15.0, slow_radius_m=50.0)


@dataclass
class Leg:
    start: tuple   # (lat, lon)
    end: tuple

    def __post_init__(self):
        self.length_m, self.course_deg = range_bearing(*self.start, *self.end)

    def frame(self, lat, lon):
        """Along track and cross track metres of a position; cross track positive to starboard."""
        east, north = offset(*self.start, lat, lon)
        c = math.radians(self.course_deg)
        along = east * math.sin(c) + north * math.cos(c)
        cross = east * math.cos(c) - north * math.sin(c)
        return along, cross


@dataclass
class Events:
    """What happened on the last update, for the progress monitor."""
    passed: bool = False
    reached: bool = False
    replan: bool = False
    miss_m: float = None


class Guidance:
    def __init__(self, params=ROVER):
        self.params = params
        self.route = []         # [(lat, lon), ...]
        self.index = None
        self.leg = None
        self.status = "idle"    # idle, underway, arrived
        self.range_m = None
        self.bearing_deg_true = None
        self.cross_track_m = None
        self.last_miss_m = None
        self.events = Events()
        self.loose = False      # a pattern (orbit, search): crossing a waypoint's line passes it at any distance

    @property
    def target(self):
        """The current waypoint, or None."""
        return None if self.index is None else self.route[self.index]

    def set_route(self, waypoints, fix, loose=False):
        """loose: the route is a pattern (mission orbit or search), where the points only shape the
        path, so crossing a waypoint's line counts as passing it however far out."""
        self.loose = loose
        self.route = [(float(a), float(b)) for a, b in waypoints]
        self.index = 0 if self.route else None
        self.status = "underway" if self.route else "idle"
        self.last_miss_m = None
        self.rebuild(fix)

    def set_target(self, lat, lon, fix):
        self.set_route([(lat, lon)], fix)

    def clear(self):
        self.route, self.index, self.leg, self.status = [], None, None, "idle"
        self.range_m = self.bearing_deg_true = self.cross_track_m = None

    def rebuild(self, fix):
        """New leg from where the vessel is to the current waypoint."""
        if self.target is not None and self.status == "underway":
            self.leg = Leg((fix.lat, fix.lon), self.target)

    def _advance(self, fix):
        if self.index + 1 < len(self.route):
            self.index += 1
            self.rebuild(fix)
        else:
            self.status = "arrived"

    def update(self, fix):
        p = self.params
        self.events = Events()
        if self.target is None:
            return NavCommand(AUTO, STOP)
        if self.status == "underway":
            self.range_m, self.bearing_deg_true = range_bearing(fix.lat, fix.lon, *self.target)
            along, self.cross_track_m = self.leg.frame(fix.lat, fix.lon)
            beyond = along >= self.leg.length_m
            if self.range_m <= p.accept_radius_m:
                self.events.reached, self.events.miss_m = True, self.range_m
            elif beyond and (self.loose or self.range_m <= p.pass_radius_m):
                self.events.passed, self.events.miss_m = True, self.range_m
            elif beyond:
                self.events.replan = True
                self.rebuild(fix)
                along, self.cross_track_m = 0.0, 0.0
            if self.events.miss_m is not None:
                self.last_miss_m = self.events.miss_m
                self._advance(fix)
                if self.status == "underway":
                    return self.update_heading(fix)
        if self.status == "arrived":
            return NavCommand(AUTO, STOP, waypoint=self.route[-1],
                              waypoint_index=self.index, waypoint_count=len(self.route))
        return self.update_heading(fix)

    def update_heading(self, fix):
        p = self.params
        self.range_m, self.bearing_deg_true = range_bearing(fix.lat, fix.lon, *self.target)
        if self.leg.length_m < 1e-6:
            heading = self.bearing_deg_true
        elif self.range_m <= p.freeze_radius_m:
            _, self.cross_track_m = self.leg.frame(fix.lat, fix.lon)
            heading = self.leg.course_deg
        else:
            _, self.cross_track_m = self.leg.frame(fix.lat, fix.lon)
            heading = self.leg.course_deg + math.degrees(math.atan2(-self.cross_track_m, p.lookahead_m))
        heading %= 360.0
        error = None if fix.heading_true is None else wrap180(heading - fix.heading_true)
        # SLOW only before the waypoint where the vessel will stop: the last one of a route that is
        # not a pattern. Waypoints passed on the way are passed at cruise (18 Nov 2026).
        last = p.slow_every_waypoint or (self.index == len(self.route) - 1 and not self.loose)
        speed = SLOW if last and self.range_m <= p.slow_radius_m else CRUISE
        return NavCommand(AUTO, speed, heading, error, self.target, self.index, len(self.route))
