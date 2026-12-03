"""Obstacles Vision sees (cones on the rover): remember them and steer round them.

Built 11 Nov 2026 for the demo, in every phase (transit, orbit, search, the
approach, the way home). Navigation still outputs only a heading and a speed
request: this changes the heading the autopilot asks for, like the AIS rules
in colregs.py, and runs after them.

Where they are: in the base frame (odometry: heading plus distance travelled),
his call of 5 Nov 2026 ("an obstacle seen: the local frame"). It is precise
over a few metres and does not jump with the GPS, which wanders more than the
clearance we want from a cone. Each obstacle is the running mean of the
sightings that fall within merge_m of it. It counts once confirm_n frames have
seen it, so one false box does not swerve the vessel. It is forgotten when
unseen for forget_s, or sooner when it sits squarely in view at a range the
camera should see and has not been seen for gone_s (a false alarm, or a cone
someone picked up).

How it steers: the heading asked for is kept unless the straight line along it
passes a confirmed obstacle closer than clear_m within look_m ahead (and short
of the waypoint). Then the smallest turn off it, in steps, that clears every
obstacle by clear_m plus margin_m; the side is picked once (the clearer one,
starboard on a tie) and kept until the way is clear, so it does not flip from
side to side. The speed request becomes SLOW while going round. When the
original heading clears by clear_m plus margin_m, it hands back and the caller
starts a new leg from where the vessel is. If no turn up to max_turn_deg
clears, the request is STOP until something changes (no latch).

Every number in the presets is UNCONFIRMED (OPEN_ITEMS.md).
"""

import math
from dataclasses import dataclass

from arknav.guidance import SLOW, STOP, wrap180


@dataclass(frozen=True)
class ObstacleParams:
    merge_m: float          # a sighting this close to an obstacle is that obstacle
    confirm_n: int          # frames that must see it before it counts
    forget_s: float         # unseen this long: forgotten
    gone_s: float           # in plain view and unseen this long: forgotten
    view_half_deg: float    # plain view: within this of the bow ...
    view_min_m: float       # ... and between these ranges
    view_max_m: float
    clear_m: float          # the path must pass each obstacle's centre by this
    margin_m: float         # handing back needs clear_m plus this
    look_m: float           # obstacles farther ahead than this along the path do not count yet
    step_deg: float = 10.0
    max_turn_deg: float = 90.0


# Rover: the cone is about 0.27 m across (Adam's fit R 0.133 m), the rover about 0.25 m wide,
# so 0.5 m centre to path leaves about 0.25 m of air. The cone range fit holds from 0.5 to 7.9 m.
ROVER = ObstacleParams(merge_m=0.4, confirm_n=3, forget_s=30.0, gone_s=2.0, view_half_deg=45.0,
                       view_min_m=1.0, view_max_m=4.0, clear_m=0.5, margin_m=0.15, look_m=3.0)
# Sea: placeholders for a small boat against a buoy or debris.
SEA = ObstacleParams(merge_m=10.0, confirm_n=3, forget_s=600.0, gone_s=10.0, view_half_deg=45.0,
                     view_min_m=20.0, view_max_m=150.0, clear_m=30.0, margin_m=10.0, look_m=200.0)


@dataclass
class Obstacle:
    id: int
    x: float                # base frame, metres east
    y: float                # metres north
    n: int                  # frames that saw it
    first_t: float
    last_t: float
    _frames: float = None   # time of the last frame counted, so one frame counts once

    def confirmed(self, p):
        return self.n >= p.confirm_n


class ObstacleMap:
    def __init__(self, params=ROVER):
        self.params = params
        self.obstacles = []
        self._next = 1

    def reset(self):
        self.obstacles = []

    def update(self, now, sightings, x, y, heading_true, vision_alive=True):
        """Fold this tick's sightings (with .t, .bx, .by) in; forget the old. x, y, heading are the base pose now."""
        p = self.params
        for s in sightings:
            near = min(self.obstacles, key=lambda o: math.hypot(o.x - s.bx, o.y - s.by), default=None)
            if near is not None and math.hypot(near.x - s.bx, near.y - s.by) <= p.merge_m:
                k = 1.0 / (near.n + 1)
                near.x += (s.bx - near.x) * k
                near.y += (s.by - near.y) * k
                if near._frames != s.t:
                    near.n += 1
                    near._frames = s.t
                near.last_t = max(near.last_t, s.t)
            else:
                self.obstacles.append(Obstacle(self._next, s.bx, s.by, 1, s.t, s.t, s.t))
                self._next += 1
        keep = []
        for o in self.obstacles:
            unseen = now - o.last_t
            if unseen > p.forget_s:
                continue
            if vision_alive and unseen > p.gone_s and self.in_view(o, x, y, heading_true):
                continue
            keep.append(o)
        self.obstacles = keep

    def in_view(self, o, x, y, heading_true):
        if heading_true is None:
            return False
        p = self.params
        dx, dy = o.x - x, o.y - y
        rng = math.hypot(dx, dy)
        rel = wrap180(math.degrees(math.atan2(dx, dy)) - heading_true)
        return p.view_min_m <= rng <= p.view_max_m and abs(rel) <= p.view_half_deg

    def confirmed(self):
        return [o for o in self.obstacles if o.confirmed(self.params)]

    def snapshot(self, x=None, y=None):
        out = []
        for o in self.obstacles:
            d = {"id": o.id, "x": o.x, "y": o.y, "frames": o.n, "confirmed": o.confirmed(self.params),
                 "last_t": o.last_t}
            if x is not None:
                d["range_m"] = math.hypot(o.x - x, o.y - y)
            out.append(d)
        return out


def passing(x, y, heading_true, obstacles, look_m, upto_m=math.inf):
    """How close the straight line from (x, y) along heading_true passes the nearest obstacle
    ahead of us within look_m (and upto_m, the waypoint); inf when none is ahead."""
    h = math.radians(heading_true)
    ux, uy = math.sin(h), math.cos(h)
    worst = math.inf
    for o in obstacles:
        dx, dy = o.x - x, o.y - y
        along = dx * ux + dy * uy
        if along <= 0.0 or along > min(look_m, upto_m):
            continue
        worst = min(worst, abs(dx * uy - dy * ux))
    return worst


class Dodge:
    """Applied to each AUTO NavCommand that asks for a heading, after the AIS rules."""

    def __init__(self, params=ROVER):
        self.params = params
        self.clear()

    def clear(self):
        self.action = None        # None, "around" (a turn), "blocked" (stop)
        self.side = None          # +1 starboard, -1 port
        self.heading = None
        self.turn_deg = None
        self.resumed = False      # set on the tick it hands back: the caller builds a new leg

    def apply(self, cmd, x, y, heading_true, obstacles, alert, upto_m=math.inf):
        """Change cmd for the obstacles (base frame, the vessel at x, y). Returns cmd."""
        p = self.params
        self.resumed = False
        want = cmd.heading_cmd_deg_true
        if want is None or cmd.speed_request == STOP or not obstacles:
            if self.action is not None and not obstacles:
                alert("info", "obstacle_clear", "obstacle gone; back on the route")
                self.clear()
                self.resumed = True
            return cmd
        straight = passing(x, y, want, obstacles, p.look_m, upto_m)
        if self.action is None and straight >= p.clear_m:
            return cmd
        if self.action is not None and straight >= p.clear_m + p.margin_m:
            alert("info", "obstacle_clear", "past the obstacle; back on the route")
            self.clear()
            self.resumed = True
            return cmd
        need = p.clear_m + p.margin_m
        sides = (self.side,) if self.side is not None else self._pick_side(x, y, want, obstacles, upto_m)
        for side in sides:
            a = p.step_deg
            while a <= p.max_turn_deg + 1e-9:
                h = (want + side * a) % 360.0
                if passing(x, y, h, obstacles, p.look_m, upto_m) >= need:
                    if self.action != "around":
                        word = "starboard" if side > 0 else "port"
                        alert("warn", "obstacle_around", f"obstacle ahead: going round it to {word}")
                    self.action, self.side, self.heading, self.turn_deg = "around", side, h, a
                    cmd.heading_cmd_deg_true = h
                    cmd.heading_error_deg = None if heading_true is None else wrap180(h - heading_true)
                    cmd.speed_request = SLOW
                    return cmd
                a += p.step_deg
        if self.action != "blocked":
            alert("warn", "obstacle_blocked", "obstacle ahead and no way round it; stopped")
        self.action, self.heading, self.turn_deg = "blocked", None, None
        cmd.speed_request = STOP
        return cmd

    def _pick_side(self, x, y, want, obstacles, upto_m):
        """Starboard and port in the order to try: the side whose smallest turn passes wider first."""
        p = self.params
        a = p.step_deg
        while a <= p.max_turn_deg + 1e-9:
            stbd = passing(x, y, (want + a) % 360.0, obstacles, p.look_m, upto_m)
            port = passing(x, y, (want - a) % 360.0, obstacles, p.look_m, upto_m)
            if max(stbd, port) >= p.clear_m + p.margin_m:
                return (1, -1) if stbd >= port else (-1, 1)
            a += p.step_deg
        return (1, -1)

    def snapshot(self):
        return {"action": self.action, "side": None if self.side is None else ("starboard" if self.side > 0 else "port"),
                "heading_deg_true": self.heading, "turn_deg": self.turn_deg}
