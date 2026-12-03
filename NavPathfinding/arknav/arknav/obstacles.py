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

Two ways round, picked by the helm's --dodge flag (18 Nov 2026):

    smooth (default)  PassPlanner: plans a path round the obstacle once and keeps to it
    legacy            Dodge: the 11 Nov heading search above, with ROVER_LEGACY

The smooth way, built after the 17 Nov outdoor runs ("a really careful little
robot"): when a confirmed obstacle blocks the line ahead (up to look_m, several
metres, so the turn is small), it picks a side once and places a pass point
abeam of the obstacle at clear_m plus margin_m (two points, at the near and far
ends, for a cluster or a long obstacle). The vessel runs a leg to the pass
point, then back to the route, and hands back to guidance as soon as the
straight line to the waypoint is clear. The path is followed by line of sight
along its legs, so the heading asked for changes smoothly and only at the pass
points. It is replanned (same side when that side still works) only when a
planned obstacle's estimate moves more than replan_m, a new obstacle sits in
the path, or a planned obstacle is gone. The speed request stays what guidance
asked for (cruise in transit) unless a leg turns more than tight_turn_deg off
the route, which only happens when an obstacle is found late and close. STOP
only when neither side clears within max_offset_m of the route.

The map's gating (smooth preset), from the 17 Nov recordings: only sightings
at ranges the cone range fit covers (range_min_m to range_max_m) are used; a
sighting joins an obstacle within merge_m plus merge_frac of its range (the
range error grows with range); the obstacle's position weights each sighting
by 1 / range squared, so the far sightings, whose range read about 20% short at
6 to 7 m, fade as the vessel closes; it counts after confirm_n frames.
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
    margin_m: float         # handing back needs clear_m plus this; the smooth plan passes at clear_m plus this
    look_m: float           # obstacles farther ahead than this along the path do not count yet
    step_deg: float = 10.0
    max_turn_deg: float = 90.0
    # The map's gating. The defaults are the 11 Nov behaviour (legacy).
    range_min_m: float = 0.0        # sightings nearer than this are not used
    range_max_m: float = math.inf   # nor farther than this
    merge_frac: float = 0.0         # the merge distance grows by this fraction of the sighting's range
    weight_by_range: bool = False   # position: weight each sighting by 1 / range squared
    # The smooth planner (PassPlanner) only.
    replan_m: float = 0.2           # a planned obstacle's estimate moving this far replans
    tight_turn_deg: float = 30.0    # a leg this far off the route asks for SLOW
    max_offset_m: float = 3.0       # neither side clears within this of the route: STOP
    path_lookahead_m: float = 1.5   # line of sight distance along the plan's legs
    two_point_m: float = 0.5        # obstacles spread farther than this along the route get two pass points
    rejoin_min_m: float = 1.5       # the rejoin point is at least this far past the last pass point
    goal_move_m: float = 2.0        # the waypoint moving this far (a new waypoint) drops the plan and starts again


# Rover: the cone is about 0.27 m across (Adam's fit R 0.133 m), the rover about 0.25 m wide,
# so 0.5 m centre to path leaves about 0.25 m of air. The cone range fit holds from 0.5 to 7.9 m.
# Yesterday's numbers (11 Nov), restored by --dodge legacy.
ROVER_LEGACY = ObstacleParams(merge_m=0.4, confirm_n=3, forget_s=30.0, gone_s=2.0, view_half_deg=45.0,
                              view_min_m=1.0, view_max_m=4.0, clear_m=0.5, margin_m=0.15, look_m=3.0)
# Smooth (18 Nov). From the 17 Nov recordings: placed positions of a fixed object scattered
# 0.10 m (median) and 0.24 m (90%) at 1.5 to 3.5 m while driving; real objects were seen in
# nearly every processed frame (about 13 a second), so 5 frames cost under half a second.
# Planned pass 0.75 m from the cone's centre (2.5 ft): 0.25 m of margin covers one replan
# step (replan_m 0.2) of the estimate creeping toward the path. look_m 6 m: inside the
# fit's 7.9 m, so a cone on the line costs a turn of about 7 deg.
ROVER = ObstacleParams(merge_m=0.4, confirm_n=5, forget_s=30.0, gone_s=2.0, view_half_deg=45.0,
                       view_min_m=1.0, view_max_m=4.0, clear_m=0.5, margin_m=0.25, look_m=6.0,
                       range_min_m=0.5, range_max_m=7.9, merge_frac=0.1, weight_by_range=True,
                       replan_m=0.2, tight_turn_deg=30.0, max_offset_m=3.0, path_lookahead_m=1.5,
                       two_point_m=0.5, rejoin_min_m=1.5, goal_move_m=2.0)
# Sea: placeholders for a small boat against a buoy or debris, scaled the same way.
SEA = ObstacleParams(merge_m=10.0, confirm_n=5, forget_s=600.0, gone_s=10.0, view_half_deg=45.0,
                     view_min_m=20.0, view_max_m=150.0, clear_m=30.0, margin_m=15.0, look_m=300.0,
                     range_min_m=5.0, range_max_m=500.0, merge_frac=0.1, weight_by_range=True,
                     replan_m=10.0, tight_turn_deg=30.0, max_offset_m=300.0, path_lookahead_m=50.0,
                     two_point_m=30.0, rejoin_min_m=100.0, goal_move_m=50.0)


@dataclass
class Obstacle:
    id: int
    x: float                # base frame, metres east
    y: float                # metres north
    n: int                  # frames that saw it
    first_t: float
    last_t: float
    _frames: float = None   # time of the last frame counted, so one frame counts once
    w: float = 0.0          # sum of the sightings' weights (weight_by_range)
    range_m: float = None   # range of the newest sighting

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
        """Fold this tick's sightings (with .t, .bx, .by, .range_m) in; forget the old. x, y, heading are the base pose now."""
        p = self.params
        for s in sightings:
            rng = getattr(s, "range_m", None)
            if rng is not None and not (p.range_min_m <= rng <= p.range_max_m):
                continue
            gate = p.merge_m + (p.merge_frac * rng if rng is not None else 0.0)
            near = min(self.obstacles, key=lambda o: math.hypot(o.x - s.bx, o.y - s.by), default=None)
            if near is not None and math.hypot(near.x - s.bx, near.y - s.by) <= gate:
                if p.weight_by_range:
                    w = 1.0 / max(rng or 1.0, 0.5) ** 2
                    k = w / (near.w + w)
                    near.w += w
                else:
                    k = 1.0 / (near.n + 1)
                near.x += (s.bx - near.x) * k
                near.y += (s.by - near.y) * k
                if near._frames != s.t:
                    near.n += 1
                    near._frames = s.t
                near.last_t = max(near.last_t, s.t)
                near.range_m = rng
            else:
                w = 1.0 / max(rng or 1.0, 0.5) ** 2
                self.obstacles.append(Obstacle(self._next, s.bx, s.by, 1, s.t, s.t, s.t, w, rng))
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


CAPSULE_NEAR_FRAC = 0.5      # toward the capsule: from half its range ...
CAPSULE_WIDEN_DEG = 8.0      # ... within clear_m plus this angle of the line to it


def toward_capsule(obstacles, x, y, cx, cy, clear_m):
    """The obstacles that are the capsule itself, seen as an "obstacle" (18 Nov 2026), while the
    vessel is approaching it: on the line from (x, y) to the capsule at (cx, cy), between half its
    range (less clear_m) and just past it, within clear_m plus CAPSULE_WIDEN_DEG of the line. On 17 Nov the
    detector reported the capsule as an "obstacle" at 0.72 of its range on its bearing (within 4 deg);
    vision.py masks those only in frames that also have the capsule box, and a mean of such
    sightings at shrinking ranges lags behind as the vessel closes (in the last metre it sits between
    the vessel and the capsule, short of half the range). Returns their ids.
    A real cone in that narrow corridor is ignored too during the approach (the price of this)."""
    dx, dy = cx - x, cy - y
    rng = math.hypot(dx, dy)
    if rng < 1e-6:
        return set()
    ux, uy = dx / rng, dy / rng
    widen = math.tan(math.radians(CAPSULE_WIDEN_DEG))
    out = set()
    for o in obstacles:
        along = (o.x - x) * ux + (o.y - y) * uy
        cross = abs((o.x - x) * uy - (o.y - y) * ux)
        if CAPSULE_NEAR_FRAC * rng - clear_m <= along <= rng + clear_m and cross <= clear_m + widen * max(along, 0.0):
            out.add(o.id)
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
    """The 11 Nov heading search (--dodge legacy). Applied to each AUTO NavCommand that asks
    for a heading, after the AIS rules."""

    kind = "legacy"

    def __init__(self, params=ROVER_LEGACY):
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
                "heading_deg_true": self.heading, "turn_deg": self.turn_deg, "path_xy": None}


def _unit(course_deg):
    c = math.radians(course_deg)
    return math.sin(c), math.cos(c)


def _seg_dist(px, py, ax, ay, bx, by):
    """Distance from (px, py) to the segment from (ax, ay) to (bx, by)."""
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    k = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - ax - k * dx, py - ay - k * dy)


def _poly_dist(o, poly):
    return min(_seg_dist(o.x, o.y, *poly[i], *poly[i + 1]) for i in range(len(poly) - 1))


class Plan:
    """A way round, in the base frame. The route line runs from (x0, y0) along course;
    the vessel follows poly: where it was when planned, the pass points, the rejoin point."""

    def __init__(self, x0, y0, course, side, poly, npass, ids, offset_m, goal=None):
        self.x0, self.y0, self.course = x0, y0, course
        self.goal = goal
        self.side = side
        self.poly = poly
        self.npass = npass         # how many pass points (poly[1 : 1 + npass])
        self.ids = ids             # {obstacle id: (x, y) when planned}
        self.offset_m = offset_m   # the pass points' distance off the route line, starboard positive
        self.k = 0                 # the leg being run: poly[k] to poly[k + 1]

    def frame(self, x, y):
        """Along and cross (starboard positive) of a point on the route line."""
        ux, uy = _unit(self.course)
        dx, dy = x - self.x0, y - self.y0
        return dx * ux + dy * uy, dx * uy - dy * ux


class PassPlanner:
    """Smooth way round (--dodge smooth, the default). Same interface as Dodge."""

    kind = "smooth"

    def __init__(self, params=ROVER):
        self.params = params
        self.plans = 0             # plans made (first plans, replans and side changes), for the replay tool
        self.replans = 0
        self.clear()

    def clear(self):
        self.action = None         # None, "around", "blocked"
        self.side = None
        self.heading = None
        self.turn_deg = None
        self.plan = None
        self.resumed = False

    # Geometry ------------------------------------------------------------

    def _ahead(self, x, y, course, obstacles, upto_m):
        """Obstacles in front of (x, y) along course, within look_m and upto_m."""
        p = self.params
        ux, uy = _unit(course)
        out = []
        for o in obstacles:
            along = (o.x - x) * ux + (o.y - y) * uy
            if -p.clear_m < along <= min(p.look_m, upto_m):
                out.append(o)
        return out

    def _build(self, x, y, x0, y0, course, side, members, candidates, goal):
        """A plan passing every member on this side, also clear of every candidate, or None."""
        p = self.params
        ux, uy = _unit(course)
        nx, ny = uy, -ux                    # starboard normal
        need = p.clear_m + p.margin_m
        a_v = (x - x0) * ux + (y - y0) * uy
        a_goal = (goal[0] - x0) * ux + (goal[1] - y0) * uy
        members = dict(members)
        extra = 0.0
        for _ in range(8):
            ac = [((o.x - x0) * ux + (o.y - y0) * uy, (o.x - x0) * nx + (o.y - y0) * ny) for o in members.values()]
            d = (max(c for _, c in ac) + need + extra) if side > 0 else (min(c for _, c in ac) - need - extra)
            if abs(d) > p.max_offset_m:
                return None
            a_lo = max(min(a for a, _ in ac), a_v + 0.05)
            a_hi = max(max(a for a, _ in ac), a_lo)
            stations = [a_lo] if a_hi - a_lo < p.two_point_m else [a_lo, a_hi]
            pts = [(x0 + ux * a + nx * d, y0 + uy * a + ny * d) for a in stations]
            a_r = a_hi + max(a_lo - a_v, p.rejoin_min_m)
            rejoin = goal if a_goal <= a_r else (x0 + ux * a_r, y0 + uy * a_r)
            poly = [(x, y)] + pts + [rejoin]
            offenders = {o.id: o for o in candidates if o.id not in members and _poly_dist(o, poly) < need}
            if offenders:
                members.update(offenders)
                continue
            short = min(_poly_dist(o, poly) for o in members.values())
            if short < p.clear_m:
                extra += p.clear_m - short + 0.02    # a late leg cuts toward the obstacle: widen
                continue
            ids = {i: (o.x, o.y) for i, o in members.items()}
            return Plan(x0, y0, course, side, poly, len(pts), ids, d, goal)
        return None

    def _make(self, x, y, x0, y0, course, members, candidates, goal, prefer=None):
        """Pick the side (prefer it when it still works), else the one passing closer to the route; starboard on a tie."""
        if prefer is not None:
            plan = self._build(x, y, x0, y0, course, prefer, members, candidates, goal)
            if plan is not None:
                return plan
        options = [pl for pl in (self._build(x, y, x0, y0, course, s, members, candidates, goal)
                                 for s in (1, -1) if s != prefer) if pl is not None]
        if not options:
            return None
        return min(options, key=lambda pl: (round(abs(pl.offset_m), 2), -pl.side))

    def _blocking(self, x, y, course, obstacles, upto_m):
        p = self.params
        ux, uy = _unit(course)
        out = {}
        for o in self._ahead(x, y, course, obstacles, upto_m):
            along = (o.x - x) * ux + (o.y - y) * uy
            if along > 0 and abs((o.x - x) * uy - (o.y - y) * ux) < p.clear_m:
                out[o.id] = o
        return out

    # Each tick -------------------------------------------------------------

    def apply(self, cmd, x, y, heading_true, obstacles, alert, upto_m=math.inf, goal=None):
        """Change cmd for the obstacles (base frame, the vessel at x, y). goal is where the
        vessel is heading in the base frame (the waypoint); None means along the heading
        asked for, upto_m away. Returns cmd."""
        p = self.params
        self.resumed = False
        want = cmd.heading_cmd_deg_true
        if want is None or cmd.speed_request == STOP:
            if self.action is not None:
                self.clear()
            return cmd
        if goal is None:
            reach = upto_m if math.isfinite(upto_m) else 2.0 * p.look_m
            ux, uy = _unit(want)
            goal = (x + ux * reach, y + uy * reach)
        live = {o.id: o for o in obstacles}
        if self.plan is not None and math.hypot(goal[0] - self.plan.goal[0], goal[1] - self.plan.goal[1]) > p.goal_move_m:
            self.plan = None                  # a new waypoint: plan afresh toward it (same alerts as a first plan)
            self.action = None
        if self.plan is not None:
            self._keep_or_replan(x, y, live, obstacles, alert, upto_m, goal)
        if self.plan is None:
            members = self._blocking(x, y, want, obstacles, upto_m)
            if not members:
                if self.action == "blocked":
                    self.clear()
                    self.resumed = True
                return cmd
            cands = self._ahead(x, y, want, obstacles, upto_m)
            plan = self._make(x, y, x, y, want, members, cands, goal)
            if plan is None:
                if self.action != "blocked":
                    alert("warn", "obstacle_blocked", "obstacle ahead and no way round it; stopped")
                self.action, self.side, self.heading, self.turn_deg = "blocked", None, None, None
                cmd.speed_request = STOP
                return cmd
            self._adopt(plan, alert)
        return self._follow(cmd, x, y, heading_true, want, obstacles, alert, upto_m, goal)

    def _adopt(self, plan, alert, replan=False):
        if self.plan is None or plan.side != self.plan.side:
            word = "starboard" if plan.side > 0 else "port"
            alert("warn", "obstacle_around", f"obstacle ahead: going round it to {word}")
        if replan:
            self.replans += 1
        self.plans += 1
        self.plan, self.side, self.action = plan, plan.side, "around"

    def _keep_or_replan(self, x, y, live, obstacles, alert, upto_m, goal):
        p, pl = self.params, self.plan
        present = {i: live[i] for i in pl.ids if i in live}
        if not present:
            alert("info", "obstacle_clear", "obstacle gone; back on the route")
            self.clear()
            self.resumed = True
            return
        moved = any(math.hypot(o.x - pl.ids[i][0], o.y - pl.ids[i][1]) > p.replan_m for i, o in present.items())
        a_v, _ = pl.frame(x, y)
        cands = [o for o in obstacles if -p.clear_m < pl.frame(o.x, o.y)[0] - a_v <= min(p.look_m, upto_m)]
        rest = [(x, y)] + pl.poly[pl.k + 1:]
        need = p.clear_m + p.margin_m
        intruder = any(o.id not in pl.ids and _poly_dist(o, rest) < need for o in cands)
        if not (moved or intruder or len(present) < len(pl.ids)):
            return
        members = {i: o for i, o in present.items() if pl.frame(o.x, o.y)[0] > a_v - p.clear_m}
        if not members:
            return
        plan = self._make(x, y, pl.x0, pl.y0, pl.course, members, cands, goal, prefer=pl.side)
        if plan is None:
            if self.action != "blocked":
                alert("warn", "obstacle_blocked", "obstacle ahead and no way round it; stopped")
            self.plan, self.action, self.heading, self.turn_deg = None, "blocked", None, None
            return
        self._adopt(plan, alert, replan=True)

    def _follow(self, cmd, x, y, heading_true, want, obstacles, alert, upto_m, goal):
        p, pl = self.params, self.plan
        while True:
            (ax, ay), (bx, by) = pl.poly[pl.k], pl.poly[pl.k + 1]
            L = math.hypot(bx - ax, by - ay)
            ux, uy = ((bx - ax) / L, (by - ay) / L) if L > 1e-9 else _unit(want)
            along = (x - ax) * ux + (y - ay) * uy
            if along < L or pl.k == len(pl.poly) - 2:
                break
            pl.k += 1
        past = pl.k >= pl.npass             # on the leg back to the route
        if past:
            gx, gy = goal
            to_goal = math.degrees(math.atan2(gx - x, gy - y)) % 360.0
            rng = math.hypot(gx - x, gy - y)
            if along >= L or passing(x, y, to_goal, obstacles, p.look_m, min(upto_m, rng)) >= p.clear_m + p.margin_m:
                alert("info", "obstacle_clear", "past the obstacle; back on the route")
                self.clear()
                self.resumed = True
                return cmd
        cross = (x - ax) * uy - (y - ay) * ux
        course = math.degrees(math.atan2(ux, uy))
        h = (course + math.degrees(math.atan2(-cross, p.path_lookahead_m))) % 360.0
        self.heading, self.turn_deg = h, abs(wrap180(h - want))
        cmd.heading_cmd_deg_true = h
        cmd.heading_error_deg = None if heading_true is None else wrap180(h - heading_true)
        if abs(wrap180(course - pl.course)) > p.tight_turn_deg:
            cmd.speed_request = SLOW
        return cmd

    def path_xy(self, x, y):
        """The plan from the vessel on: [vessel, pass points still ahead, rejoin point], or None."""
        if self.plan is None:
            return None
        return [(x, y)] + self.plan.poly[self.plan.k + 1:]

    def snapshot(self):
        return {"action": self.action, "side": None if self.side is None else ("starboard" if self.side > 0 else "port"),
                "heading_deg_true": self.heading, "turn_deg": self.turn_deg,
                "path_xy": None if self.plan is None else [list(pt) for pt in self.plan.poly[self.plan.k:]]}


def make_dodge(kind="smooth"):
    """The way round for the helm's --dodge flag."""
    if kind == "legacy":
        return Dodge(ROVER_LEGACY)
    if kind == "smooth":
        return PassPlanner(ROVER)
    raise ValueError("dodge must be smooth or legacy")
