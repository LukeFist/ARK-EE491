"""AIS traffic: give way or stand on, as a heading and a speed request.

His call 10 Nov 2026: Navigation responds to the AIS targets CLDP decodes
(L4, red line 8), not just shows them. Written for the boat; the rover runs
the same rules on rover sized distances (the ROVER preset).

Each tick, for every AIS target that is not stale:
  * closest point of approach (CPA) and time to it (TCPA) if we hold the
    heading Navigation is asking for and the target holds its course and speed;
  * the target is a danger when it passes inside cpa_m within horizon_s;
  * its role by the COLREGs, from where each vessel sees the other:
      head on (rule 14)            both see the other within 10 deg of the bow: we turn to starboard
      we overtake (rule 13)        we come up from more than 22.5 deg abaft its beam: we keep clear
      it overtakes us              it is more than 22.5 deg abaft our beam: we stand on
      crossing from starboard (15) we give way, turning to starboard to pass astern of it
      crossing from port (17)      we stand on
      not moving                   treated as an obstacle: we keep clear

Give way: one turn to starboard, at least min_turn_deg so the other vessel can
see it (rule 8), the smallest that clears every target by clear_m (when every
vessel we give way to is not moving, it is passed on whichever side needs the
smaller turn, starboard on a tie: turning to starboard round something lying
on our starboard bow would cross in front of it); the heading
is held until the original heading would clear every target too. Then
Navigation resumes on a new leg from where the vessel is. If no turn up to
max_turn_deg clears but stopping does (a crossing vessel then passes ahead),
the request is stop (rule 8(e)); if neither clears, whichever of the turns and
stopping passes farthest. A slow rover against a walking phone often lands here.

Roles are judged against the course the route asks for, not the heading of a
turn already under way, and a vessel keeps its role until it is no longer a
danger (so a give way turn or the target's own crossing cannot flip it to
stand on halfway through).

Stand on: course and speed are kept (rule 17(a)). Once the danger is
act_s from its closest point or inside close_m and the other vessel has not
changed it, the request is stop, held until the route clears (rules 17(a)(ii)
and 17(b)); never a turn to port for a vessel on our port side (rule 17(c)).

A report is up to one reporting interval old when it is used (5 s for the
phone, minutes for a slow Class B at sea), so a moving target is carried
forward from its reported position along its reported course and speed by
the age of the report. A target older than stale_s is ignored (None: only
CLDP's own stale flag counts). A target that is not moving can have its own,
smaller passing distances (still_cpa_m, still_clear_m): its future position
is known, a moving vessel's is a guess.

Flat math through guidance.offset (fine to a few km, OPEN_ITEMS.md). Every
number in the presets is UNCONFIRMED (OPEN_ITEMS.md).

The environment variable ARKNAV_AIS switches the rover's reaction at helm
start: "off" lists the targets but changes no command, "wide" puts back the
rover numbers in use until 17 Nov 2026 (ROVER_WIDE).
"""

import math
import os
from dataclasses import dataclass, replace

from arknav.guidance import STOP, offset, range_bearing, wrap180

KNOT = 1852.0 / 3600.0      # m/s
HOLD_HORIZON = 1.5          # an action already taken ends only when the route clears this many horizons out
PASSING_S = 1.0             # a target this close to its closest point is passing now: too late to start acting

HEAD_ON, OVERTAKING, OVERTAKEN = "head_on", "overtaking", "overtaken"
CROSSING_STARBOARD, CROSSING_PORT, STATIONARY = "crossing_starboard", "crossing_port", "stationary"
GIVE_WAY_ROLES = (HEAD_ON, OVERTAKING, CROSSING_STARBOARD, STATIONARY)


@dataclass(frozen=True)
class ColregsParams:
    cpa_m: float            # passing closer than this is a danger
    clear_m: float          # a turn, or the way back to the leg, must pass at least this far
    horizon_s: float        # only a CPA within this time counts
    close_m: float          # stand on vessel stops when a danger is this close
    act_s: float            # or when the closest point is this soon
    own_speed_m_s: float    # own speed assumed when slower than this (stopped, or just starting)
    still_m_s: float        # a target slower than this is not moving
    min_turn_deg: float = 30.0
    max_turn_deg: float = 90.0
    step_deg: float = 5.0
    worse_m: float = 2.0     # a held action is chosen again only if its passing distance falls by this much
    still_cpa_m: float = None    # a target that is not moving is a danger inside this; None: cpa_m
    still_clear_m: float = None  # and is passed at least this far; None: clear_m
    stale_s: float = None        # a report older than this is ignored; None: CLDP's stale flag only
    still_mean_n: int = 1        # a target that is not moving sits at the mean of its last n reports
    head_on_deg: float = 10.0    # head on when each is within this of the other's bow (rule 14)
    waypoint_m: float = None     # a closest point this near the waypoint or past it does not count; None: no limit

    def need(self, moving):
        """(danger inside, pass at least) for a target that is or is not moving."""
        if moving:
            return self.cpa_m, self.clear_m
        return (self.cpa_m if self.still_cpa_m is None else self.still_cpa_m,
                self.clear_m if self.still_clear_m is None else self.still_clear_m)


# Every number here is UNCONFIRMED, see OPEN_ITEMS.md.
# Rover, for the 18 Nov demo: a 30 to 60 ft run at about 1 ft/s with a person carrying the phone.
# The phone's GPS is assumed about 5 m off. A person walking across within about 20 ft of the
# rover is a danger; a phone standing still is passed at 13 ft, so one 30 ft to the side is not.
# own_speed is RoverVessel.V_CRUISE.
ROVER = ColregsParams(cpa_m=6.0, clear_m=7.5, horizon_s=30.0, close_m=3.0, act_s=6.0,
                      own_speed_m_s=0.30, still_m_s=0.35, worse_m=1.5,
                      still_cpa_m=3.0, still_clear_m=4.0, stale_s=12.0, still_mean_n=4, head_on_deg=20.0,
                      waypoint_m=4.0)
# The rover numbers before 18 Nov 2026 (passing 10 to 12 m, as long as the whole demo run).
ROVER_WIDE = ColregsParams(cpa_m=10.0, clear_m=12.0, horizon_s=60.0, close_m=6.0, act_s=20.0,
                           own_speed_m_s=0.30, still_m_s=0.2)
# Sea: half a nautical mile within 15 minutes, a usual small craft choice.
SEA = ColregsParams(cpa_m=926.0, clear_m=1100.0, horizon_s=900.0, close_m=370.0, act_s=300.0,
                    own_speed_m_s=2.5, still_m_s=0.25)


@dataclass
class Target:
    """One AIS vessel as CLDP gave it (red line 8). Unknown is None."""
    mmsi: object
    lat: float
    lon: float
    sog: float = None        # m/s
    cog: float = None        # degrees true
    name: str = None
    stale: bool = False
    age_s: float = None      # how old the report is; None: unknown (taken as new)


def target_from_l4(t):
    """A dict from L4Link.snapshot()["targets"] to a Target, or None without a position."""
    get = t.get if isinstance(t, dict) else lambda k: getattr(t, k, None)
    lat, lon = get("lat"), get("lon")
    if lat is None or lon is None:
        return None
    sog_kn = get("sog_kn")
    age = get("age_s")
    return Target(get("mmsi"), float(lat), float(lon), None if sog_kn is None else float(sog_kn) * KNOT,
                  None if get("cog_deg") is None else float(get("cog_deg")) % 360.0,
                  get("name"), bool(get("stale")), None if age is None else float(age))


def is_moving(target, p):
    return target.sog is not None and target.cog is not None and target.sog >= p.still_m_s


def carried_forward(target, p):
    """The target where it is now: a moving one moved along its course by the age of its report."""
    if not target.age_s or target.age_s <= 0.0 or not is_moving(target, p):
        return target
    d = target.sog * target.age_s
    c = math.radians(target.cog)
    lat = target.lat + d * math.cos(c) / (1852.0 * 60.0)
    lon = target.lon + d * math.sin(c) / (1852.0 * 60.0 * max(math.cos(math.radians(target.lat)), 1e-9))
    return replace(target, lat=lat, lon=lon)


def usable(targets, p):
    """The targets Navigation acts on, each where it is now: not stale and not older than stale_s."""
    return [carried_forward(t, p) for t in targets
            if not t.stale and (p.stale_s is None or t.age_s is None or t.age_s <= p.stale_s)]


def velocity(speed, course_deg):
    c = math.radians(course_deg)
    return speed * math.sin(c), speed * math.cos(c)


def cpa(px, py, vx, vy):
    """CPA metres and TCPA seconds for a target at (px, py) relative to us, moving at (vx, vy) relative."""
    v2 = vx * vx + vy * vy
    t = 0.0 if v2 < 1e-9 else -(px * vx + py * vy) / v2
    return math.hypot(px + vx * t, py + vy * t), t


@dataclass
class Encounter:
    target: Target
    range_m: float
    bearing_true: float
    bearing_rel: float      # from our bow, starboard positive
    aspect: float           # we as the target sees us, from its bow, starboard positive; None if not moving
    role: str
    cpa_m: float
    tcpa_s: float
    danger: bool


def role_of(bearing_rel, aspect, moving, head_on_deg=10.0):
    if not moving:
        return STATIONARY
    if abs(bearing_rel) <= head_on_deg and abs(aspect) <= head_on_deg:
        return HEAD_ON
    if abs(aspect) > 112.5:
        return OVERTAKING
    if abs(bearing_rel) > 112.5:
        return OVERTAKEN
    return CROSSING_STARBOARD if bearing_rel > 0 else CROSSING_PORT


def assess(lat, lon, own_heading, course, speed, target, p, role=None, horizon_s=None):
    """The encounter with one target if we hold `course` at `speed`. role, when given, is kept.
    horizon_s, when given, shortens the horizon (the waypoint comes first)."""
    px, py = offset(lat, lon, target.lat, target.lon)
    rng = math.hypot(px, py)
    brg = math.degrees(math.atan2(px, py)) % 360.0
    moving = is_moving(target, p)
    tvx, tvy = velocity(target.sog, target.cog) if moving else (0.0, 0.0)
    ovx, ovy = velocity(speed, course)
    c, t = cpa(px, py, tvx - ovx, tvy - ovy)
    rel = wrap180(brg - own_heading)
    aspect = wrap180((brg + 180.0) - target.cog) if moving else None
    horizon = p.horizon_s if horizon_s is None else min(horizon_s, p.horizon_s)
    danger = c < p.need(moving)[0] and PASSING_S <= t <= horizon
    return Encounter(target, rng, brg, rel, aspect, role or role_of(rel, aspect, moving, p.head_on_deg), c, t, danger)


def worst_cpa(lat, lon, own_heading, course, speed, targets, p, horizon_s=None):
    """How far inside or outside its passing distance the worst target comes within the horizon
    if we hold `course` at `speed` (metres, negative inside); inf if none comes within it."""
    worst = math.inf
    horizon = p.horizon_s if horizon_s is None else horizon_s
    for tg in targets:
        e = assess(lat, lon, own_heading, course, speed, tg, p)
        if 0.0 <= e.tcpa_s <= horizon:
            worst = min(worst, e.cpa_m - p.need(is_moving(tg, p))[1])
    return worst


def reach_s(lat, lon, waypoint, speed, p):
    """Seconds until we come within waypoint_m of the waypoint: no encounter later than that counts
    on this leg. None without a waypoint or a limit."""
    if waypoint is None or p.waypoint_m is None:
        return None
    return max(0.0, range_bearing(lat, lon, *waypoint)[0] - p.waypoint_m) / max(speed, 1e-6)


def clears(lat, lon, own_heading, course, speed, targets, p, horizon_s=None):
    """True if holding `course` passes every target by at least its passing distance (or after the horizon)."""
    return worst_cpa(lat, lon, own_heading, course, speed, targets, p, horizon_s) >= 0.0


class Avoidance:
    """Applied to each AUTO NavCommand that asks for a heading."""

    def __init__(self, params=ROVER):
        switch = os.environ.get("ARKNAV_AIS", "").strip().lower()
        if params is ROVER and switch == "wide":
            params = ROVER_WIDE
        self.params = params
        self.off = switch == "off"    # list the targets, change nothing
        self.action = None        # None, "give_way" (a turn), "give_way_stop", "stand_on", "close_quarters" (stand on, stopped)
        self.against = None       # the Encounter that started it
        self.heading = None       # held give way heading, degrees true
        self.turn_deg = None      # the give way turn, degrees, starboard positive
        self.encounters = []
        self.resumed = False      # set on the tick a give way ends: the caller builds a new leg
        self.roles = {}           # mmsi: role, kept while that vessel is a danger
        self.promised = None      # passing margin the held action gave when it was chosen
        self.still = {}           # mmsi: the last reported positions while it is not moving

    def clear(self):
        self.clear_action()
        self.encounters = []

    def clear_action(self):
        self.action = self.against = self.heading = self.turn_deg = self.promised = None
        self.roles = {}

    def apply(self, cmd, lat, lon, heading_true, sog, targets, alert):
        """Change cmd (heading and speed request) for the traffic. alert(level, code, text) raises alerts.
        Returns cmd. Nothing changes without a heading request or a position."""
        p = self.params
        self.resumed = False
        live = [self._settle(t) for t in usable(targets, p)]
        want = cmd.heading_cmd_deg_true
        if want is None or lat is None or cmd.speed_request == STOP:
            self.encounters = []
            if self.action == "give_way":
                self.clear()
            return cmd
        own = want     # roles against the route's course, not a turn under way
        speed = max(sog or 0.0, p.own_speed_m_s)
        reach = reach_s(lat, lon, cmd.waypoint, speed, p)
        self.encounters = sorted((assess(lat, lon, own, want, speed, t, p, self.roles.get(t.mmsi), reach)
                                  for t in live), key=lambda e: e.range_m)
        if self.off:
            self.clear_action()
            return cmd
        held = self.against.target.mmsi if self.against is not None else None
        self.roles = {e.target.mmsi: e.role for e in self.encounters
                      if e.danger or (e.target.mmsi == held and self.action in ("give_way", "give_way_stop", "close_quarters"))}

        if self.action in ("give_way", "give_way_stop", "close_quarters"):
            hold = p.horizon_s * HOLD_HORIZON if reach is None else min(reach, p.horizon_s * HOLD_HORIZON)
            if clears(lat, lon, own, want, speed, live, p, hold) and (
                    self.action != "give_way" or self._clears_direct(lat, lon, own, cmd.waypoint, speed, live, hold)):
                alert("info", "ais_clear", f"clear of {self._name(self.against)}; back on the route")
                was_turn = self.action == "give_way"
                self.clear()
                self.resumed = was_turn
                return cmd
            # Hold what was chosen until the route clears; choose again only if it got worse
            # (new traffic, or a vessel changing course).
            if self.action == "give_way":
                now_c = worst_cpa(lat, lon, own, self.heading, speed, live, p)
            else:
                now_c = worst_cpa(lat, lon, own, want, 0.0, live, p)
            if now_c >= min(0.0, self.promised - p.worse_m):
                if self.action == "give_way":
                    return self._steer(cmd, self.heading, heading_true)
                cmd.speed_request = STOP
                return cmd
            self.action = None

        dangers = [e for e in self.encounters if e.danger]
        give = [e for e in dangers if e.role in GIVE_WAY_ROLES]
        if give:
            first = min(give, key=lambda e: e.tcpa_s)
            either = all(e.role == STATIONARY for e in give)    # nothing under way: pass on either side
            options = [(worst_cpa(lat, lon, own, (want + a) % 360.0, speed, live, p), a) for a in self._turns(either)]
            turn = next((a for c, a in options if c >= 0.0), None)
            stopped = worst_cpa(lat, lon, own, want, 0.0, live, p)
            best_c, best_a = max(options, key=lambda o: (o[0], -abs(o[1]), o[1]))
            if turn is None and (stopped >= 0.0 or stopped >= best_c):
                alert("warn", "ais_stop", f"giving way to {self._name(first)} ({first.role.replace('_', ' ')}) "
                                          "by stopping")
                self.action, self.against, self.promised = "give_way_stop", first, stopped
                self.heading = self.turn_deg = None
                cmd.speed_request = STOP
                return cmd
            if turn is None:
                turn = best_a
                note = f", the best there is: {-best_c:.0f} m inside the passing distance"
            else:
                note = ""
            self.promised = dict((a, c) for c, a in options)[turn]
            self.action, self.against, self.turn_deg = "give_way", first, turn
            self.heading = (want + turn) % 360.0
            alert("warn", "ais_give_way", f"giving way to {self._name(first)} ({first.role.replace('_', ' ')}), "
                                          f"{abs(turn):g} deg to {'starboard' if turn > 0 else 'port'}{note}")
            return self._steer(cmd, self.heading, heading_true)

        if dangers:
            first = min(dangers, key=lambda e: e.tcpa_s)
            if first.range_m <= p.close_m or first.tcpa_s <= p.act_s:
                alert("critical", "ais_close_quarters",
                      f"{self._name(first)} has not given way, {first.range_m:.0f} m off; stopping")
                self.action, self.against = "close_quarters", first
                self.promised = worst_cpa(lat, lon, own, want, 0.0, live, p)
                self.heading = self.turn_deg = None
                cmd.speed_request = STOP
                return cmd
            self._set("stand_on", first, alert, "info", "ais_stand_on",
                      f"standing on for {self._name(first)} ({first.role.replace('_', ' ')}); keeping course and speed")
            return cmd
        self.action = self.against = None
        return cmd

    def _clears_direct(self, lat, lon, own, waypoint, speed, live, horizon):
        """After a turn the route resumes on a new leg straight to the waypoint: that leg must clear too."""
        if waypoint is None:
            return True
        brg = range_bearing(lat, lon, *waypoint)[1]
        return worst_cpa(lat, lon, own, brg, speed, live, self.params, horizon) >= 0.0

    def _settle(self, t):
        """A target that is not moving at the mean of its last still_mean_n reports (GPS noise)."""
        n = self.params.still_mean_n
        if n <= 1 or is_moving(t, self.params):
            self.still.pop(t.mmsi, None)
            return t
        seen = self.still.setdefault(t.mmsi, [])
        if not seen or seen[-1] != (t.lat, t.lon):
            seen.append((t.lat, t.lon))
            del seen[:-n]
        return replace(t, lat=sum(a for a, _ in seen) / len(seen), lon=sum(b for _, b in seen) / len(seen))

    def _turns(self, either=False):
        """Turns to try, smallest first, starboard positive; with either, port after each starboard one."""
        p = self.params
        a = p.min_turn_deg
        while a <= p.max_turn_deg + 1e-9:
            yield a
            if either:
                yield -a
            a += p.step_deg

    def _set(self, action, enc, alert, level, code, text):
        if self.action != action or self.against is None or self.against.target.mmsi != enc.target.mmsi:
            alert(level, code, text)
        self.action, self.against = action, enc

    @staticmethod
    def _steer(cmd, heading, heading_true):
        cmd.heading_cmd_deg_true = heading
        cmd.heading_error_deg = None if heading_true is None else wrap180(heading - heading_true)
        return cmd

    @staticmethod
    def _name(enc):
        if enc is None:
            return "the target"
        t = enc.target
        return f"{t.name} ({t.mmsi})" if t.name else f"MMSI {t.mmsi}"

    def snapshot(self):
        return {
            "action": self.action,
            "against": None if self.against is None else self.against.target.mmsi,
            "heading_deg_true": self.heading,
            "turn_deg": self.turn_deg,
            "targets": [{"mmsi": e.target.mmsi, "name": e.target.name, "lat": e.target.lat,
                         "lon": e.target.lon, "sog_m_s": e.target.sog, "cog_true": e.target.cog,
                         "range_m": e.range_m, "bearing_true": e.bearing_true,
                         "bearing_rel_deg": e.bearing_rel, "role": e.role, "cpa_m": e.cpa_m,
                         "tcpa_s": e.tcpa_s, "danger": e.danger, "age_s": e.target.age_s}
                        for e in self.encounters],
        }
