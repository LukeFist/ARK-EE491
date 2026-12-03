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
see it (rule 8), the smallest that clears every target by clear_m; the heading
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

Flat math through guidance.offset (fine to a few km, OPEN_ITEMS.md). Every
number in the presets is UNCONFIRMED (OPEN_ITEMS.md).
"""

import math
from dataclasses import dataclass

from arknav.guidance import STOP, offset, wrap180

KNOT = 1852.0 / 3600.0      # m/s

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


# Every number here is UNCONFIRMED, see OPEN_ITEMS.md.
# Rover: GPS on both ends is several metres off (ours 8 to 9 m on 5 Nov, a phone similar),
# so the passing distance is generous; own speed is RoverVessel.V_CRUISE.
ROVER = ColregsParams(cpa_m=10.0, clear_m=12.0, horizon_s=60.0, close_m=6.0, act_s=20.0,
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


def target_from_l4(t):
    """A dict from L4Link.snapshot()["targets"] to a Target, or None without a position."""
    get = t.get if isinstance(t, dict) else lambda k: getattr(t, k, None)
    lat, lon = get("lat"), get("lon")
    if lat is None or lon is None:
        return None
    sog_kn = get("sog_kn")
    return Target(get("mmsi"), float(lat), float(lon), None if sog_kn is None else float(sog_kn) * KNOT,
                  None if get("cog_deg") is None else float(get("cog_deg")) % 360.0,
                  get("name"), bool(get("stale")))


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


def role_of(bearing_rel, aspect, moving):
    if not moving:
        return STATIONARY
    if abs(bearing_rel) <= 10.0 and abs(aspect) <= 10.0:
        return HEAD_ON
    if abs(aspect) > 112.5:
        return OVERTAKING
    if abs(bearing_rel) > 112.5:
        return OVERTAKEN
    return CROSSING_STARBOARD if bearing_rel > 0 else CROSSING_PORT


def assess(lat, lon, own_heading, course, speed, target, p, role=None):
    """The encounter with one target if we hold `course` at `speed`. role, when given, is kept."""
    px, py = offset(lat, lon, target.lat, target.lon)
    rng = math.hypot(px, py)
    brg = math.degrees(math.atan2(px, py)) % 360.0
    moving = target.sog is not None and target.cog is not None and target.sog >= p.still_m_s
    tvx, tvy = velocity(target.sog, target.cog) if moving else (0.0, 0.0)
    ovx, ovy = velocity(speed, course)
    c, t = cpa(px, py, tvx - ovx, tvy - ovy)
    rel = wrap180(brg - own_heading)
    aspect = wrap180((brg + 180.0) - target.cog) if moving else None
    danger = c < p.cpa_m and 0.0 <= t <= p.horizon_s
    return Encounter(target, rng, brg, rel, aspect, role or role_of(rel, aspect, moving), c, t, danger)


def worst_cpa(lat, lon, own_heading, course, speed, targets, p):
    """The closest any target comes within the horizon if we hold `course` at `speed`; inf if none does."""
    worst = math.inf
    for tg in targets:
        e = assess(lat, lon, own_heading, course, speed, tg, p)
        if 0.0 <= e.tcpa_s <= p.horizon_s:
            worst = min(worst, e.cpa_m)
    return worst


def clears(lat, lon, own_heading, course, speed, targets, p):
    """True if holding `course` passes every target by at least clear_m (or after the horizon)."""
    return worst_cpa(lat, lon, own_heading, course, speed, targets, p) >= p.clear_m


class Avoidance:
    """Applied to each AUTO NavCommand that asks for a heading."""

    def __init__(self, params=ROVER):
        self.params = params
        self.action = None        # None, "give_way" (a turn), "give_way_stop", "stand_on", "close_quarters" (stand on, stopped)
        self.against = None       # the Encounter that started it
        self.heading = None       # held give way heading, degrees true
        self.turn_deg = None
        self.encounters = []
        self.resumed = False      # set on the tick a give way ends: the caller builds a new leg
        self.roles = {}           # mmsi: role, kept while that vessel is a danger
        self.promised = None      # passing distance the held action gave when it was chosen

    def clear(self):
        self.action = self.against = self.heading = self.turn_deg = self.promised = None
        self.encounters = []
        self.roles = {}

    def apply(self, cmd, lat, lon, heading_true, sog, targets, alert):
        """Change cmd (heading and speed request) for the traffic. alert(level, code, text) raises alerts.
        Returns cmd. Nothing changes without a heading request or a position."""
        p = self.params
        self.resumed = False
        live = [t for t in targets if not t.stale]
        want = cmd.heading_cmd_deg_true
        if want is None or lat is None or cmd.speed_request == STOP:
            self.encounters = []
            if self.action == "give_way":
                self.clear()
            return cmd
        own = want     # roles against the route's course, not a turn under way
        speed = max(sog or 0.0, p.own_speed_m_s)
        self.encounters = sorted((assess(lat, lon, own, want, speed, t, p, self.roles.get(t.mmsi)) for t in live),
                                 key=lambda e: e.range_m)
        held = self.against.target.mmsi if self.against is not None else None
        self.roles = {e.target.mmsi: e.role for e in self.encounters
                      if e.danger or (e.target.mmsi == held and self.action in ("give_way", "give_way_stop", "close_quarters"))}

        if self.action in ("give_way", "give_way_stop", "close_quarters"):
            if clears(lat, lon, own, want, speed, live, p):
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
            if now_c >= min(p.clear_m, self.promised - p.worse_m):
                if self.action == "give_way":
                    return self._steer(cmd, self.heading, heading_true)
                cmd.speed_request = STOP
                return cmd
            self.action = None

        dangers = [e for e in self.encounters if e.danger]
        give = [e for e in dangers if e.role in GIVE_WAY_ROLES]
        if give:
            first = min(give, key=lambda e: e.tcpa_s)
            options = [(worst_cpa(lat, lon, own, (want + a) % 360.0, speed, live, p), a) for a in self._turns()]
            turn = next((a for c, a in options if c >= p.clear_m), None)
            stopped = worst_cpa(lat, lon, own, want, 0.0, live, p)
            best_c, best_a = max(options, key=lambda o: (o[0], -o[1]))
            if turn is None and (stopped >= p.clear_m or stopped >= best_c):
                alert("warn", "ais_stop", f"giving way to {self._name(first)} ({first.role.replace('_', ' ')}) "
                                          "by stopping")
                self.action, self.against, self.promised = "give_way_stop", first, stopped
                self.heading = self.turn_deg = None
                cmd.speed_request = STOP
                return cmd
            if turn is None:
                turn = best_a
                note = f", the best there is: passes at {best_c:.0f} m"
            else:
                note = ""
            self.promised = dict((a, c) for c, a in options)[turn]
            self.action, self.against, self.turn_deg = "give_way", first, turn
            self.heading = (want + turn) % 360.0
            alert("warn", "ais_give_way", f"giving way to {self._name(first)} ({first.role.replace('_', ' ')}), "
                                          f"{turn:g} deg to starboard{note}")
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

    def _turns(self):
        p = self.params
        a = p.min_turn_deg
        while a <= p.max_turn_deg + 1e-9:
            yield a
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
                         "tcpa_s": e.tcpa_s, "danger": e.danger} for e in self.encounters],
        }
