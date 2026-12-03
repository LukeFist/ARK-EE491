"""The phone as an AIS vessel at the scale of the 18 Nov demo, in simulation.

The rover (RoverVessel on an ideal base, cruise 0.30 m/s, about 1 ft/s) drives 50 ft north
to a target by GPS. A person carries the phone. Its reports reach the helm the way Luke's
mock and CLDP deliver them: one every 5 s, the position with GPS error and rounded to
1/10000 minute, speed to 0.1 kn and course to 0.1 deg, speed 0 and no course when the phone
is at rest, and the age of the report as CLDP counts it (from when CLDP heard it, so up to
a second younger than the fix). Every number about the phone is an assumption, not measured.

Distances in the scenario names are feet; the code is in metres.
"""

import math
import random

import pytest

from arknav.colregs import ROVER, ROVER_WIDE, Avoidance, Target, carried_forward, target_from_l4, usable
from arknav.frames import heading_to_true_deg, local_to_latlon
from arknav.gnss import KNOT, FakeL4, L4Source
from arknav.guidance import AUTO, CRUISE, ROVER_GPS, STOP, Guidance, NavCommand, range_bearing
from arknav.helm import SIM_ORIGIN, Helm, sim_truth
from arknav.progress import ROVER_GPS as PROGRESS_GPS
from arknav.progress import ProgressMonitor
from arknav.rover import RoverVessel, TurnRateLoop

FT = 0.3048
DT = 0.1
WALK = 1.0            # m/s, an unhurried walk (3.3 ft/s)
RUN_FT = 50.0         # the rover's run
STOPS = ("give_way_stop", "close_quarters")


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


class Kinematic:
    """An ideal rover base: does exactly the speed and turn rate it is sent."""
    def __init__(self):
        self.reset()

    def reset(self, heading=0.0):
        self.x = self.y = self.v = self.r = 0.0
        self.heading, self.last_t = heading, 0.0


def walk(start, end, t_go, speed=WALK, t_stop=math.inf):
    """A person standing at start (east, north metres) until t_go, then walking to end and standing."""
    (x0, y0), (x1, y1) = start, end
    length = math.hypot(x1 - x0, y1 - y0)

    def track(t):
        d = min(max(t - t_go, 0.0) * speed, length)
        if t > t_stop:
            d = min(max(t_stop - t_go, 0.0) * speed, length)
        f = d / length if length else 0.0
        moving = t_go < t < t_stop and d < length
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), moving
    return track


def standing(x, y):
    return lambda t: (x, y, False)


class Phone:
    """The phone's reports as they reach the helm's L4."""

    def __init__(self, track, seed=0, report_s=5.0, bias_m=0.0, bias_deg=None, jitter_m=1.0,
                 speed_sd=0.15, course_sd=8.0):
        self.track, self.report_s = track, report_s
        self.rng = random.Random(seed)
        ang = math.radians(self.rng.uniform(0.0, 360.0) if bias_deg is None else bias_deg)
        self.bias = (bias_m * math.sin(ang), bias_m * math.cos(ang))     # east, north
        self.jitter, self.speed_sd, self.course_sd = jitter_m, speed_sd, course_sd
        self.next_at = self.rng.uniform(0.0, report_s)
        self.heard = None          # (when CLDP heard it, the target dict)
        self.reported = []         # (t, east, north) of every reported position, for the checks

    def step(self, now):
        if now < self.next_at:
            return
        self.next_at += self.report_s
        fix_t = now - self.rng.uniform(0.0, 1.0)      # the newest phone fix, up to 1 s old
        e, n, moving = self.track(fix_t)
        (e1, n1, _), (e2, n2, _) = self.track(fix_t - 0.5), self.track(fix_t + 0.5)
        ve, vn = e2 - e1, n2 - n1
        e += self.bias[0] + self.rng.gauss(0.0, self.jitter)
        n += self.bias[1] + self.rng.gauss(0.0, self.jitter)
        self.reported.append((now, e, n))
        lat, lon = local_to_latlon(e, n, *SIM_ORIGIN)
        lat, lon = round(lat * 600000.0) / 600000.0, round(lon * 600000.0) / 600000.0
        if moving and math.hypot(ve, vn) > 0.05:
            sog = round(max(0.0, math.hypot(ve, vn) + self.rng.gauss(0.0, self.speed_sd)) / KNOT, 1)
            cog = round((math.degrees(math.atan2(ve, vn)) + self.rng.gauss(0.0, self.course_sd)) % 360.0, 1)
        else:
            sog, cog = 0.0, None             # at rest: speed 0, course not available
        self.heard = (now, {"mmsi": 338000777, "name": "PHONE", "lat": lat, "lon": lon, "sog_kn": sog,
                            "cog_deg": cog, "heading_deg": None})

    def targets(self, now):
        if self.heard is None:
            return []
        t, d = self.heard
        age = now - t
        return [dict(d, age_s=age, stale=age > 60.0)]


class PhoneL4(FakeL4):
    def __init__(self, truth, phone, **kw):
        super().__init__(truth, **kw)
        self.phone = phone

    def _targets(self, now):
        self.phone.step(now)
        return self.phone.targets(now)


class Run:
    """The helm, the rover and the phone for one scripted encounter."""

    def __init__(self, track, seed=0, seconds=150.0, params=None, **phone_kw):
        self.clock, self.kin = Clock(), Kinematic()
        self.helm = Helm(guidance=Guidance(ROVER_GPS), monitor=ProgressMonitor(PROGRESS_GPS), use_gnss=True,
                         sensor=self.kin, vessel=RoverVessel(TurnRateLoop()),
                         avoid=Avoidance(params) if params else None)
        self.phone = Phone(track, seed=seed, **phone_kw)
        link = PhoneL4(lambda: sim_truth(self.helm), self.phone, clock=self.clock, seed=seed, sigma_m=0.5)
        self.src = L4Source(link, "fake")
        self.track = track
        self.log = []   # (t, rover x, rover y, person x, person y, action, speed request, turn deg, status, role)
        self.tick(2.0)
        self.helm.set_target(*self.helm.ahead(RUN_FT * FT, 0.0))
        self.start = self.clock.now
        self.tick(seconds)

    def tick(self, seconds):
        h, k, c = self.helm, self.kin, self.clock
        for _ in range(round(seconds / DT)):
            h.set_gnss(self.src.read(c.now, heading_to_true_deg(h.base_pose().heading)))
            k.v, k.r = h.tick(c.now, DT)
            k.heading += k.r * DT
            k.x += k.v * math.cos(k.heading) * DT
            k.y += k.v * math.sin(k.heading) * DT
            k.last_t = c.now
            px, py, _ = self.track(c.now)
            cmd = h.command
            self.log.append((c.now, k.x, k.y, px, py, h.avoid.action, cmd.speed_request, h.avoid.turn_deg,
                             h.guidance.status, h.avoid.against.role if h.avoid.against else None))
            c.now += DT

    # what happened
    def actions(self):
        out = []
        for row in self.log:
            if row[0] >= self.start and (not out or out[-1] != row[5]):
                out.append(row[5])
        return out

    def codes(self):
        return [a["code"] for a in self.helm.monitor.alerts if a["code"].startswith("ais")]

    def closest(self):
        """Closest true distance, rover to person, once the run has started."""
        return min(math.hypot(r[1] - r[3], r[2] - r[4]) for r in self.log if r[0] >= self.start)

    def closest_to_reported(self):
        """Closest the rover came to the mean of the positions the phone reported."""
        pts = self.phone.reported
        mx, my = sum(p[1] for p in pts) / len(pts), sum(p[2] for p in pts) / len(pts)
        return min(math.hypot(r[1] - mx, r[2] - my) for r in self.log if r[0] >= self.start)

    def ais_stopped_s(self):
        return DT * sum(1 for r in self.log if r[5] in STOPS)

    def arrived(self):
        return self.helm.guidance.status == "arrived"

    def arrive_s(self):
        """Seconds from the start until the helm said arrived, or None."""
        return next((r[0] - self.start for r in self.log if r[0] >= self.start and r[8] == "arrived"), None)

    def turns(self, moving_only=False):
        """Every give way turn chosen, degrees, starboard positive; moving_only: against a vessel under way."""
        return sorted({r[7] for r in self.log if r[7] is not None and not (moving_only and r[9] == "stationary")})


def resumed_and_arrived(run):
    assert run.actions()[-1] is None, run.actions()
    assert run.arrived(), run.actions()


# A person 20 ft to one side and 20 ft ahead of the rover's start walks straight across the
# route as soon as the rover is under way (3 s after the start).
def crossing(side):
    x = side * 20 * FT
    return walk((x, 20 * FT), (-x * 1.5, 20 * FT), t_go=5.0)


def baseline_rover_run_takes_about_a_minute():
    return Run(standing(500.0, 500.0), seconds=90.0)


def test_no_traffic_the_run_takes_about_50_s():
    run = baseline_rover_run_takes_about_a_minute()
    assert run.actions() == [None] and run.arrived()
    assert 30.0 < run.arrive_s() < 45.0


@pytest.mark.parametrize("seed", range(6))
def test_crossing_from_starboard_gives_way_then_resumes(seed):
    run = Run(crossing(+1), seed=seed)
    acts = run.actions()
    assert any(a in ("give_way", "give_way_stop") for a in acts), acts
    assert "stand_on" not in acts and "close_quarters" not in acts
    assert all(t > 0 for t in run.turns(moving_only=True))    # any turn for a vessel under way is to starboard
    resumed_and_arrived(run)
    assert run.closest() > 2.0
    assert run.codes().count("ais_give_way") + run.codes().count("ais_stop") <= 2, run.codes()


@pytest.mark.parametrize("seed", range(6))
def test_crossing_from_port_stands_on_never_turns(seed):
    run = Run(crossing(-1), seed=seed)
    acts = run.actions()
    assert "give_way" not in acts and "give_way_stop" not in acts, acts
    assert any(a in ("stand_on", "close_quarters") for a in acts), acts
    assert run.turns() == []                           # course kept: no turn at all
    resumed_and_arrived(run)
    assert run.closest() > 2.0


@pytest.mark.parametrize("seed", range(6))
def test_head_on_turns_to_starboard_or_stops_then_resumes(seed):
    # Starts 60 ft ahead on the route and walks straight at the rover. When the phone puts the
    # walker a little to starboard, no starboard turn clears at 1.3 m/s closing and the rover stops.
    run = Run(walk((0.0, 60 * FT), (0.0, -30 * FT), t_go=4.0), seed=seed)
    acts = run.actions()
    assert any(a in ("give_way", "give_way_stop") for a in acts), acts
    assert "stand_on" not in acts and "close_quarters" not in acts
    assert all(t > 0 for t in run.turns(moving_only=True))
    resumed_and_arrived(run)
    assert run.closest() > 1.0


@pytest.mark.parametrize("seed", range(6))
def test_overtaken_by_a_walker_the_rover_stands_on(seed):
    # Starts 25 ft behind and 5 ft to port and walks past at 3.3 ft/s.
    run = Run(walk((-5 * FT, -25 * FT), (-5 * FT, 90 * FT), t_go=4.0), seed=seed)
    acts = run.actions()
    assert "give_way" not in acts and "give_way_stop" not in acts, acts
    assert all(t > 0 for t in run.turns(moving_only=True))
    resumed_and_arrived(run)


def test_overtaking_a_slower_vessel_keeps_clear_to_starboard():
    # At demo scale the rover (0.30 m/s) can only come up on something slower than still_m_s
    # (0.35 m/s), which is then not moving and kept clear of like the standing cases below.
    # The overtaking rule itself, with the rover's own speed given as 0.8 m/s:
    av, alerts = Avoidance(), []
    cmd = av.apply(go(), LAT, LON, 0.0, 0.8, [tgt(0.0, 8.0, sog=0.4, cog=0.0)], lambda *a: alerts.append(a[1]))
    assert av.action == "give_way" and av.against.role == "overtaking" and alerts == ["ais_give_way"]
    assert 0.0 < cmd.heading_cmd_deg_true <= 90.0


@pytest.mark.parametrize("side", [-1, +1])
@pytest.mark.parametrize("seed", range(4))
def test_standing_35_ft_beside_the_route_changes_nothing(side, seed):
    # Even with the phone's 5 m error pointing straight at the route.
    x = side * 35 * FT
    run = Run(standing(x, 25 * FT), seed=seed, bias_m=5.0, bias_deg=270.0 if side > 0 else 90.0)
    assert run.actions() == [None], run.actions()
    assert run.arrived() and run.arrive_s() < 50.0


@pytest.mark.parametrize("side", [-1, +1])
@pytest.mark.parametrize("seed", range(4))
def test_standing_30_ft_beside_the_route_never_stops_the_run(side, seed):
    # With the 5 m error pointing at the route the phone reads 13 ft off it: at most a turn away.
    x = side * 30 * FT
    run = Run(standing(x, 25 * FT), seed=seed, bias_m=5.0, bias_deg=270.0 if side > 0 else 90.0)
    assert run.ais_stopped_s() == 0.0, run.actions()
    assert run.codes().count("ais_give_way") <= 1
    assert all(t * side < 0 for t in run.turns())          # any turn is away from the person
    resumed_and_arrived(run)
    assert run.arrive_s() < 60.0


@pytest.mark.parametrize("seed", range(6))
def test_standing_on_the_route_is_gone_round(seed):
    # Not under way, so passed on the side that needs the smaller turn (starboard on a tie).
    run = Run(standing(0.0, 30 * FT), seed=seed)
    acts = run.actions()
    assert acts[:2] == [None, "give_way"], acts
    assert run.ais_stopped_s() == 0.0
    assert run.codes().count("ais_give_way") <= 2, run.codes()   # a second one only widens the same turn
    assert len({t > 0 for t in run.turns()}) == 1                  # one side, never both
    resumed_and_arrived(run)
    assert run.closest() > 2.5
    assert run.arrive_s() < 80.0


@pytest.mark.parametrize("seed", range(8))
def test_standing_on_the_route_with_5_m_of_bias_never_stops_the_run(seed):
    # The rover keeps clear of where the phone says it is, which can be 5 m from the person:
    # with the error across the route it drives past the person without reacting. That is the
    # limit of a phone's GPS, and why the person on the route is not the demo.
    run = Run(standing(0.0, 30 * FT), seed=seed, bias_m=5.0)
    assert run.ais_stopped_s() == 0.0, run.actions()
    assert run.closest_to_reported() > 2.0
    resumed_and_arrived(run)
    assert run.arrive_s() < 90.0


NOISY = dict(jitter_m=5.0 / math.sqrt(2.0))     # 5 m radial, every report on its own


@pytest.mark.parametrize("seed", range(8))
def test_reports_with_5_m_of_noise_each_crossing_does_not_twitch(seed):
    run = Run(crossing(+1), seed=seed, **NOISY)
    codes = run.codes()
    assert codes.count("ais_give_way") + codes.count("ais_stop") <= 2, codes
    assert all(t > 0 for t in run.turns(moving_only=True))
    resumed_and_arrived(run)


@pytest.mark.parametrize("seed", range(8))
def test_reports_with_5_m_of_noise_each_standing_beside_never_stops_the_run(seed):
    run = Run(standing(-30 * FT, 25 * FT), seed=seed, **NOISY)
    assert run.ais_stopped_s() == 0.0, run.actions()
    assert run.codes().count("ais_give_way") <= 1, run.codes()
    resumed_and_arrived(run)
    assert run.arrive_s() < 70.0


def test_the_old_rover_numbers_react_to_a_phone_standing_30_ft_aside():
    """Why the numbers changed: with 10 to 12 m passing distances a bystander moves the whole run."""
    run = Run(standing(-30 * FT, 25 * FT), params=ROVER_WIDE, seconds=90.0, jitter_m=0.0)
    assert run.actions()[1] in ("give_way", "give_way_stop"), run.actions()


# The pieces, one at a time.

LAT, LON = SIM_ORIGIN


def tgt(east, north, sog=None, cog=None, age=None, stale=False, mmsi=1):
    lat, lon = local_to_latlon(east, north, LAT, LON)
    return Target(mmsi, lat, lon, sog, cog, "PHONE", stale, age)


def test_l4_age_reaches_the_target():
    t = target_from_l4({"mmsi": 1, "lat": LAT, "lon": LON, "sog_kn": 2.0, "cog_deg": 90.0, "age_s": 3.5})
    assert t.age_s == pytest.approx(3.5)
    assert target_from_l4({"mmsi": 1, "lat": LAT, "lon": LON}).age_s is None


def test_a_moving_report_is_carried_forward_by_its_age():
    t = carried_forward(tgt(0.0, 0.0, sog=1.0, cog=90.0, age=4.0), ROVER)
    assert range_bearing(LAT, LON, t.lat, t.lon) == pytest.approx((4.0, 90.0), abs=0.01)
    still = carried_forward(tgt(0.0, 0.0, sog=0.0, cog=None, age=4.0), ROVER)
    assert (still.lat, still.lon) == (LAT, LON)


def test_reports_older_than_stale_s_are_ignored():
    keep = usable([tgt(0, 5, age=ROVER.stale_s - 1), tgt(0, 5, age=ROVER.stale_s + 1, mmsi=2),
                   tgt(0, 5, age=1.0, stale=True, mmsi=3), tgt(0, 5, mmsi=4)], ROVER)
    assert [t.mmsi for t in keep] == [1, 4]


def go():
    return NavCommand(AUTO, CRUISE, 0.0, 0.0)


def noop(*_a):
    pass


def test_a_still_target_sits_at_the_mean_of_its_reports():
    av = Avoidance()
    for x in (-1.0, 1.0, -1.0, 1.0):
        av.apply(go(), LAT, LON, 0.0, 0.3, [tgt(x, 20.0, sog=0.0)], noop)
    e = av.encounters[0]
    assert range_bearing(LAT, LON, e.target.lat, e.target.lon)[1] == pytest.approx(0.0, abs=0.1)
    av.apply(go(), LAT, LON, 0.0, 0.3, [tgt(1.0, 20.0, sog=1.0, cog=270.0)], noop)   # walking: no mean
    assert av.encounters[0].target.lon > LON


def test_still_and_moving_targets_have_their_own_passing_distances():
    av = Avoidance()
    # 4 m to the side of the route, still: outside still_cpa_m (3 m), so no danger
    av.apply(go(), LAT, LON, 0.0, 0.3, [tgt(-4.0, 10.0, sog=0.0)], noop)
    assert av.action is None and not av.encounters[0].danger
    # the same place, crossing at walking pace: inside cpa_m (6 m)
    av = Avoidance()
    av.apply(go(), LAT, LON, 0.0, 0.3, [tgt(-6.0, 6.0, sog=WALK, cog=90.0)], noop)
    assert av.encounters[0].danger


def test_arknav_ais_off_lists_targets_and_changes_nothing(monkeypatch):
    monkeypatch.setenv("ARKNAV_AIS", "off")
    av = Avoidance()
    cmd = av.apply(go(), LAT, LON, 0.0, 0.3, [tgt(0.0, 8.0, sog=0.0)], noop)
    assert av.action is None and cmd.heading_cmd_deg_true == 0.0 and cmd.speed_request == CRUISE
    assert av.encounters and av.snapshot()["targets"][0]["danger"]


def test_arknav_ais_wide_puts_back_the_old_numbers(monkeypatch):
    monkeypatch.setenv("ARKNAV_AIS", "wide")
    assert Avoidance().params == ROVER_WIDE
    monkeypatch.delenv("ARKNAV_AIS")
    assert Avoidance().params == ROVER


def test_snapshot_carries_the_report_age():
    av = Avoidance()
    av.apply(go(), LAT, LON, 0.0, 0.3, [tgt(0.0, 8.0, sog=0.0, age=2.5)], noop)
    assert av.snapshot()["targets"][0]["age_s"] == pytest.approx(2.5)


def test_stop_is_left_alone():
    av = Avoidance()
    cmd = av.apply(NavCommand(AUTO, STOP), LAT, LON, 0.0, 0.0, [tgt(0.0, 3.0, sog=0.0)], noop)
    assert cmd.speed_request == STOP and av.action is None
