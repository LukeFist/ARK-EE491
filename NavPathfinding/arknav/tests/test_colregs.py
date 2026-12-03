import math
from dataclasses import replace

import pytest

from arknav.colregs import (CROSSING_PORT, CROSSING_STARBOARD, HEAD_ON, OVERTAKEN, OVERTAKING, ROVER, ROVER_WIDE,
                            STATIONARY, Avoidance, Target, assess, cpa, role_of, target_from_l4)

# The rule tests below were written on the rover numbers in use until 17 Nov 2026 (passing 10 to
# 12 m) and keep their geometry on those; the demo scale numbers are tested in test_ais_demo.py.
WIDE = ROVER_WIDE
from arknav.frames import heading_to_true_deg
from arknav.gnss import KNOT, FakeL4, L4Source, _move
from arknav.guidance import AUTO, CRUISE, ROVER_GPS, STOP, Guidance, NavCommand, range_bearing
from arknav.helm import Helm, sim_truth
from arknav.progress import ROVER_GPS as PROGRESS_GPS
from arknav.progress import ProgressMonitor

LAT, LON = 38.0, -84.5
DT = 0.1


def vessel(course_from_us, metres, cog, speed, mmsi=1, stale=False):
    lat, lon = _move(LAT, LON, course_from_us, metres)
    return Target(mmsi, lat, lon, speed, cog, None, stale)


class Alerts(list):
    def __call__(self, level, code, text):
        self.append(code)


def go(heading=0.0):
    return NavCommand(AUTO, CRUISE, heading, 0.0)


def test_cpa_of_a_vessel_coming_straight_at_us():
    c, t = cpa(0.0, 30.0, 0.0, -1.5)
    assert c == pytest.approx(0.0) and t == pytest.approx(20.0)


def test_cpa_of_a_vessel_moving_away_is_in_the_past():
    _, t = cpa(0.0, 30.0, 0.0, 1.0)
    assert t < 0


@pytest.mark.parametrize("rel, aspect, moving, role", [
    (2.0, -3.0, True, HEAD_ON),
    (5.0, 150.0, True, OVERTAKING),
    (170.0, 5.0, True, OVERTAKEN),
    (60.0, -60.0, True, CROSSING_STARBOARD),
    (-60.0, 60.0, True, CROSSING_PORT),
    (0.0, None, False, STATIONARY),
])
def test_roles(rel, aspect, moving, role):
    assert role_of(rel, aspect, moving) == role


def test_assess_crossing_from_starboard():
    # 20 m to the north east, heading west at 0.5 m/s, across our bow while we go north
    e = assess(LAT, LON, 0.0, 0.0, 0.3, vessel(45.0, 20.0, 270.0, 0.5), ROVER)
    assert e.role == CROSSING_STARBOARD
    assert e.bearing_rel == pytest.approx(45.0, abs=0.5)


def test_l4_dict_to_target():
    t = target_from_l4({"mmsi": 5, "name": "PHONE", "lat": LAT, "lon": LON, "sog_kn": 2.0,
                        "cog_deg": 370.0, "stale": False})
    assert t.sog == pytest.approx(2.0 * KNOT) and t.cog == pytest.approx(10.0) and t.name == "PHONE"
    assert target_from_l4({"mmsi": 6, "lat": None, "lon": LON}) is None
    assert target_from_l4({"mmsi": 7, "lat": LAT, "lon": LON}).sog is None   # unknown stays None


def test_crossing_from_starboard_gives_way_to_starboard_then_clears():
    av, alerts = Avoidance(WIDE), Alerts()
    tg = vessel(45.0, 30.0, 270.0, 0.5)
    cmd = av.apply(go(), LAT, LON, 0.0, 0.3, [tg], alerts)
    assert av.action == "give_way" and alerts == ["ais_give_way"]
    assert WIDE.min_turn_deg <= av.turn_deg <= WIDE.max_turn_deg
    assert cmd.heading_cmd_deg_true == pytest.approx(av.turn_deg)    # starboard of north
    assert cmd.speed_request == CRUISE
    # the vessel has gone past to the west: the original heading clears it
    gone = vessel(290.0, 30.0, 270.0, 0.5)
    cmd = av.apply(go(), LAT, LON, 40.0, 0.3, [gone], alerts)
    assert av.action is None and av.resumed and alerts[-1] == "ais_clear"
    assert cmd.heading_cmd_deg_true == 0.0


def test_head_on_turns_to_starboard():
    av = Avoidance(WIDE)
    cmd = av.apply(go(), LAT, LON, 0.0, 0.3, [vessel(0.0, 40.0, 180.0, 0.5)], Alerts())
    assert av.action == "give_way" and av.against.role == HEAD_ON
    assert 0.0 < cmd.heading_cmd_deg_true <= 90.0


def test_crossing_from_port_stands_on_then_stops_when_close():
    av, alerts = Avoidance(WIDE), Alerts()
    cmd = av.apply(go(), LAT, LON, 0.0, 0.3, [vessel(-45.0, 14.0, 90.0, 0.5)], alerts)
    assert av.action == "stand_on" and cmd.heading_cmd_deg_true == 0.0 and cmd.speed_request == CRUISE
    cmd = av.apply(go(), LAT, LON, 0.0, 0.3, [vessel(-30.0, 5.0, 90.0, 0.5)], alerts)
    assert av.action == "close_quarters" and cmd.speed_request == STOP
    assert alerts == ["ais_stand_on", "ais_close_quarters"]


def test_a_stopped_vessel_ahead_is_kept_clear_of():
    av = Avoidance(WIDE)
    av.apply(go(), LAT, LON, 0.0, 0.3, [vessel(0.0, 15.0, None, None)], Alerts())
    assert av.action == "give_way" and av.against.role == STATIONARY


def test_stale_and_distant_targets_change_nothing():
    av = Avoidance()
    cmd = av.apply(go(), LAT, LON, 0.0, 0.3, [vessel(45.0, 14.0, 270.0, 0.5, stale=True),
                                               vessel(0.0, 3000.0, 180.0, 0.5, mmsi=2)], Alerts())
    assert av.action is None and cmd.heading_cmd_deg_true == 0.0 and len(av.encounters) == 1


def test_no_heading_request_is_left_alone():
    av = Avoidance()
    cmd = av.apply(NavCommand(AUTO, STOP), LAT, LON, 0.0, 0.0, [vessel(0.0, 5.0, 180.0, 0.5)], Alerts())
    assert cmd.speed_request == STOP and av.action is None


def test_crossing_too_close_to_turn_clear_stops_and_lets_it_pass_ahead():
    av, alerts = Avoidance(WIDE), Alerts()
    # 32 m off at 70 deg to starboard, crossing about 11 m ahead: no turn opens 12 m, stopping lets it by
    cmd = av.apply(go(), LAT, LON, 0.0, 0.3, [vessel(70.0, 32.0, 270.0, 0.5)], alerts)
    assert av.action == "give_way_stop" and cmd.speed_request == STOP and alerts == ["ais_stop"]


def test_head_on_too_close_takes_the_best_turn_not_a_stop():
    av, alerts = Avoidance(WIDE), Alerts()
    cmd = av.apply(go(), LAT, LON, 0.0, 0.3, [vessel(0.0, 20.0, 180.0, 0.5)], alerts)
    assert av.action == "give_way" and av.turn_deg == WIDE.max_turn_deg
    assert cmd.speed_request == CRUISE and alerts == ["ais_give_way"]


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


def crossing_run(avoid):
    """The sim helm on fake GPS sails 40 m north; a vessel is set to cross from starboard. Closest true distance."""
    clock = Clock()
    helm = Helm(guidance=Guidance(ROVER_GPS), monitor=ProgressMonitor(PROGRESS_GPS), use_gnss=True, avoid=avoid)
    link = FakeL4(lambda: sim_truth(helm), clock=clock, seed=3, sigma_m=0.3)
    src = L4Source(link, "fake")

    def tick(seconds, track=None):
        for _ in range(round(seconds / DT)):
            helm.set_gnss(src.read(clock.now, heading_to_true_deg(helm.base_pose().heading)))
            helm.tick(clock.now, DT)
            if track is not None:
                lat, lon, _, _ = sim_truth(helm)
                v = link._targets(clock.now)[0]
                track.append(range_bearing(lat, lon, v["lat"], v["lon"])[0])
            clock.now += DT

    tick(2.0)
    target = helm.ahead(40.0, 0.0)
    helm.set_target(*target)
    lat, lon, hdg, _ = sim_truth(helm)
    link.add_encounter("crossing_starboard", lat, lon, hdg, 0.5, speed=0.5, t_s=30.0)
    dist = []
    tick(250.0, dist)
    return helm, min(dist)


def test_sim_gives_way_and_still_arrives():
    helm, closest = crossing_run(Avoidance())
    codes = [a["code"] for a in helm.monitor.alerts]
    assert "ais_give_way" in codes and "ais_clear" in codes
    assert closest > 0.7 * ROVER.cpa_m
    assert helm.guidance.status == "arrived"


def test_the_crossing_scenario_is_a_real_collision_without_avoidance():
    _, closest = crossing_run(Avoidance(replace(ROVER, cpa_m=0.0, clear_m=0.0)))
    assert closest < 3.0
