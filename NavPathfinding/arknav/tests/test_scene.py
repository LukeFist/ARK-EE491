"""Scene tests: the whole helm on the rover model fitted to 17 Nov (arknav/scene.py)."""

import pytest

from arknav.scene import CONES, TRANSIT_M, transit_scene


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_smooth_transit_past_two_cones_keeps_cruise_and_arrives(seed):
    s = transit_scene("smooth", seed)
    m = s.measures()
    assert m["arrived_s"] is not None
    assert m["pivots"] == 0 and m["stops"] == 0 and m["wheels_stopped_s"] == 0
    assert m["slow_s_dodge"] == 0                       # the way round never asked for SLOW
    assert m["slow_s_total"] < 5.0                      # only guidance's last 3.5 m before the waypoint
    assert m["heading_jumps_over_3deg"] <= 6
    assert min(m["closest_m"]) >= s.helm.dodge.params.clear_m
    assert m["arrived_s"] < 60.0                        # 15.3 m to the 3 m arrival circle at 0.30 m/s is 51 s


def test_smooth_beats_legacy_on_the_same_scene():
    smooth, legacy = transit_scene("smooth", 1).measures(), transit_scene("legacy", 1).measures()
    assert smooth["slow_s_total"] < legacy["slow_s_total"]
    assert smooth["heading_jumps_over_3deg"] < legacy["heading_jumps_over_3deg"]
    assert smooth["arrived_s"] < legacy["arrived_s"]


# Capsule memory (18 Nov 2026) ------------------------------------------------------------------

import math

from arknav import mission as missions
from arknav.approach import ROVER_MEMORY
from arknav.scene import Scene


def mission_to_capsule(capsule, cones, seed=1):
    """A mission whose drop point is where the vessel sits, so it orbits at once; the capsule
    straight ahead is tracked from the orbit and the approach starts."""
    s = Scene(cones=cones, capsule=capsule, seed=seed)
    st = s.station
    assert st.start_mission(s.latlon(0.0, 0.5)) is None
    phases = []

    def note(sc):
        ph = sc.station.mission.phase
        if not phases or phases[-1] != ph:
            phases.append(ph)
    s.on_tick = note
    return s, phases


def codes(s):
    return [a["code"] for a in s.helm.monitor.alerts]


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_approach_goes_round_a_cone_loses_the_capsule_15_s_and_still_hands_off(seed):
    s, phases = mission_to_capsule((0.3, 12.0), [(0.0, 6.0)], seed)
    hidden_from = []

    def hide_on_dodge(sc):
        if sc.station.mission.phase == missions.APPROACH and sc.helm.dodge.action == "around" and not hidden_from:
            hidden_from.append(sc.clock[0])
            sc.camera.hidden.append((sc.clock[0], sc.clock[0] + 15.0))   # the turn takes it out of view
    note = s.on_tick
    s.on_tick = lambda sc: (note(sc), hide_on_dodge(sc))
    s.run(150.0, until=lambda sc: sc.station.mission.phase == missions.HANDOFF)
    assert hidden_from, "the approach never had to go round the cone"
    assert s.station.mission.phase == missions.HANDOFF
    assert missions.SEARCH not in phases and s.helm.latched is None
    c = codes(s)
    assert "capsule_recall" in c and "capsule_in_sight" in c and "capsule_lost" not in c
    assert min(math.hypot(k["x"], k["y"] - 6.0) for k in s.ticks) >= s.helm.dodge.params.clear_m
    end = s.ticks[-1]
    assert abs(math.hypot(end["x"] - 0.3, end["y"] - 12.0) - s.station.approach.params.standoff_m) < 0.4


def test_capsule_really_gone_search_starts_only_after_the_look():
    s, phases = mission_to_capsule((0.3, 12.0), [])
    s.run(60.0, until=lambda sc: sc.station.mission.phase == missions.APPROACH and sc.model.y > 3.0)
    assert s.station.mission.phase == missions.APPROACH
    gone_at = s.clock[0]
    s.camera.capsule = None                                     # taken out of the water
    s.run(120.0, until=lambda sc: sc.station.mission.phase == missions.SEARCH)
    assert s.station.mission.phase == missions.SEARCH and s.helm.latched is None
    c = codes(s)
    assert c.index("capsule_recall") < c.index("capsule_look") < c.index("capsule_lost")
    searched_at = s.clock[0]
    assert searched_at - gone_at >= ROVER_MEMORY.look_s           # it looked before searching
    stopped = [k for k in s.ticks if k["t"] > gone_at and k["v_sent"] == 0.0]
    x, y = stopped[0]["x"], stopped[0]["y"]
    assert math.hypot(x - 0.3, y - 12.0) <= ROVER_MEMORY.look_m + 0.3   # it looked from where the camera should see it
    from arknav.frames import latlon_to_local
    cx, cy = latlon_to_local(*s.station.mission.search_centre, *s.helm.origin)
    assert math.hypot(cx - 0.3, cy - 12.0) < 1.0                 # searching round where it was last seen


# A cone and an AIS vessel at once ----------------------------------------------------------------

@pytest.mark.parametrize("seed", [1, 2, 3])
def test_give_way_turn_toward_a_cone_goes_round_the_cone(seed):
    """A person with the phone crosses from starboard; the AIS rules turn the rover 90 deg to starboard,
    and a cone sits on that new heading. The obstacles have the last say (they run after the AIS rules),
    so the turn goes round the cone and the rover still gives way."""
    from types import SimpleNamespace
    from arknav.colregs import Target
    s = Scene(cones=[(2.5, 1.9)], seed=seed)
    s.helm.set_target(*s.latlon(0.0, TRANSIT_M))
    log = []

    def phone(sc):
        t = sc.clock[0]
        walk = max(0.0, t - 6.0) * 0.8
        px, py = 8.0 - walk, 8.0                                # walking west across the route
        sc.helm.gnss = SimpleNamespace(targets=[Target(1, *sc.latlon(px, py), 0.8 if t >= 6.0 else 0.0, 270.0,
                                                       "PHONE", False, 0.0)])
        log.append((sc.helm.avoid.action, sc.helm.dodge.action, math.hypot(sc.model.x - px, sc.model.y - py)))
    s.on_tick = phone
    s.run(150.0, until=lambda sc: sc.helm.guidance.status == "arrived")
    assert any(a == "give_way" and d == "around" for a, d, _ in log)   # both at once
    m = s.measures()
    assert m["arrived_s"] is not None and min(m["closest_m"]) >= s.helm.dodge.params.clear_m
    assert min(r[2] for r in log) > 5.0                             # and still clear of the person
