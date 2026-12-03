import math

import pytest

from arknav.guidance import CRUISE, SLOW, STOP, AUTO, NavCommand
from arknav.helm import Helm, Station
from arknav.obstacles import ROVER, ROVER_LEGACY, Dodge, ObstacleMap, PassPlanner, passing
from arknav.rover import DryLink, Rover
from arknav.vision import Detection, Sighting, VisionParams, VisionSource
from arknav.guidance import wrap180
from arknav.frames import local_to_latlon

DT = 0.1


def seen(t, bx, by):
    return Sighting(t, bx, by, 1.0, 0.0, 0.9, bx, by)


def alerts():
    out = []
    return out, lambda level, code, text: out.append(code)


def cmd(heading, speed=CRUISE):
    return NavCommand(AUTO, speed, heading, 0.0)


def test_obstacle_counts_after_three_frames_and_merges_nearby_sightings():
    m = ObstacleMap(ROVER_LEGACY)
    for i, (x, y) in enumerate([(0.0, 2.0), (0.1, 2.0), (-0.1, 2.05)]):
        m.update(i * 0.2, [seen(i * 0.2, x, y)], 0.0, 0.0, 180.0)   # facing away: not in view
        assert len(m.obstacles) == 1
        assert bool(m.confirmed()) == (i == 2)
    o = m.confirmed()[0]
    assert o.x == pytest.approx(0.0, abs=0.05) and o.y == pytest.approx(2.017, abs=0.01)


def test_one_frame_counts_once():
    m = ObstacleMap(ROVER_LEGACY)
    m.update(0.0, [seen(0.0, 0, 2), seen(0.0, 0.05, 2), seen(0.0, 0, 2.05)], 0, 0, 180.0)
    assert m.obstacles[0].n == 1 and not m.confirmed()


def test_far_apart_sightings_are_two_obstacles():
    m = ObstacleMap(ROVER_LEGACY)
    m.update(0.0, [seen(0.0, 0, 2), seen(0.0, 1.0, 2)], 0, 0, 180.0)
    assert len(m.obstacles) == 2


def test_forgotten_when_in_plain_view_and_not_seen():
    m = ObstacleMap(ROVER_LEGACY)
    for i in range(3):
        m.update(i * 0.2, [seen(i * 0.2, 0, 2)], 0, 0, 0.0)
    m.update(2.0, [], 0, 0, 0.0)            # 1.6 s unseen: kept
    assert m.confirmed()
    m.update(3.0, [], 0, 0, 0.0)            # 2.6 s unseen, straight ahead at 2 m: a false alarm or moved
    assert not m.obstacles


def test_kept_while_out_of_view_then_forgotten_after_forget_s():
    m = ObstacleMap(ROVER_LEGACY)
    for i in range(3):
        m.update(i * 0.2, [seen(i * 0.2, 0.5, 0.0)], 0, 0, 0.0)   # abeam, out of the camera's view
    m.update(20.0, [], 0, 0, 0.0)
    assert m.confirmed()
    m.update(31.0, [], 0, 0, 0.0)
    assert not m.obstacles


def test_not_forgotten_in_view_while_vision_is_silent():
    m = ObstacleMap(ROVER_LEGACY)
    for i in range(3):
        m.update(i * 0.2, [seen(i * 0.2, 0, 2)], 0, 0, 0.0)
    m.update(5.0, [], 0, 0, 0.0, vision_alive=False)
    assert m.confirmed()


def test_passing_distance_ahead_only():
    class O:
        def __init__(self, x, y):
            self.x, self.y = x, y
    obs = [O(0.3, 2.0), O(0.0, -1.0)]       # one ahead and 0.3 m to starboard, one behind
    assert passing(0, 0, 0.0, obs, 3.0) == pytest.approx(0.3)
    assert passing(0, 0, 0.0, obs, 1.5) == math.inf      # beyond look_m
    assert passing(0, 0, 0.0, obs, 3.0, upto_m=1.0) == math.inf   # beyond the waypoint


class O:
    def __init__(self, x, y):
        self.x, self.y = x, y


def test_dodge_turns_the_clearer_way_slows_and_hands_back():
    d, (out, alert) = Dodge(), alerts()
    obs = [O(0.1, 2.0)]                     # just to starboard of the line north
    c = d.apply(cmd(0.0), 0, 0, 0.0, obs, alert)
    assert d.action == "around" and d.side == -1 and c.speed_request == SLOW
    assert passing(0, 0, c.heading_cmd_deg_true, obs, ROVER_LEGACY.look_m) >= ROVER_LEGACY.clear_m + ROVER_LEGACY.margin_m
    assert wrap180(c.heading_cmd_deg_true) < 0 and out == ["obstacle_around"]
    c = d.apply(cmd(0.0), 0.0, 2.5, 0.0, obs, alert)    # past it
    assert d.action is None and d.resumed and c.heading_cmd_deg_true == 0.0 and out[-1] == "obstacle_clear"


def test_dodge_keeps_its_side():
    d, (out, alert) = Dodge(), alerts()
    d.apply(cmd(0.0), 0, 0, 0.0, [O(0.1, 2.0)], alert)
    assert d.side == -1
    c = d.apply(cmd(0.0), 0, 0.3, 0.0, [O(-0.05, 2.0)], alert)   # the cone now reads a touch to port
    assert d.side == -1 and wrap180(c.heading_cmd_deg_true) < 0


def test_dodge_starboard_on_a_tie():
    d, (out, alert) = Dodge(), alerts()
    d.apply(cmd(0.0), 0, 0, 0.0, [O(0.0, 2.0)], alert)
    assert d.side == 1


def test_dodge_stops_when_there_is_no_way_round():
    d, (out, alert) = Dodge(), alerts()
    wall = [O(x * 0.3, 0.6) for x in range(-12, 13)]
    c = d.apply(cmd(0.0), 0, 0, 0.0, wall, alert)
    assert d.action == "blocked" and c.speed_request == STOP and out == ["obstacle_blocked"]


def test_dodge_leaves_stop_and_no_heading_alone():
    d, (out, alert) = Dodge(), alerts()
    c = d.apply(NavCommand(AUTO, STOP, 0.0, 0.0), 0, 0, 0.0, [O(0, 1)], alert)
    assert c.speed_request == STOP and d.action is None and not out


class Camera:
    """A link that sees cones placed on the map from the helm's pose (50 deg each side, 0.5 to 4 m)."""

    def __init__(self, helm, clock, cones):
        self.helm, self.clock, self.cones = helm, clock, cones
        self.items = []

    def frame(self):
        p = self.helm.base_pose()
        hdg = math.degrees(math.atan2(math.cos(p.heading), math.sin(p.heading)))
        dets = []
        for cx, cy in self.cones:
            dx, dy = cx - p.x, cy - p.y
            rng = math.hypot(dx, dy)
            rel = wrap180(math.degrees(math.atan2(dx, dy)) - hdg)
            if 0.5 <= rng <= 4.0 and abs(rel) <= 50.0:
                dets.append(Detection("obstacle", rel, rng, 0.8, 100.0 + self.clock[0]))
        self.items.append((self.clock[0], 100.0 + self.clock[0], 1, dets))

    def pop(self):
        out, self.items = self.items, []
        return out


def run_past(cones, target_north_m=6.0, seconds=90.0):
    clock = [0.0]
    helm = Helm()
    cam = Camera(helm, clock, cones)
    vision = VisionSource(cam, VisionParams(), wall=lambda: 100.0 + clock[0], mono=lambda: clock[0])
    st = Station(Rover(DryLink()), helm, vision=vision)
    p = helm.base_pose()
    helm.set_target(*local_to_latlon(p.x, p.y + target_north_m, *helm.origin))
    closest, codes = math.inf, []
    for _ in range(round(seconds / DT)):
        clock[0] += DT
        cam.frame()
        st.tick(clock[0], DT)
        p = helm.base_pose()
        closest = min([closest] + [math.hypot(cx - p.x, cy - p.y) for cx, cy in cones])
        if helm.guidance.status == "arrived":
            break
    return helm, closest, [a["code"] for a in helm.monitor.alerts]


def test_sim_goes_round_a_cone_on_the_line_and_arrives():
    helm, closest, codes = run_past([(0.0, 3.0)])
    assert helm.guidance.status == "arrived"
    assert closest >= 0.4                   # never within 0.4 m of the cone's centre
    assert "obstacle_around" in codes and "obstacle_clear" in codes


def test_sim_two_cones_offset():
    helm, closest, codes = run_past([(0.15, 2.5), (-0.3, 4.5)], target_north_m=7.0)
    assert helm.guidance.status == "arrived" and closest >= 0.4


def test_sim_cone_off_the_line_is_left_alone():
    helm, closest, codes = run_past([(1.5, 3.0)])
    assert helm.guidance.status == "arrived" and "obstacle_around" not in codes


# The smooth way round (PassPlanner, 18 Nov 2026) ---------------------------------------------

class OI:
    def __init__(self, id, x, y):
        self.id, self.x, self.y = id, x, y


def plan_once(obs, x=0.0, y=0.0, heading=0.0, goal=(0.0, 15.0), upto=math.inf, planner=None):
    pl, (out, alert) = planner or PassPlanner(), alerts()
    c = pl.apply(cmd(heading), x, y, heading, obs, alert, upto, goal=goal)
    return pl, c, out


def test_planner_leaves_a_clear_line_alone():
    pl, c, out = plan_once([OI(1, 1.5, 4.0)])
    assert pl.action is None and c.heading_cmd_deg_true == 0.0 and c.speed_request == CRUISE and not out


def test_planner_goes_round_the_near_side_once_with_a_small_early_turn_at_cruise():
    pl, c, out = plan_once([OI(1, 0.1, 5.0)])         # on the line, a touch to starboard, 5 m ahead
    assert pl.action == "around" and pl.side == -1 and out == ["obstacle_around"]
    assert c.speed_request == CRUISE                  # far enough ahead: no need to slow
    assert -12.0 < wrap180(c.heading_cmd_deg_true) < 0.0
    pass_pt = pl.plan.poly[1]
    assert pass_pt[1] == pytest.approx(5.0) and math.hypot(pass_pt[0] - 0.1, 0.0) == pytest.approx(
        ROVER.clear_m + ROVER.margin_m)


def test_planner_starboard_on_a_tie():
    pl, c, out = plan_once([OI(1, 0.0, 5.0)])
    assert pl.side == 1 and wrap180(c.heading_cmd_deg_true) > 0


def test_planner_takes_a_neighbour_into_account_when_choosing_the_side():
    # starboard would need to clear both cones (0.6 + 0.75 m off the line), port only 0.75 m
    pl, c, out = plan_once([OI(1, 0.0, 5.0), OI(2, 0.6, 6.0)])
    assert pl.side == -1
    assert all(_d(o, pl.plan.poly) >= ROVER.clear_m for o in (OI(1, 0.0, 5.0), OI(2, 0.6, 6.0)))


def _d(o, poly):
    from arknav.obstacles import _poly_dist
    return _poly_dist(o, poly)


def test_planner_gives_a_cluster_two_pass_points():
    pl, c, out = plan_once([OI(1, 0.0, 4.0), OI(2, 0.2, 5.5)])
    assert pl.plan.npass == 2
    assert pl.plan.poly[1][1] == pytest.approx(4.0) and pl.plan.poly[2][1] == pytest.approx(5.5)


def test_planner_commits_small_wobbles_do_not_replan_or_flip():
    pl, c, out = plan_once([OI(1, 0.05, 5.0)])
    first, side = pl.plan, pl.side
    headings = []
    for i in range(20):                               # the estimate wobbles 0.1 m either side of the line
        wob = 0.1 if i % 2 else -0.1
        alert = lambda *a: out.append(a[1])
        c = pl.apply(cmd(0.0), 0.0, 0.1 * i, 0.0, [OI(1, wob, 5.0)], alert, goal=(0.0, 15.0))
        headings.append(c.heading_cmd_deg_true)
    assert pl.plan is first and pl.side == side and pl.replans == 0
    assert out == ["obstacle_around"]
    assert max(abs(wrap180(a - b)) for a, b in zip(headings, headings[1:])) < 2.0


def test_planner_replans_on_the_same_side_when_the_obstacle_moves():
    pl, c, out = plan_once([OI(1, 0.05, 5.0)])
    side = pl.side
    alert = lambda *a: out.append(a[1])
    c = pl.apply(cmd(0.0), 0.0, 0.5, 0.0, [OI(1, 0.05, 6.0)], alert, goal=(0.0, 15.0))   # moved 1 m out
    assert pl.replans == 1 and pl.side == side and out == ["obstacle_around"]
    assert pl.plan.poly[1][1] == pytest.approx(6.0)


def test_planner_replans_round_a_new_obstacle_in_its_path():
    pl, c, out = plan_once([OI(1, 0.0, 5.0)])          # starboard
    path = pl.plan.poly
    intruder = OI(2, path[1][0], path[1][1] - 0.3)     # right on the way to the pass point
    alert = lambda *a: out.append(a[1])
    pl.apply(cmd(0.0), 0.0, 0.2, 0.0, [OI(1, 0.0, 5.0), intruder], alert, goal=(0.0, 15.0))
    assert pl.replans == 1 and 2 in pl.plan.ids
    assert _d(intruder, pl.plan.poly) >= ROVER.clear_m


def test_planner_hands_back_when_the_obstacle_is_gone():
    pl, c, out = plan_once([OI(1, 0.0, 5.0)])
    alert = lambda *a: out.append(a[1])
    c = pl.apply(cmd(0.0), 0.0, 1.0, 0.0, [], alert, goal=(0.0, 15.0))
    assert pl.action is None and pl.resumed and c.heading_cmd_deg_true == 0.0 and out[-1] == "obstacle_clear"


def test_planner_hands_back_once_past_and_the_way_to_the_waypoint_is_clear():
    obs = [OI(1, 0.0, 5.0)]
    pl, c, out = plan_once(obs)
    alert = lambda *a: out.append(a[1])
    c = pl.apply(cmd(0.0), 0.75, 5.3, 0.0, obs, alert, goal=(0.0, 15.0))   # just past the pass point
    assert pl.action is None and pl.resumed and out[-1] == "obstacle_clear"


def test_planner_stops_only_when_there_is_no_way_round():
    wall = [OI(i, x * 0.3, 3.0) for i, x in enumerate(range(-12, 13))]
    pl, c, out = plan_once(wall)
    assert pl.action == "blocked" and c.speed_request == STOP and out == ["obstacle_blocked"]
    alert = lambda *a: out.append(a[1])
    c = pl.apply(cmd(0.0), 0.0, 0.0, 0.0, [], alert, goal=(0.0, 15.0))   # the wall is gone
    assert pl.action is None and c.speed_request == CRUISE


def test_planner_slows_only_when_the_obstacle_is_found_late_and_close():
    pl, c, out = plan_once([OI(1, 0.0, 0.9)])          # under a metre ahead: a sharp leg
    assert pl.action == "around" and c.speed_request == SLOW


def test_planner_ignores_what_lies_past_the_capsule():
    # During the approach the helm passes upto_m: the capsule's range less clear_m.
    pl, c, out = plan_once([OI(1, 0.0, 4.0)], upto=3.5, goal=None)
    assert pl.action is None and not out


def test_planner_leaves_stop_and_no_heading_alone():
    pl, (out, alert) = PassPlanner(), alerts()
    c = pl.apply(NavCommand(AUTO, STOP, 0.0, 0.0), 0, 0, 0.0, [OI(1, 0, 1)], alert)
    assert c.speed_request == STOP and pl.action is None and not out


def test_smooth_map_uses_only_ranges_the_cone_fit_covers_and_five_frames():
    m = ObstacleMap(ROVER)
    far = Sighting(0.0, 0.0, 9.0, 9.0, 0.0, 0.9, 0.0, 9.0)
    m.update(0.0, [far], 0, 0, 180.0)
    assert not m.obstacles                              # 9 m: past the fit's 7.9 m
    for i in range(5):
        s = Sighting(i * 0.1, 0.0, 3.0, 3.0, 0.0, 0.9, 0.0, 3.0)
        m.update(i * 0.1, [s], 0, 0, 180.0)
        assert bool(m.confirmed()) == (i == 4)


def test_smooth_map_trusts_near_sightings_more_than_far_ones():
    m = ObstacleMap(ROVER)
    m.update(0.0, [Sighting(0.0, 0, 5.6, 6.0, 0, 0.9, 0.0, 5.6)], 0, 0, 180.0)   # far: reads 0.4 m short
    m.update(0.1, [Sighting(0.1, 0, 6.0, 2.0, 0, 0.9, 0.0, 6.0)], 0, 4.0, 180.0)  # 2 m away: right
    assert m.obstacles[0].y == pytest.approx(6.0, abs=0.05)


def test_vision_drops_an_obstacle_on_the_capsule_bearing_in_the_same_frame():
    class Link:
        def __init__(self):
            self.items = [(0.0, 100.0, 1, [Detection("capsule", 2.0, 9.1, 0.8, 100.0),
                                           Detection("obstacle", 3.5, 6.5, 0.8, 100.0),
                                           Detection("obstacle", -20.0, 3.0, 0.8, 100.0)])]

        def pop(self):
            out, self.items = self.items, []
            return out
    v = VisionSource(Link(), VisionParams(), wall=lambda: 100.0, mono=lambda: 0.0)
    v.read(0.0, 0.0, 0.0, 0.0)
    assert len(v.obstacle_sightings) == 1 and v.obstacle_sightings[0].range_m == 3.0
