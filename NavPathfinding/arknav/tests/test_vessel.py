"""Closed loop: Navigation (guidance, progress) driving each vessel stand in."""

import math
from dataclasses import replace

import pytest

from arknav.frames import heading_to_true_deg, local_to_latlon, true_deg_to_heading
from arknav.guidance import AUTO, MANUAL, ROVER, STOP, STOPPED, Fix, Guidance, NavCommand
from arknav.progress import ProgressMonitor
from arknav.rover import LEGACY_DRIVE, SMOOTH_DRIVE, RoverVessel, TurnRateLoop
from arknav.vessel import SimVessel

ORIGIN = (38.0386, -84.5039)
DT = 0.1


def ll(east, north):
    return local_to_latlon(east, north, *ORIGIN)


def sail(waypoints, start_true=0.0, seconds=120.0, params=ROVER):
    """Guidance and the sim vessel in a loop. Returns the vessel, guidance and path length."""
    vessel = SimVessel(heading=true_deg_to_heading(start_true))
    g, m = Guidance(params), ProgressMonitor()

    def fix():
        s = vessel.state
        return Fix(*ll(s.x, s.y), heading_to_true_deg(s.heading), s.r, s.v)

    g.set_route([ll(*w) for w in waypoints], fix())
    path, t = 0.0, 0.0
    while t < seconds and g.status != "arrived":
        f = fix()
        cmd = m.update(t, f, g.update(f), g)
        x, y = vessel.state.x, vessel.state.y
        vessel.follow(cmd, f, DT)
        path += math.hypot(vessel.state.x - x, vessel.state.y - y)
        t += DT
    return vessel, g, path


@pytest.mark.parametrize("east, north", [
    (0, 10), (10, 0), (0, -10), (-10, 0), (7, 7), (-3, -9), (2, 1.5), (0, 40)])
def test_sim_reaches_targets_without_circling(east, north):
    vessel, g, path = sail([(east, north)])
    assert g.status == "arrived"
    assert g.last_miss_m <= ROVER.pass_radius_m
    assert path < 1.3 * math.hypot(east, north) + 3.0


def test_sim_target_90_deg_right_from_rest():
    # 20 Oct floor run: the old autopilot circled this target.
    vessel, g, path = sail([(2, 0)])
    assert g.status == "arrived"
    assert path < 1.3 * 2.0 + 2.0


def test_unreachable_accept_radius_ends_by_the_pass_rule():
    vessel, g, path = sail([(0, 3)], params=replace(ROVER, accept_radius_m=0.001))
    assert g.status == "arrived" and g.last_miss_m < ROVER.pass_radius_m
    assert path < 4.0


def test_second_waypoint_behind():
    vessel, g, path = sail([(0, 3), (0.5, 0)])
    assert g.status == "arrived" and g.index == 1


def test_sim_stopped_halts_at_once_and_manual_passes_through():
    v = SimVessel()
    v.follow(NavCommand(MANUAL, drive={"thrust": 1.0, "steer": 0.0}), None, DT)
    assert v.thrust == 1.0 and v.state.v > 0
    v.follow(NavCommand(STOPPED, STOP), None, DT)
    assert (v.state.v, v.state.r) == (0.0, 0.0)


class FakeRover:
    """What the floor showed: in place it turns at 0.45 of Z once Z breaks the wheels
    free; while driving forward it turns at only 0.1 of Z."""

    def __init__(self, heading=math.pi / 2):
        self.x = self.y = 0.0
        self.heading = heading
        self.v = self.r = 0.0

    def step(self, v, z, dt):
        if v < 0.01:
            want = 0.45 * z if abs(z) >= 1.0 else 0.0
        else:
            want = 0.1 * z
        self.r += (want - self.r) * min(1.0, dt / 0.15)    # wheels take a moment
        self.v = v
        self.heading += self.r * dt
        self.x += v * math.cos(self.heading) * dt
        self.y += v * math.sin(self.heading) * dt

    def fix(self):
        return Fix(*ll(self.x, self.y), heading_to_true_deg(self.heading), self.r, self.v)


def drive_rover(target, seconds=60.0):
    rover, vessel = FakeRover(), RoverVessel(TurnRateLoop())
    g, m = Guidance(), ProgressMonitor()
    g.set_target(*ll(*target), rover.fix())
    phases, path, t = [], 0.0, 0.0
    while t < seconds and g.status != "arrived":
        f = rover.fix()
        cmd = m.update(t, f, g.update(f), g)
        v, z = vessel.follow(cmd, f, DT)
        x, y = rover.x, rover.y
        rover.step(v, z, DT)
        path += math.hypot(rover.x - x, rover.y - y)
        if not phases or phases[-1] != vessel.phase:
            phases.append(vessel.phase)
        t += DT
    return rover, g, phases, path


def test_rover_turns_in_place_then_drives_to_a_target_90_deg_right():
    rover, g, phases, path = drive_rover((2.0, 0.0))
    assert g.status == "arrived"
    assert phases[:2] == ["turning", "driving"]
    assert math.hypot(rover.x - 2.0, rover.y) < ROVER.pass_radius_m
    assert abs(rover.y) < 0.15                     # turned first, so no wide arc
    assert path < 2.6


def test_rover_turn_phase_has_hysteresis():
    vessel = RoverVessel(TurnRateLoop(), LEGACY_DRIVE)
    fix = Fix(*ORIGIN, 0.0, 0.0, 0.0)
    cmd = NavCommand(AUTO, "cruise", 0.0, 25.0)
    vessel.follow(cmd, fix, DT)
    assert vessel.phase == "turning"
    for err in (18.0, 10.0, 5.0):                  # under the start threshold, not yet done
        cmd.heading_error_deg = err
        vessel.follow(cmd, fix, DT)
        assert vessel.phase == "turning"
    cmd.heading_error_deg = 3.0
    vessel.follow(cmd, fix, DT)
    assert vessel.phase == "driving"


def test_smooth_drive_steers_modest_errors_on_the_move_and_hands_a_pivot_over_early():
    vessel = RoverVessel(TurnRateLoop())             # SMOOTH_DRIVE is the default
    assert vessel.drive == SMOOTH_DRIVE
    fix = Fix(*ORIGIN, 0.0, 0.0, 0.0)
    cmd = NavCommand(AUTO, "cruise", 0.0, 30.0)
    v, z = vessel.follow(cmd, fix, DT)
    assert vessel.phase == "driving" and v == SMOOTH_DRIVE.v_cruise and z < 0   # 30 deg starboard: steer right, keep going
    cmd.heading_error_deg = 60.0
    vessel.follow(cmd, fix, DT)
    assert vessel.phase == "turning"
    cmd.heading_error_deg = 12.0
    vessel.follow(cmd, fix, DT)
    assert vessel.phase == "turning"
    cmd.heading_error_deg = 9.0
    v, z = vessel.follow(cmd, fix, DT)
    assert vessel.phase == "driving" and v == SMOOTH_DRIVE.v_cruise


def test_smooth_turn_loop_restarts_the_integral_when_the_rover_breaks_free():
    loop = TurnRateLoop(reset_on_reversal=True)
    for _ in range(10):                               # wheels stuck: the integral grows
        loop.command(0.3, -0.2, 0.0, DT)
    assert loop.integral < -0.2
    loop.command(0.3, -0.2, -0.6, DT)                 # broke free and spinning past the rate asked
    assert loop.integral > 0.0                        # restarted, now easing off
    legacy = TurnRateLoop()
    for _ in range(10):
        legacy.command(0.3, -0.2, 0.0, DT)
    legacy.command(0.3, -0.2, -0.6, DT)
    assert legacy.integral < -0.2                     # the old loop keeps pushing the same way


def test_rover_stop_is_exactly_zero_with_a_clean_integral():
    vessel = RoverVessel(TurnRateLoop())
    fix = Fix(*ORIGIN, 0.0, 0.0, 0.0)
    for _ in range(10):
        vessel.follow(NavCommand(AUTO, "cruise", 0.0, 2.0), fix, DT)
    assert vessel.follow(NavCommand(AUTO, STOP), fix, DT) == (0.0, 0.0)
    assert vessel.loop.integral == 0.0
    assert vessel.follow(NavCommand(STOPPED, STOP), fix, DT) == (0.0, 0.0)


def test_manual_astern_drives_backwards():
    sim = SimVessel()
    for _ in range(20):
        sim.follow(NavCommand(MANUAL, drive={"thrust": -0.5, "steer": 0.0}), None, DT)
    assert sim.thrust == -0.5 and sim.state.v < 0
    rover = RoverVessel(TurnRateLoop())
    fix = Fix(*ORIGIN, 0.0, 0.0, 0.0)
    v, z = rover.follow(NavCommand(MANUAL, drive={"thrust": -0.5, "steer": 0.0}), fix, DT)
    assert v == -0.5 * RoverVessel.V_MANUAL_MAX and z == 0.0


@pytest.mark.parametrize("module", ["guidance", "progress"])
def test_navigation_never_imports_the_vessel_side(module):
    import ast
    from pathlib import Path
    tree = ast.parse((Path(__file__).parent.parent / "arknav" / f"{module}.py").read_text())
    names = {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)}
    names |= {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
    assert not names & {"arknav.physics", "arknav.vessel", "arknav.rover"}
