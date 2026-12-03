import pytest

from arknav.frames import local_to_latlon
from arknav.guidance import CRUISE, STOP, Fix, Guidance
from arknav.progress import ROVER, ProgressMonitor

ORIGIN = (38.0386, -84.5039)


def at(east, north, heading=0.0, t=None):
    return Fix(*local_to_latlon(east, north, *ORIGIN), heading_true=heading, yaw_rate=0.0, sog=0.2, t=t)


def setup(north=5.0):
    g = Guidance()
    g.set_target(*local_to_latlon(0, north, *ORIGIN), at(0, 0))
    return g, ProgressMonitor()


def step(g, m, now, fix):
    return m.update(now, fix, g.update(fix), g)


def test_heading_reached_after_the_hold_time():
    g, m = setup()
    step(g, m, 0.0, at(0, 0, heading=2.0))
    assert not m.heading_reached
    step(g, m, ROVER.heading_hold_s + 0.01, at(0, 0, heading=2.0))
    assert m.heading_reached


def test_heading_not_reached_warns_after_the_timeout():
    g, m = setup()
    step(g, m, 0.0, at(0, 0, heading=90.0))
    step(g, m, ROVER.heading_timeout_s + 0.1, at(0, 0, heading=90.0))
    assert "heading_not_reached" in m.active
    assert m.alerts[-1]["code"] == "heading_not_reached"


def test_closing_is_unknown_then_true_then_false():
    g, m = setup()
    step(g, m, 0.0, at(0, 0))
    assert m.closing is None
    step(g, m, ROVER.progress_window_s, at(0, 1.0))
    assert m.closing is True
    step(g, m, 2 * ROVER.progress_window_s, at(0, 1.0))
    assert m.closing is False


def test_stall_forces_stop_until_reset():
    g, m = setup()
    now = 0.0
    cmd = None
    for _ in range(ROVER.stall_windows + 2):
        for _ in range(round(ROVER.progress_window_s / 0.5)):
            cmd = step(g, m, now, at(0, 1.0))           # heading reached, not moving
            now += 0.5
    assert m.stalled and cmd.speed_request == STOP and "stalled" in m.active
    m.reset()
    assert step(g, m, now, at(0, 1.0)).speed_request == CRUISE


def test_no_stall_while_still_turning():
    g, m = setup()
    now = 0.0
    for _ in range(round(5 * ROVER.progress_window_s / 0.5)):
        step(g, m, now, at(0, 1.0, heading=120.0))      # heading never reached
        now += 0.5
    assert not m.stalled


def test_off_track_raises_and_clears():
    g, m = setup()
    step(g, m, 0.0, at(ROVER.xte_alert_m + 0.1, 1.0))
    assert "off_track" in m.active
    step(g, m, 0.1, at(0.0, 1.2))
    assert "off_track" not in m.active


def test_stale_fix_stops_and_recovers():
    g, m = setup()
    cmd = step(g, m, 10.0, at(0, 1.0, t=10.0 - ROVER.fix_stale_s - 0.1))
    assert cmd.speed_request == STOP and cmd.heading_cmd_deg_true is None
    assert m.snapshot(g, cmd)["status"] == "no_fix"
    cmd = step(g, m, 10.1, at(0, 1.0, t=10.1))
    assert cmd.speed_request == CRUISE and "fix_stale" not in m.active


def test_eta_only_while_closing():
    g, m = setup()
    step(g, m, 0.0, at(0, 0))
    cmd = step(g, m, ROVER.progress_window_s, at(0, 1.0))
    snap = m.snapshot(g, cmd)
    assert snap["eta_s"] == pytest.approx(4.0 / (1.0 / ROVER.progress_window_s), rel=0.01)
