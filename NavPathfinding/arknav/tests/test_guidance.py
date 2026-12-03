import math

import pytest

from arknav.frames import local_to_latlon
from arknav.guidance import CRUISE, ROVER, SLOW, STOP, Fix, Guidance, Leg, range_bearing, wrap180

ORIGIN = (38.0386, -84.5039)
DT = 0.1


def haversine(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = (math.sin((p2 - p1) / 2) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2)
    return 2 * 6371008.8 * math.asin(math.sqrt(a))


@pytest.mark.parametrize("east, north, bearing", [
    (0, 100, 0.0), (100, 0, 90.0), (0, -100, 180.0), (-100, 0, 270.0), (50, 50, 45.0)])
def test_bearing_directions(east, north, bearing):
    rng, brg = range_bearing(*ORIGIN, *local_to_latlon(east, north, *ORIGIN))
    assert rng == pytest.approx(math.hypot(east, north), rel=1e-3)
    assert wrap180(brg - bearing) == pytest.approx(0.0, abs=0.05)


@pytest.mark.parametrize("km", [0.1, 1.0, 3.0])
def test_flat_range_close_to_great_circle_over_a_few_km(km):
    far = local_to_latlon(km * 600, km * 800, *ORIGIN)
    flat, _ = range_bearing(*ORIGIN, *far)
    assert flat == pytest.approx(haversine(*ORIGIN, *far), rel=0.01)


def at(east, north, heading=0.0, t=None):
    return Fix(*local_to_latlon(east, north, *ORIGIN), heading_true=heading, yaw_rate=0.0, sog=0.2, t=t)


def ll(east, north):
    return local_to_latlon(east, north, *ORIGIN)


@pytest.mark.parametrize("course, east, north, cross", [
    (0.0, 1.0, 2.0, 1.0),       # leg north, vessel east of it: starboard
    (0.0, -1.0, 2.0, -1.0),
    (90.0, 2.0, -1.0, 1.0),     # leg east, vessel south of it: starboard
    (90.0, 2.0, 1.0, -1.0)])
def test_leg_frame_signs(course, east, north, cross):
    far = (0.0, 10.0) if course == 0.0 else (10.0, 0.0)
    leg = Leg(ll(0, 0), ll(*far))
    along, xte = leg.frame(*ll(east, north))
    assert leg.course_deg == pytest.approx(course, abs=0.01)
    assert along == pytest.approx(2.0, abs=1e-3)
    assert xte == pytest.approx(cross, abs=1e-3)


def test_on_the_leg_the_heading_is_the_leg_course():
    g = Guidance()
    g.set_target(*ll(0, 5), at(0, 0))
    cmd = g.update(at(0, 1, heading=10.0))
    assert cmd.heading_cmd_deg_true == pytest.approx(0.0, abs=0.01)
    assert cmd.heading_error_deg == pytest.approx(-10.0, abs=0.01)   # bow is 10 deg to starboard
    assert cmd.speed_request == CRUISE


@pytest.mark.parametrize("east, toward", [(0.5, -1), (-0.5, 1)])
def test_off_the_leg_it_points_back(east, toward):
    g = Guidance()
    g.set_target(*ll(0, 5), at(0, 0))
    h = wrap180(g.update(at(east, 1)).heading_cmd_deg_true)
    assert h * toward > 0 and abs(h) == pytest.approx(math.degrees(math.atan2(0.5, ROVER.lookahead_m)), abs=0.1)


def test_course_near_north_wraps():
    g = Guidance()
    g.set_target(*ll(-0.1, 5), at(0, 0))            # leg course just under 360
    h = g.update(at(0.3, 1)).heading_cmd_deg_true   # starboard of it: points back to port
    assert 300 < h < 360


def test_heading_freezes_near_the_waypoint_and_slows():
    g = Guidance()
    g.set_target(*ll(0, 5), at(0, 0))
    cmd = g.update(at(0.15, 4.8))                   # off track, inside freeze and slow radii
    assert cmd.heading_cmd_deg_true == pytest.approx(0.0, abs=0.01)
    assert cmd.speed_request == SLOW


def test_reached_stops_and_latches():
    g = Guidance()
    g.set_target(*ll(0, 2), at(0, 0))
    cmd = g.update(at(0, 1.95))
    assert g.status == "arrived" and g.events.reached
    assert cmd.speed_request == STOP and cmd.heading_cmd_deg_true is None
    assert g.update(at(0, 1.0)).speed_request == STOP           # drifted back: still arrived


def test_passed_close_counts_and_reports_the_miss():
    g = Guidance()
    g.set_target(*ll(0, 2), at(0, 0))
    g.update(at(0.3, 1.5))
    g.update(at(0.3, 2.05))                          # beyond the line, 0.3 m out
    assert g.events.passed and g.status == "arrived"
    assert g.last_miss_m == pytest.approx(math.hypot(0.3, 0.05), abs=1e-3)


def test_crossing_far_out_builds_a_new_leg_from_here():
    g = Guidance()
    g.set_target(*ll(0, 2), at(0, 0))
    g.update(at(1.5, 2.2))                           # beyond the line, 1.5 m out
    assert g.events.replan and g.status == "underway"
    assert g.leg.start == pytest.approx(ll(1.5, 2.2))
    assert g.cross_track_m == pytest.approx(0.0, abs=1e-6)


def test_next_leg_starts_where_the_vessel_is():
    g = Guidance()
    g.set_route([ll(0, 2), ll(2, 2)], at(0, 0))
    g.update(at(0.2, 2.02))                          # passes the first
    assert g.index == 1 and g.leg.start == pytest.approx(ll(0.2, 2.02))


def test_no_target_asks_for_stop():
    cmd = Guidance().update(at(0, 0))
    assert cmd.speed_request == STOP and cmd.heading_cmd_deg_true is None


def test_unknown_heading_gives_no_error():
    g = Guidance()
    g.set_target(*ll(0, 5), at(0, 0))
    cmd = g.update(at(0, 1, heading=None))
    assert cmd.heading_cmd_deg_true is not None and cmd.heading_error_deg is None
