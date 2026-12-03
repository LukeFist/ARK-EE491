import math

import pytest

from arknav.frames import (
    M_PER_DEG_LAT, heading_to_true_deg, latlon_to_local, local_to_latlon,
    true_deg_to_heading)
from arknav.physics import CommandPacket, VesselParams, VesselState, step

LEXINGTON = (38.0386, -84.5039)


@pytest.mark.parametrize("heading, true_deg", [
    (0.0, 90.0),                 # east
    (math.pi / 2, 0.0),          # north
    (math.pi, 270.0),            # west
    (-math.pi / 2, 180.0),       # south
    (5 * math.pi / 2, 0.0),      # unwrapped, still north
])
def test_heading_to_true_deg(heading, true_deg):
    assert heading_to_true_deg(heading) == pytest.approx(true_deg, abs=1e-9)


@pytest.mark.parametrize("true_deg", [0.0, 45.0, 90.0, 179.9, 180.0, 270.0, 359.9])
def test_heading_round_trip(true_deg):
    back = heading_to_true_deg(true_deg_to_heading(true_deg))
    assert math.remainder(back - true_deg, 360.0) == pytest.approx(0.0, abs=1e-9)


def test_left_turn_lowers_compass_heading():
    params = VesselParams()
    state = VesselState(heading=true_deg_to_heading(90.0), v=params.v_max)
    for i in range(20):
        state = step(state, CommandPacket(seq=i, t=i * 0.1, thrust=1.0, steer=1.0), 0.1, params)
    assert state.r > 0
    assert heading_to_true_deg(state.heading) < 90.0


def test_one_metre_north_is_one_metre_of_latitude():
    lat, lon = local_to_latlon(0.0, 1.0, *LEXINGTON)
    assert lat - LEXINGTON[0] == pytest.approx(1.0 / M_PER_DEG_LAT)
    assert lon == pytest.approx(LEXINGTON[1])


def test_east_is_increasing_longitude():
    lat, lon = local_to_latlon(10.0, 0.0, *LEXINGTON)
    assert lon > LEXINGTON[1]
    assert lat == pytest.approx(LEXINGTON[0])


@pytest.mark.parametrize("x, y", [(0.0, 0.0), (12.5, -3.0), (-400.0, 250.0), (2000.0, 2000.0)])
def test_position_round_trip(x, y):
    lat, lon = local_to_latlon(x, y, *LEXINGTON)
    bx, by = latlon_to_local(lat, lon, *LEXINGTON)
    assert (bx, by) == (pytest.approx(x, abs=1e-6), pytest.approx(y, abs=1e-6))


def test_round_trip_across_the_date_line():
    lat, lon = local_to_latlon(500.0, 0.0, 0.0, 179.999)
    assert -180.0 <= lon < 180.0
    assert latlon_to_local(lat, lon, 0.0, 179.999)[0] == pytest.approx(500.0, abs=1e-6)
