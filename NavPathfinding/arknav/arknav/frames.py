"""Conversions between the physics frame and the frame the rest of ARK uses.

physics.py works in flat local metres, +x east and +y north, with heading in
radians counterclockwise from east. Everything outside arknav (the GNSS and
AIS stream, the rover, the map) uses compass degrees true, clockwise from
north, and lat/lon in decimal degrees. Those two conventions are red lines
in RED_LINES.md. This is the one place that converts between them.

Positions use a flat step from an origin, the same approximation Luke's code
makes. It is good for the few kilometres a mission covers and wrong only near
the poles.
"""

import math

# One minute of latitude is one nautical mile (1852 m) by definition.
M_PER_DEG_LAT = 1852.0 * 60.0


def heading_to_true_deg(heading):
    """Physics heading (radians, counterclockwise from east, unwrapped) to
    compass degrees true (clockwise from north, 0 up to 360)."""
    return (90.0 - math.degrees(heading)) % 360.0


def true_deg_to_heading(true_deg):
    """Compass degrees true to physics heading, in -pi up to pi."""
    return math.remainder(math.radians(90.0 - true_deg), 2.0 * math.pi)


def _lon_scale(lat):
    return max(math.cos(math.radians(lat)), 1e-6)


def local_to_latlon(x, y, origin_lat, origin_lon):
    """Metres east (x) and north (y) of the origin to (lat, lon)."""
    lat = origin_lat + y / M_PER_DEG_LAT
    lon = origin_lon + x / (M_PER_DEG_LAT * _lon_scale(origin_lat))
    return lat, (lon + 180.0) % 360.0 - 180.0


def latlon_to_local(lat, lon, origin_lat, origin_lon):
    """(lat, lon) to metres east (x) and north (y) of the origin."""
    dlon = (lon - origin_lon + 180.0) % 360.0 - 180.0
    x = dlon * M_PER_DEG_LAT * _lon_scale(origin_lat)
    y = (lat - origin_lat) * M_PER_DEG_LAT
    return x, y
