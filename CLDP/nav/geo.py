#!/usr/bin/env python3
"""
Geodesy shared by the sensor driver and the simulation.

Distance and bearing are great-circle on a sphere. At the ranges an AIS
receiver hears, the difference from an ellipsoid is far below GNSS noise, so
the extra terms would only be false precision. Dead reckoning takes a flat
step along the course, which is right for the few hundred metres a vessel
moves between position reports and wrong only near the poles, where it is
clamped rather than allowed to blow up.
"""

import math

EARTH_RADIUS_M = 6371008.8
NM_M = 1852.0


def distance_m(lat1, lon1, lat2, lon2):
    """Great-circle distance in metres between two fixes."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    a = (math.sin(dp / 2) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2)
    return 2 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(a)))


def bearing_deg(lat1, lon1, lat2, lon2):
    """Initial great-circle bearing, degrees clockwise from true north."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return math.degrees(math.atan2(y, x)) % 360.0


def advance(lat, lon, sog, cog, seconds):
    """Dead-reckon a position forward along its course."""
    nm = sog * seconds / 3600.0
    lat2 = lat + (nm / 60.0) * math.cos(math.radians(cog))
    lat2 = max(-89.9, min(89.9, lat2))
    scale = math.cos(math.radians(max(-89.0, min(89.0, lat))))
    lon2 = lon + (nm / 60.0) * math.sin(math.radians(cog)) / max(scale, 1e-6)
    return round(lat2, 5), round((lon2 + 180) % 360 - 180, 5)


def offset(lat, lon, bearing, nm):
    """The position so many miles away along a bearing.

    The same flat step as advance(), phrased in the terms a scene uses to
    place a target: put one on the horizon on that bearing.
    """
    return advance(lat, lon, nm, bearing, 3600.0)
