#!/usr/bin/env python3
"""
A bench stand-in for the GPS/IMU chip.

For a demo or an integration run without the phone, something still has to
say where own ship is - and it has to say it the way the phone driver does,
as GNSS sentences on the bus, or the rest of the subsystem would need a
second path just for the bench. This is that something: a position that
holds still, or dead-reckons along a course at a speed, with a made-up
accuracy so the HDOP field has something in it.

It is a stand-in, not a simulation of a receiver. There is no noise, no
loss of lock, no satellite geometry; those come free with the phone.
"""

import datetime

from CLDP.nav.geo import advance
from CLDP.nmea import gnss


class BenchSource:
    """Same output boundary as FixSource, with nothing behind it but arithmetic."""

    def __init__(self, lat, lon, sog=0.0, cog=0.0, heading=None,
                 accuracy_m=6.0, altitude=None):
        self.lat = lat
        self.lon = lon
        self.sog = sog
        self.cog = cog
        # No compass on the bench: the bow points along the track, and
        # nowhere in particular when stopped.
        self.heading = heading
        self.accuracy_m = accuracy_m
        self.altitude = altitude

    def step(self, dt):
        if self.sog:
            self.lat, self.lon = advance(self.lat, self.lon, self.sog,
                                         self.cog, dt)

    def speed_source(self):
        return "bench"

    def sentences(self):
        """The four sentences for where we are now."""
        moving = bool(self.sog)
        heading = self.heading
        if heading is None and moving:
            heading = self.cog
        return gnss.fix_sentences(
            datetime.datetime.now(datetime.timezone.utc), self.lat, self.lon,
            sog=self.sog, cog=self.cog if moving else None, heading=heading,
            accuracy_m=self.accuracy_m, altitude=self.altitude)
