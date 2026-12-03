#!/usr/bin/env python3
"""
A scene of traffic around own ship.

Targets spawn on the range limit, cross the area, and despawn once they
leave it. Nothing is ever said about the leaving: a real receiver simply
stops hearing a ship that has gone over the horizon, and never sends a
"target gone" message. The map has to age its targets out for itself, which
it will need to do against real hardware anyway, so it may as well learn
on this.

The scene is reproducible from a seed, so a scenario that showed something
interesting can be shown again.
"""

import math
import random

from CLDP.nav.geo import NM_M, bearing_deg, distance_m, offset
from mock.sim.vessel import Vessel

# A target is dropped a little past the range limit rather than exactly on
# it, so one crawling along the edge does not flicker in and out.
DESPAWN_MARGIN_NM = 1.0

# How many of the starting targets are aimed to pass close to own ship.
# Without them a CPA display has nothing to show during a demo but ships
# going about their business a comfortable distance away.
CONVERGING = 2

# The chance that a replacement arriving on the horizon is also aimed at us,
# so a long run keeps producing something worth watching.
CONVERGING_REPLACEMENT = 0.25

# Where the scene sits until told otherwise: the lab, because that is where
# the phone is when nobody has set a position yet.
DEFAULT_POSITION = (38.04567, -84.50252)


class TrafficScene:
    """Spawn, tick and despawn a population of targets around own ship."""

    def __init__(self, count=12, radius_nm=24.0, seed=None):
        self.count = count
        self.radius_nm = radius_nm
        self.rng = random.Random(seed)
        self.own = DEFAULT_POSITION + (0.0, 0.0)
        self._vessels = []
        self._scripted = set()      # hand-built targets, never replaced
        self._msg_id = 0            # sequential ID shared by all fragments
        self._last = None

    # -- outside world --

    def set_ownship(self, lat, lon, sog=None, cog=None):
        """Where own ship is and, if known, where she is going.

        Range and bearing are measured from here, and a converging target is
        aimed at where she will be rather than where she is.
        """
        self.own = (lat, lon, sog or 0.0, cog or 0.0)

    def add(self, vessel):
        """Put a hand-built vessel into the scene as a persistent target.

        It is stepped and scheduled like any other but never replaced when
        it sails out of range: a staged encounter is over when it is over.
        """
        vessel.rng = self.rng
        self._vessels.append(vessel)
        self._scripted.add(id(vessel))

    def contacts(self):
        return list(self._vessels)

    def skip_to(self, now):
        """Forget the time that passed while paused, so nobody leaps ahead."""
        if self._last is not None:
            self._last = now

    def configure(self, count, radius_nm):
        """Change the population and range of a live scene without a restart.

        Fewer targets: the farthest random ones go first, as if the
        receiver's range had been turned down. More: the top-up on the next
        tick brings them in over the horizon. Hand-built targets are never
        touched, so a staged encounter survives a change of scenery.
        """
        self.count = count
        self.radius_nm = radius_nm
        spawned = [v for v in self._vessels if id(v) not in self._scripted]
        spawned.sort(key=self.range_nm)
        for vessel in spawned[count:]:
            self._vessels.remove(vessel)

    def range_nm(self, vessel):
        return distance_m(self.own[0], self.own[1],
                          vessel.lat, vessel.lon) / NM_M

    def tick(self, now):
        """Advance every target to now and return whatever went on the air.

        The first call populates the scene spread over the whole area rather
        than all on the edge: the receiver was switched on in the middle of
        traffic, not before any of it had arrived.
        """
        if self._last is None:
            self._populate()
            self._last = now
        dt = now - self._last
        self._last = now

        out = []
        for vessel in list(self._vessels):
            vessel.step(dt)
            self._maybe_alter_course(vessel, dt)
            if self.range_nm(vessel) > self.radius_nm + DESPAWN_MARGIN_NM:
                self._vessels.remove(vessel)
                self._scripted.discard(id(vessel))
                continue
            if now >= vessel.next_static_at:
                self._msg_id = (self._msg_id + 1) % 10
            out += [line for _kind, line in vessel.due(now, self._msg_id)]

        # Whoever left is replaced on the horizon, so the population holds.
        while len(self._vessels) - len(self._scripted) < self.count:
            converging = self.rng.random() < CONVERGING_REPLACEMENT
            self._vessels.append(self._spawn(edge=True, converging=converging))
        return out

    # -- population --

    def _populate(self):
        for i in range(self.count):
            self._vessels.append(
                self._spawn(edge=False, converging=i < CONVERGING))

    def _spawn(self, edge, converging=False):
        vessel = Vessel.random(self.rng)
        # Nothing drifts in over the horizon at anchor, and nothing at anchor
        # converges on anyone. Re-roll until this one is going somewhere.
        while (edge or converging) and vessel.sog < 2.0:
            vessel = Vessel.random(self.rng)

        lat0, lon0 = self.own[:2]
        bearing = self.rng.uniform(0.0, 360.0)
        if edge:
            range_nm = self.radius_nm
            # Inbound, but not necessarily through the middle.
            vessel.cog = round((bearing + 180.0
                                + self.rng.uniform(-60.0, 60.0)) % 360.0, 1)
        elif converging:
            # Close enough that the meeting happens within a demo, not an
            # afternoon.
            range_nm = self.radius_nm * self.rng.uniform(0.3, 0.5)
        else:
            # Uniform over the area, not over the radius, or the middle
            # would be crowded and the edge empty.
            range_nm = self.radius_nm * math.sqrt(self.rng.random())
        vessel.lat, vessel.lon = offset(lat0, lon0, bearing, range_nm)

        if converging:
            vessel.sog = max(vessel.sog, 8.0)
            vessel.nav_status = 0
            vessel.cog = self._intercept_course(vessel)
            # Hold that course: no alteration, and no wandering either.
            vessel.rot_deg_min = 0.0
            vessel.turn_remaining_deg = None
        vessel.heading = int(round(vessel.cog
                                   + self.rng.uniform(-8.0, 8.0))) % 360
        return vessel

    def _intercept_course(self, vessel):
        """The course that brings a vessel to where own ship will be.

        Plain pursuit geometry in a flat local frame: solve for the time at
        which both can reach the same point, and steer for that point. If
        own ship is too fast to be caught, aim at where she is now and let
        the display show a near miss instead. A couple of degrees of scatter
        keep the CPA small but not identically zero.
        """
        lat0, lon0, own_sog, own_cog = self.own
        r = self.range_nm(vessel)
        b = math.radians(bearing_deg(lat0, lon0, vessel.lat, vessel.lon))
        tx, ty = r * math.sin(b), r * math.cos(b)     # target, nm from own
        ox = own_sog * math.sin(math.radians(own_cog))
        oy = own_sog * math.cos(math.radians(own_cog))

        a = ox * ox + oy * oy - vessel.sog * vessel.sog
        bq = -2.0 * (ox * tx + oy * ty)
        c = tx * tx + ty * ty
        t = None
        if abs(a) < 1e-9:
            if bq:
                t = -c / bq
        else:
            disc = bq * bq - 4.0 * a * c
            if disc >= 0:
                roots = [(-bq - math.sqrt(disc)) / (2.0 * a),
                         (-bq + math.sqrt(disc)) / (2.0 * a)]
                ahead = [x for x in roots if x > 0]
                t = min(ahead) if ahead else None

        if t is None:
            course = math.degrees(b) + 180.0
        else:
            course = math.degrees(math.atan2(ox * t - tx, oy * t - ty))
        return round((course + self.rng.uniform(-2.0, 2.0)) % 360.0, 1)

    def _maybe_alter_course(self, vessel, dt):
        """Now and then, a steady vessel alters course - a real track has legs.

        Only vessels whose turns have an end take part: a converging target
        holds its course, and a fishing vessel is already wandering.
        """
        if (vessel.turn_remaining_deg is None or vessel.rot_deg_min
                or vessel.sog < 2.0):
            return
        # One alteration every quarter of an hour or so, on average.
        if self.rng.random() < dt / 900.0:
            vessel.begin_turn(self.rng.choice([-1, 1])
                              * self.rng.uniform(5.0, 20.0),
                              self.rng.uniform(15.0, 60.0))
