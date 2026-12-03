#!/usr/bin/env python3
"""
Checks on the loop: what each device says goes on the bus exactly as it
said it, own ship learns where it is from the bus, the receiver decodes the
traffic going past, and nothing goes out that no device sent.

Run:  python -m pytest CLDP/tests/test_runner.py
"""

import collections
import datetime

from CLDP.nav.ownship import OwnShip
from CLDP.nmea import ais, gnss
from CLDP.runner import Runner

WHEN = datetime.datetime(2026, 9, 17, 14, 30, 45, tzinfo=datetime.timezone.utc)
LAT, LON = 38.04567, -84.50252


class FakeBus:
    """Records what would have gone on the wire."""
    address = "fake"

    def __init__(self):
        self.lines = []
        self.sent = 0
        self.errors = 0
        self.taps = []

    def tap(self, callback):
        self.taps.append(callback)

    def send(self, sentences):
        for line in sentences:
            self.lines.append(line)
            self.sent += 1
            for callback in self.taps:
                callback(line)

    def families(self):
        return collections.Counter(line[:6] for line in self.lines)


class FakeFeed:
    """A device that says each batch in turn, one batch per step."""

    def __init__(self, *batches):
        self.batches = [list(b) for b in batches]

    def drain(self):
        return self.batches.pop(0) if self.batches else []


def _ship(**kw):
    """One complete Class A vessel, as both encoders want it."""
    p = dict(mmsi=366145872, shipname="ATLANTIC VOYAGER", callsign="WDE1234",
             imo=9074729, ship_type=70, to_bow=140, to_stern=70, to_port=16,
             to_starboard=16, draught=9.5, destination="NEW YORK",
             lat=38.1, lon=-84.4, sog=12.1, cog=200.0, heading=198,
             nav_status=0, rot_field=ais.encode_rot(0.0), pos_accuracy=1,
             raim=0, radio=0, timestamp=17, maneuver=0, fix_type=1,
             eta_month=6, eta_day=15, eta_hour=14, eta_minute=30, dte=0,
             channel="A")
    p.update(kw)
    return p


def test_every_device_goes_on_the_bus_as_sent():
    fix = gnss.fix_sentences(WHEN, LAT, LON, sog=5.0, cog=90.0, accuracy_m=6.0)
    traffic = ais.generate_type5(_ship()) + ais.generate_type1(_ship())
    bus = FakeBus()
    runner = Runner(bus, OwnShip(), feeds=[FakeFeed(fix), FakeFeed(traffic)])
    runner.step(1000.0)
    assert bus.lines == fix + traffic
    assert runner.own.has_fix() and runner.own.sog == 5.0
    [contact] = runner.picture(1000.0)
    assert contact.name == "ATLANTIC VOYAGER"
    # A radio has no range of ours to quote, so none is claimed.
    assert "CONTACTS - 1\n" in runner.readout(1000.0)
    assert "CONTACTS - 1 within 3.0 nm" in runner.readout(1000.0,
                                                          radius_nm=3.0)


def test_nothing_goes_out_that_no_device_sent():
    """No transponder, no scene, no bench: without devices, silence."""
    bus = FakeBus()
    runner = Runner(bus, OwnShip())
    runner.step(0.0)
    assert bus.lines == []
    assert not runner.own.has_fix()
    assert "Fix   none yet" in runner.readout(0.0)


def test_devices_are_drained_every_step():
    first = gnss.fix_sentences(WHEN, LAT, LON)
    later = gnss.fix_sentences(WHEN, LAT + 0.001, LON)
    bus = FakeBus()
    runner = Runner(bus, OwnShip(), feeds=[FakeFeed(first, [], later)])
    runner.step(1000.0)
    runner.step(1000.2)
    assert bus.families()["$GPRMC"] == 1     # a quiet device adds nothing
    runner.step(1000.4)
    assert bus.families()["$GPRMC"] == 2
    assert abs(runner.own.lat - (LAT + 0.001)) < 1e-6


def test_a_quiet_device_voids_the_fix():
    runner = Runner(FakeBus(), OwnShip(),
                    feeds=[FakeFeed(gnss.fix_sentences(WHEN, LAT, LON))])
    runner.step(1000.0)
    assert runner.own.has_fix()
    runner.step(1000.0 + gnss.STALE_S + 1)
    assert not runner.own.has_fix()


def test_traffic_heard_without_a_fix_is_counted_not_ranged():
    runner = Runner(FakeBus(), OwnShip(),
                    feeds=[FakeFeed(ais.generate_type1(_ship()))])
    runner.step(1000.0)
    assert len(runner.targets(1000.0)) == 1 and runner.picture(1000.0) == []
    assert "no own position to range them from" in runner.readout(1000.0)
