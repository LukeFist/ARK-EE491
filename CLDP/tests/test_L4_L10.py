#!/usr/bin/env python3
"""
Checks on the two links CLDP shares with navigation: L4, what CLDP hands NAV,
and L10, the raw NMEA NAV relays to CLDP. Each test pins one line of
INTERFACES.md, so a change to the contract shows up here first.

Run:  python -m pytest CLDP/tests/test_L4_L10.py
"""

import contextlib
import datetime
import io
import socket
import threading
import time

import pytest

from CLDP import headless
from CLDP.nav.geo import bearing_deg
from CLDP.nav.ownship import HEADING_STALE_S, OwnShip
from CLDP.nav.receiver import (
    DROP_AFTER_S, STALE_AFTER_S, AISReceiver)
from CLDP.nmea import gnss
from CLDP.nmea.ais import generate_type1
from CLDP.runner import Runner
from CLDP.sensors.serial_nmea import SerialNMEA

LAT, LON = 38.04567, -84.50252
T0 = 1_000_000.0
WHEN = datetime.datetime(2026, 10, 21, 12, 0, 0, tzinfo=datetime.timezone.utc)


def fix(own, now, lat=LAT, lon=LON, sog=1.0, cog=45.0, valid=True):
    for line in gnss.fix_sentences(WHEN, lat, lon, sog=sog, cog=cog,
                                   valid=valid):
        own.consume(line, now)


def wait_for(condition, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.01)
    return False


# ------------------------------------------------------------------- L4 --

def test_L4_nothing_is_known_before_the_first_fix():
    own = OwnShip()
    assert own.lat is None and own.lon is None
    assert own.sog is None and own.cog is None and own.heading is None
    assert not own.has_fix()


def test_L4_position_is_decimal_degrees_north_east_positive():
    own = OwnShip()
    fix(own, T0, lat=-33.8567, lon=151.2153)
    assert own.has_fix()
    assert own.lat == pytest.approx(-33.8567, abs=1e-4)
    assert own.lon == pytest.approx(151.2153, abs=1e-4)


def test_L4_last_position_is_kept_when_the_fix_is_lost():
    """has_fix() is the gate: lat and lon alone do not say they are current."""
    own = OwnShip()
    fix(own, T0)
    for line in gnss.no_fix_sentences(WHEN):
        own.consume(line, T0 + 1)
    assert not own.has_fix()
    assert own.lat == pytest.approx(LAT, abs=1e-4)


def test_L4_a_silent_receiver_loses_the_fix_but_not_the_position():
    own = OwnShip()
    fix(own, T0)
    own.expire(T0 + gnss.STALE_S + 1)
    assert not own.has_fix()
    assert own.lat is not None


def test_L4_cog_and_sog_pass_through_in_degrees_true_and_knots():
    own = OwnShip()
    fix(own, T0, sog=5.0, cog=90.0)
    assert own.sog == pytest.approx(5.0)
    assert own.cog == pytest.approx(90.0)


def test_L4_cog_is_none_not_zero_when_the_gps_leaves_it_empty():
    own = OwnShip()
    fix(own, T0, sog=0.0, cog=None)
    assert own.cog is None


def test_L4_heading_comes_from_hchdt_only():
    own = OwnShip()
    fix(own, T0, cog=45.0)
    assert own.heading is None                    # COG is not a heading
    own.consume(gnss.hdt(123.4), T0 + 1)
    assert own.heading == pytest.approx(123.4)


def test_L4_heading_zero_is_north_not_unknown():
    own = OwnShip()
    own.consume(gnss.hdt(0.0), T0)
    assert own.heading == 0.0 and own.heading is not None


def test_L4_heading_goes_back_to_none_when_hchdt_stops():
    own = OwnShip()
    own.consume(gnss.hdt(200.0), T0)
    own.expire(T0 + HEADING_STALE_S - 0.1)
    assert own.heading == pytest.approx(200.0)
    own.expire(T0 + HEADING_STALE_S + 0.1)
    assert own.heading is None


def test_L4_a_fresh_hchdt_keeps_heading_alive():
    own = OwnShip()
    for k in range(10):
        own.consume(gnss.hdt(10.0 + k), T0 + k * 2.0)
        own.expire(T0 + k * 2.0 + 1.0)
        assert own.heading is not None


def test_L4_bearings_are_relative_to_the_bow_when_heading_is_known():
    own = OwnShip()
    fix(own, T0, cog=0.0, sog=5.0)
    own.consume(gnss.hdt(90.0), T0)
    rx = AISReceiver()
    # A target due north of us: absolute bearing 0, so 270 from a bow at 90.
    rx.consume(generate_type1(_vessel(lat=LAT + 0.02, lon=LON))[0], T0)
    c = own.picture(rx.targets(T0))[0]
    assert c.bearing == pytest.approx(0.0, abs=0.5) or \
        c.bearing == pytest.approx(360.0, abs=0.5)
    assert c.relative == pytest.approx(270.0, abs=0.5)


def test_L4_relative_bearing_falls_back_to_cog_then_none():
    own = OwnShip()
    fix(own, T0, cog=180.0, sog=5.0)
    rx = AISReceiver()
    rx.consume(generate_type1(_vessel(lat=LAT - 0.02, lon=LON))[0], T0)
    c = own.picture(rx.targets(T0))[0]
    assert c.relative == pytest.approx(0.0, abs=0.5) or \
        c.relative == pytest.approx(360.0, abs=0.5)
    own.cog = None
    assert own.picture(rx.targets(T0))[0].relative is None


def test_L4_bearing_is_always_zero_to_under_360():
    for lat2, lon2 in [(1, 0), (0, 1), (-1, 0), (0, -1), (1, -1), (-1, -1)]:
        b = bearing_deg(0.0, 0.0, lat2, lon2)
        assert 0.0 <= b < 360.0


def test_L4_ais_targets_carry_the_agreed_fields():
    rx = AISReceiver()
    rx.consume(generate_type1(_vessel())[0], T0)
    t = rx.get(366145872)
    for field in ("mmsi", "lat", "lon", "cog", "sog", "heading", "last_heard"):
        assert hasattr(t, field), field
    assert t.last_heard == T0


def test_L4_ais_targets_go_stale_after_a_minute_and_drop_after_six():
    assert STALE_AFTER_S == 60.0 and DROP_AFTER_S == 360.0
    rx = AISReceiver()
    rx.consume(generate_type1(_vessel())[0], T0)
    t = rx.get(366145872)
    assert not rx.stale(t, T0 + 59)
    assert rx.stale(t, T0 + 61)
    assert len(rx.targets(T0 + 359)) == 1
    assert rx.targets(T0 + 361) == []


def test_L4_own_ais_is_not_a_target():
    """Our own !AIVDO is us, not traffic."""
    rx = AISReceiver()
    own_line = generate_type1(_vessel())[0].replace("AIVDM", "AIVDO", 1)
    assert not rx.consume(own_line, T0)
    assert rx.targets(T0) == []


# ------------------------------------------------------------------ L10 --

class FakeNav:
    """Stands in for NAV: serves the relayed NMEA on a TCP port.

    CLDP connects to it with a socket:// URL, as it would to any serial
    device, and every line the test hands over goes out exactly as given.
    """

    def __init__(self):
        self.server = socket.socket()
        self.server.bind(("127.0.0.1", 0))
        self.server.listen(1)
        self.port = self.server.getsockname()[1]
        self.client = None
        self._thread = threading.Thread(target=self._accept, daemon=True)
        self._thread.start()

    def _accept(self):
        try:
            self.client, _ = self.server.accept()
        except OSError:
            pass

    @property
    def url(self):
        return "socket://127.0.0.1:{}".format(self.port)

    def send(self, lines):
        assert wait_for(lambda: self.client is not None)
        self.client.sendall("".join(l + "\r\n" for l in lines).encode())

    def close(self):
        for s in (self.client, self.server):
            if s is not None:
                s.close()


class FakeBus:
    address = "fake"

    def __init__(self):
        self.sent_lines = []
        self._taps = []

    def tap(self, callback):
        self._taps.append(callback)

    def send(self, lines):
        for line in lines:
            self.sent_lines.append(line)
            for callback in self._taps:
                callback(line)


def _vessel(**kw):
    p = dict(mmsi=366145872, shipname="ATLANTIC VOYAGER", callsign="WDE1234",
             imo=9074729, ship_type=70, to_bow=140, to_stern=70, to_port=16,
             to_starboard=16, draught=9.5, destination="NEW YORK",
             lat=38.1, lon=-84.4, sog=12.1, cog=200.0, heading=198,
             nav_status=0, rot_deg_min=0.0, rot_field=0, pos_accuracy=1,
             raim=0, radio=0, timestamp=17, maneuver=0, fix_type=1,
             channel="A")
    p.update(kw)
    return p


def test_L10_relayed_nmea_becomes_own_ship_heading_and_traffic():
    pytest.importorskip("serial")
    nav = FakeNav()
    feed = SerialNMEA(nav.url, 38400, headless.RELAY_NAME).start()
    bus = FakeBus()
    runner = Runner(bus, OwnShip(), feeds=[feed])
    gps = gnss.fix_sentences(WHEN, LAT, LON, sog=2.0, cog=30.0)
    ais = generate_type1(_vessel(lat=LAT + 0.05))[0]
    try:
        nav.send(gps + [gnss.hdt(75.0), ais])
        assert wait_for(lambda: feed.heard == len(gps) + 2)
        runner.step(time.time())
        assert runner.own.has_fix()
        assert runner.own.heading == pytest.approx(75.0)
        assert runner.own.sog == pytest.approx(2.0)
        assert len(runner.targets()) == 1
        # Relayed untouched: the bus carries exactly what NAV sent.
        assert bus.sent_lines == gps + [gnss.hdt(75.0), ais]
    finally:
        feed.stop()
        nav.close()


def test_L10_lines_that_fail_the_checksum_are_dropped_not_forwarded():
    pytest.importorskip("serial")
    nav = FakeNav()
    feed = SerialNMEA(nav.url, 38400, headless.RELAY_NAME).start()
    good = gnss.hdt(10.0)
    bad = good[:-1] + ("0" if good[-1] != "0" else "1")
    try:
        nav.send([bad, good])
        assert wait_for(lambda: feed.heard >= 1)
        assert feed.drain() == [good]
        assert feed.bad == 1
    finally:
        feed.stop()
        nav.close()


def test_L10_nmea_option_replaces_gps_and_ais():
    args = headless.arguments(["--nmea", "socket://127.0.0.1:5010"])
    assert args.nmea_baud == headless.URL_BAUD
    with pytest.raises(SystemExit):
        headless.arguments(["--nmea", "socket://127.0.0.1:5010",
                            "--gps", "COM5"])
    with pytest.raises(SystemExit):
        headless.arguments(["--nmea", "socket://127.0.0.1:5010",
                            "--ais", "COM6"])


def test_CLDP_has_no_command_input():
    """INTERFACES.md section 6: HMI -> CLDP must not exist, CLDP takes no
    commands and opens no motor port."""
    out = io.StringIO()
    with contextlib.redirect_stdout(out), pytest.raises(SystemExit):
        headless.arguments(["-h"])
    text = out.getvalue()
    for forbidden in ("--motor", "--gui-port", "--nav-status"):
        assert forbidden not in text


# -------------------------------------------------------------- link log --

class _Feed:
    def __init__(self, name):
        self.name = name
        self.heard = 0
        self.address = "fake"


def test_first_message_is_logged_with_the_link_id():
    feed = _Feed(headless.RELAY_NAME)
    watch = headless.LinkWatch([feed])
    assert watch.check(T0) == []
    feed.heard = 1
    assert watch.check(T0 + 1) == ["[L10] from fake"]
    feed.heard = 2
    assert watch.check(T0 + 2) == []


def test_a_quiet_link_warns_once_then_says_when_it_returns():
    feed = _Feed("GNSS")
    watch = headless.LinkWatch([feed])
    feed.heard = 1
    watch.check(T0)
    assert watch.check(T0 + 2) == []
    warn = watch.check(T0 + 4)
    assert len(warn) == 1 and "[L0] WARNING" in warn[0]
    assert watch.check(T0 + 10) == []                 # once, not every step
    feed.heard = 2
    assert watch.check(T0 + 11) == ["[L0] GNSS is talking again"]


def test_ais_is_allowed_a_minute_of_quiet():
    feed = _Feed("AIS")
    watch = headless.LinkWatch([feed])
    feed.heard = 1
    watch.check(T0)
    assert watch.check(T0 + 30) == []
    assert "[L0] WARNING" in watch.check(T0 + 61)[0]
