#!/usr/bin/env python3
"""
Checks on what the rover test needs from CLDP: the L4 link navigation
imports, the Pixhawk's extra sentences reaching own ship, our own !AIVDO
made from own ship, and the request for heading at 10 Hz.

Run:  python -m pytest CLDP/tests/test_rover_link.py
"""

import datetime
import socket
import time

import pytest

from CLDP import headless
from CLDP.nav.link import L4Link
from CLDP.nav.own_ais import OwnAIS
from CLDP.nav.ownship import HEADING_STALE_S, OwnShip
from CLDP.nmea import ais, gnss
from CLDP.nmea.sentence import frame
from CLDP.runner import Runner
from CLDP.sensors.pixhawk import (
    MAV_CMD_SET_MESSAGE_INTERVAL, MSG_ATTITUDE, MSG_GLOBAL_POSITION_INT,
    PixhawkNMEA)
from CLDP.tests.test_runner import FakeBus, FakeFeed, _ship

WHEN = datetime.datetime(2026, 11, 3, 15, 0, 0, tzinfo=datetime.timezone.utc)
LAT, LON = 38.04567, -84.50252
T0 = 1_000_000.0


def fix_lines(lat=LAT, lon=LON, sog=1.0, cog=45.0, heading=None):
    return gnss.fix_sentences(WHEN, lat, lon, sog=sog, cog=cog,
                              heading=heading, accuracy_m=8.0)


def decode(line):
    bits = ais.reassemble([line])
    kind = int(bits[0:6], 2)
    return kind, {18: ais.decode_type18, 24: ais.decode_type24}[kind](bits)


# ------------------------------------------- Pixhawk sentences -> own ship --

def test_rot_gst_and_zda_parse_and_reach_own_ship():
    own = OwnShip()
    for line in fix_lines():
        own.consume(line, T0)
    assert own.accuracy_source == "HDOP" and own.accuracy_m == 8.0

    assert own.consume(gnss.rot(-34.4), T0)
    assert own.consume(gnss.gpgst(WHEN, 2.5, 4.0), T0)
    assert own.consume(gnss.gpzda(WHEN), T0)
    assert own.rot_deg_min == pytest.approx(-34.4)
    assert own.accuracy_m == 2.5 and own.accuracy_source == "GST"
    assert own.clock_offset_s == pytest.approx(WHEN.timestamp() - T0)

    # The next GGA's HDOP guess does not undo the measured figure ...
    own.consume(fix_lines()[1], T0 + 1)
    assert own.accuracy_m == 2.5
    # ... until the GST has stopped coming.
    own.consume(fix_lines()[1], T0 + 1 + gnss.STALE_S + 1)
    assert own.accuracy_source == "HDOP"


def test_rot_marked_invalid_is_unknown_and_rot_ages_out():
    assert gnss.parse(frame("TIROT,12.0,V", "$"))["rot_deg_min"] is None
    own = OwnShip()
    own.consume(gnss.rot(10.0), T0)
    own.expire(T0 + HEADING_STALE_S + 0.1)
    assert own.rot_deg_min is None


# ------------------------------------------------------------- L4 link --

def test_snapshot_before_anything_is_all_unknown_not_zero():
    s = L4Link().snapshot(T0)
    own = s["own"]
    assert s["link_age_s"] is None and s["targets"] == []
    assert own["has_fix"] is False
    for key in ("lat", "lon", "sog_kn", "cog_deg", "heading_deg",
                "heading_age_s", "fix_age_s", "rot_deg_min", "accuracy_m"):
        assert own[key] is None, key


def test_snapshot_carries_own_ship_with_ages_and_utc():
    link = L4Link()
    for line in fix_lines(heading=91.0):
        link.feed(line, T0)
    link.feed(gnss.rot(6.0), T0)
    own = link.snapshot(T0 + 2)["own"]
    assert own["has_fix"] and own["lat"] == pytest.approx(LAT, abs=1e-5)
    assert own["sog_kn"] == 1.0 and own["cog_deg"] == 45.0
    assert own["heading_deg"] == 91.0 and own["heading_age_s"] == 2
    assert own["fix_age_s"] == 2 and own["rot_deg_min"] == 6.0
    assert own["fix_utc"].startswith("2026-11-03T15:00:00")
    assert own["heading_utc"].endswith("+00:00")

    later = link.snapshot(T0 + HEADING_STALE_S + 1)["own"]
    assert later["heading_deg"] is None and later["heading_age_s"] is None
    gone = link.snapshot(T0 + gnss.STALE_S + 1)
    assert gone["own"]["has_fix"] is False
    assert gone["own"]["lat"] is not None          # last known, per L4
    assert gone["link_age_s"] == gnss.STALE_S + 1


def test_snapshot_targets_have_range_bearing_and_cpa_nearest_first():
    link = L4Link()
    for line in fix_lines():
        link.feed(line, T0)
    near = dict(_ship(), mmsi=111111111, lat=LAT + 0.01, lon=LON)
    far = dict(_ship(), mmsi=222222222, lat=LAT + 0.10, lon=LON)
    for p in (far, near):
        for line in ais.generate_type1(p):
            link.feed(line, T0)
    targets = link.snapshot(T0)["targets"]
    assert [t["mmsi"] for t in targets] == [111111111, 222222222]
    t = targets[0]
    assert t["range_nm"] == pytest.approx(0.6, abs=0.01)
    assert t["bearing_deg"] == pytest.approx(0.0, abs=0.5)
    assert t["cpa_nm"] is not None and t["tcpa_min"] is not None
    assert t["stale"] is False and t["class"] == "A"
    assert link.snapshot(T0 + 61)["targets"][0]["stale"] is True


def test_targets_without_a_fix_are_listed_with_no_range():
    link = L4Link()
    for line in ais.generate_type1(dict(_ship(), mmsi=333333333)):
        link.feed(line, T0)
    (t,) = link.snapshot(T0)["targets"]
    assert t["lat"] is not None and t["range_nm"] is None


def test_link_listens_on_a_real_udp_socket():
    with L4Link(port=0, host="127.0.0.1") as link:
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            data = "".join(l + "\r\n" for l in fix_lines()).encode("ascii")
            tx.sendto(data, ("127.0.0.1", link.port))
            end = time.monotonic() + 3
            while link.heard < 3 and time.monotonic() < end:
                time.sleep(0.01)
        finally:
            tx.close()
        assert link.snapshot()["own"]["has_fix"]


# ------------------------------------------------------------ own AIS --

def _own(fixed=True, heading=None):
    own = OwnShip()
    if fixed:
        for line in fix_lines(sog=3.0, heading=heading):
            own.consume(line, T0)
    return own


def test_own_ais_is_aivdo_type_24_then_18_that_decodes_to_own_ship():
    own = _own(heading=91.4)
    lines = OwnAIS().due(own, T0)
    assert all(l.startswith("!AIVDO") for l in lines)
    kinds = [decode(l)[0] for l in lines]
    assert kinds == [24, 24, 18]
    _, p = decode(lines[2])
    assert p["mmsi"] == own.config.mmsi
    assert p["lat"] == pytest.approx(LAT, abs=1e-4)
    assert p["lon"] == pytest.approx(LON, abs=1e-4)
    assert p["sog"] == 3.0 and p["cog"] == 45.0 and p["heading"] == 91
    assert p["pos_accuracy"] == 1                   # 8 m is within 10
    names = [decode(l)[1].get("shipname") for l in lines[:2]]
    assert own.config.name in names


def test_own_ais_without_a_fix_says_not_available():
    lines = OwnAIS().due(_own(fixed=False), T0)
    _, p = decode(lines[-1])
    assert p["lat"] is None and p["lon"] is None and p["sog"] is None
    assert p["timestamp"] is None


def test_own_ais_keeps_the_class_b_schedule_or_a_fixed_one():
    own = _own()                                   # 3 kn: every 30 s
    unit = OwnAIS()
    unit.due(own, T0)
    assert unit.due(own, T0 + 29) == []
    assert [decode(l)[0] for l in unit.due(own, T0 + 30)] == [18]
    fast = OwnAIS(every_s=2)
    fast.due(own, T0)
    assert len(fast.due(own, T0 + 2)) == 1


def test_runner_sends_own_ais_and_stops_when_a_transceiver_speaks():
    bus = FakeBus()
    own = OwnShip()
    real = ais.generate_type18(dict(
        mmsi=338123456, sog=0.0, pos_accuracy=1, lon=LON, lat=LAT, cog=0.0,
        heading=0, timestamp=1, channel="A"), talker="AIVDO")
    gps = FakeFeed(fix_lines(), [], real, [])
    runner = Runner(bus, own, feeds=[gps], own_ais=OwnAIS(every_s=1))
    runner.step(T0)
    assert bus.families()["!AIVDO"] == 3
    assert not own.identity_heard                  # ours is not a transceiver
    assert runner.receiver.targets(T0) == []       # nor traffic
    runner.step(T0 + 1)
    assert bus.families()["!AIVDO"] == 4
    runner.step(T0 + 2)                            # the B921 is heard
    assert runner.own_ais.silenced and own.config.mmsi == 338123456
    before = bus.families()["!AIVDO"]
    runner.step(T0 + 10)
    assert bus.families()["!AIVDO"] == before      # only the real one now


def test_own_ais_options():
    args = headless.arguments(["--pixhawk", "COM4", "--own-ais",
                               "--own-ais-every", "5"])
    assert args.own_ais and args.own_ais_every == 5
    with pytest.raises(SystemExit):
        headless.arguments(["--pixhawk", "COM4", "--own-ais-every", "5"])


# ------------------------------------------------------- heading at 10 Hz --

class Msg:
    def __init__(self, kind, src=(1, 1), **fields):
        self._kind, self._src = kind, src
        self.__dict__.update(fields)

    def get_type(self):
        return self._kind

    def get_srcSystem(self):
        return self._src[0]

    def get_srcComponent(self):
        return self._src[1]


class Mav:
    def __init__(self):
        self.sent = []

    def command_long_send(self, *args):
        self.sent.append(args)


class Link:
    def __init__(self):
        self.mav = Mav()


def test_rate_request_goes_to_the_autopilot_once_per_connection():
    feed = PixhawkNMEA("fake", rate_hz=10)
    link = Link()
    feed._maybe_request_rates(link, Msg("HEARTBEAT", src=(255, 190), type=6))
    assert link.mav.sent == []                     # a ground station's
    feed._maybe_request_rates(link, Msg("HEARTBEAT", src=(1, 1), type=10))
    feed._maybe_request_rates(link, Msg("HEARTBEAT", src=(1, 1), type=10))
    assert [(a[0], a[1], a[2], a[4], a[5]) for a in link.mav.sent] == [
        (1, 1, MAV_CMD_SET_MESSAGE_INTERVAL, MSG_GLOBAL_POSITION_INT, 100000),
        (1, 1, MAV_CMD_SET_MESSAGE_INTERVAL, MSG_ATTITUDE, 100000)]

    feed.take(Msg("COMMAND_ACK", command=MAV_CMD_SET_MESSAGE_INTERVAL,
                  result=0))
    assert feed.rate_acks == [0] and feed.drain() == []


def test_no_rate_asked_for_leaves_the_pixhawk_alone():
    feed = PixhawkNMEA("fake")
    link = Link()
    feed._maybe_request_rates(link, Msg("HEARTBEAT", type=10))
    assert link.mav.sent == []


def test_rate_is_asked_again_after_a_reconnect():
    links = []
    beats = [Msg("HEARTBEAT", type=10)]

    class Flaky(Link):
        def __init__(self):
            super().__init__()
            self.calls = 0

        def recv_match(self, **_kw):
            self.calls += 1
            if self.calls == 1:
                return beats[0]
            raise OSError("unplugged")

        def close(self):
            pass

    def opener(*_a):
        links.append(Flaky())
        return links[-1]

    feed = PixhawkNMEA("fake", opener=opener, rate_hz=10).start()
    try:
        end = time.monotonic() + 6
        while len(links) < 2 or not links[1].mav.sent:
            assert time.monotonic() < end
            time.sleep(0.01)
    finally:
        feed.stop()
    assert len(links[0].mav.sent) == 2 and len(links[1].mav.sent) == 2


def test_pixhawk_rate_option():
    assert headless.arguments(["--pixhawk", "COM4", "--pixhawk-rate",
                               "10"]).pixhawk_rate == 10
    with pytest.raises(SystemExit):
        headless.arguments(["--gps", "COM5", "--pixhawk-rate", "10"])
    with pytest.raises(SystemExit):
        headless.arguments(["--pixhawk", "COM4", "--pixhawk-rate", "0"])
