#!/usr/bin/env python3
"""
Checks on the hardware path, with no hardware: the serial reader keeps what
is valid and survives what is not, a u-blox and a real transceiver feed the
loop, and the command line asks for something to read.

Run:  python -m pytest CLDP/tests/test_hardware.py
"""

import collections
import time

import pytest

from CLDP import headless
from CLDP.nav.ownship import OwnShip
from CLDP.nav.receiver import AISReceiver
from CLDP.nmea import ais, gnss
from CLDP.nmea.sentence import frame
from CLDP.runner import Runner
from CLDP.sensors import serial_nmea
from CLDP.sensors.serial_nmea import (
    SerialNMEA, detect_baud, sentence)

# What a u-blox M9N says: GN talker, five-decimal minutes, and the NMEA
# 4.10 status field on the end of RMC.
GNRMC = frame("GNRMC,083559.00,A,3802.74020,N,08430.15120,W,4.2,87.5,"
              "240926,,,A,V", "$")
GNGGA = frame("GNGGA,083559.00,3802.74020,N,08430.15120,W,1,12,0.62,262.1,"
              "M,-33.1,M,,", "$")
GNRMC_VOID = frame("GNRMC,083600.00,V,,,,,,,240926,,,N,V", "$")

REAL_MMSI = 338123456


def wait_for(condition, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.01)
    return False


class FakePort:
    """A serial port that says what it was given, then times out forever."""

    def __init__(self, lines=(), fail_after=False):
        self.lines = collections.deque(lines)
        self.fail_after = fail_after
        self.closed = False

    def readline(self):
        if self.lines:
            return self.lines.popleft()
        if self.fail_after:
            raise OSError("device unplugged")
        time.sleep(0.01)
        return b""

    def close(self):
        self.closed = True


class FakeFeed:
    def __init__(self, lines):
        self.lines = list(lines)

    def drain(self):
        lines, self.lines = self.lines, []
        return lines


class FakeBus:
    address = "fake"

    def __init__(self):
        self.lines = []
        self.taps = []

    def tap(self, callback):
        self.taps.append(callback)

    def send(self, sentences):
        for line in sentences:
            self.lines.append(line)
            for callback in self.taps:
                callback(line)


def _target(**kw):
    """A Class A vessel, as both encoders want it."""
    p = dict(mmsi=366000111, shipname="REAL TUG", callsign="WTG1234",
             imo=9074729, ship_type=52, to_bow=20, to_stern=10, to_port=5,
             to_starboard=5, draught=3.5, destination="LOUISVILLE",
             lat=38.06, lon=-84.49, sog=6.0, cog=200.0, heading=201,
             nav_status=0, rot_field=ais.encode_rot(0.0), pos_accuracy=1,
             raim=0, radio=0, timestamp=17, maneuver=0, fix_type=1,
             eta_month=6, eta_day=15, eta_hour=14, eta_minute=30, dte=0,
             channel="A")
    p.update(kw)
    return p


def real_transponder_lines():
    """What an em-trak would put out for itself: type 24 A and B, then 18."""
    unit = dict(mmsi=REAL_MMSI, shipname="ARK ONE", callsign="WDX9876",
                ship_type=37, to_bow=3, to_stern=2, to_port=1, to_starboard=1,
                lat=38.0457, lon=-84.5025, sog=4.2, cog=87.5, heading=None,
                pos_accuracy=0, timestamp=0, channel="A")
    return (ais.generate_type24(unit, talker="AIVDO")
            + ais.generate_type18(unit, talker="AIVDO"))


# -- the reader --

def test_sentence_keeps_valid_lines_only():
    assert sentence(GNRMC.encode() + b"\r\n") == GNRMC
    # UBX binary glued in front of a sentence is cut away.
    assert sentence(b"\xb5b\x01\x07\x5c" + GNGGA.encode() + b"\r\n") == GNGGA
    assert sentence(GNRMC[:-2].encode() + b"00\r\n") is None   # bad checksum
    assert sentence(b"\xb5b\x01\x07garbage\n") is None


def test_reader_drains_what_it_heard_and_counts_junk():
    port = FakePort([GNRMC.encode() + b"\r\n", b"\xb5b\x01junk\n", b"\r\n",
                     GNGGA.encode() + b"\r\n"])
    feed = SerialNMEA("fake", 38400, opener=lambda *_a: port).start()
    try:
        assert wait_for(lambda: feed.heard == 2)
        assert feed.drain() == [GNRMC, GNGGA]
        assert feed.drain() == []
        assert feed.bad == 1          # the blank line is not a fault
    finally:
        feed.stop()
    assert port.closed


def test_reader_reopens_a_port_that_went_away(monkeypatch):
    ports = [FakePort([GNRMC.encode() + b"\n"], fail_after=True),
             FakePort([GNGGA.encode() + b"\n"])]
    opened = []

    def opener(*_args):
        opened.append(ports[len(opened)])
        return opened[-1]

    monkeypatch.setattr(serial_nmea, "RECONNECT_S", 0.01)
    feed = SerialNMEA("fake", 38400, opener=opener).start()
    try:
        assert wait_for(lambda: feed.heard == 2)
        assert feed.drain() == [GNRMC, GNGGA]
        assert str(feed.last_error) == "device unplugged"
        assert feed.connected
    finally:
        feed.stop()


def test_baud_is_detected_from_the_first_valid_sentence():
    def opener(_port, baud, _timeout):
        if baud == 9600:
            return FakePort([b"\x00\xff", GNRMC.encode() + b"\n"])
        return FakePort([b"\x93\x1f\xe0garble\n"])

    assert detect_baud("fake", listen_s=0.05, opener=opener) == 9600
    assert detect_baud("fake", bauds=(38400, 115200), listen_s=0.05,
                       opener=opener) is None


def test_start_says_so_when_nothing_is_heard(monkeypatch):
    monkeypatch.setattr(serial_nmea, "DETECT_S", 0.02)
    feed = SerialNMEA("fake", opener=lambda *_a: FakePort())
    with pytest.raises(OSError, match="no NMEA heard"):
        feed.start()


def test_reader_through_real_pyserial():
    serial = pytest.importorskip("serial")
    opened = []

    def opener(port, baud, timeout):
        opened.append(serial.serial_for_url(port, baud, timeout=timeout))
        return opened[-1]

    feed = SerialNMEA("loop://", 38400, opener=opener).start()
    try:
        opened[0].write(GNRMC.encode() + b"\r\n")
        assert wait_for(lambda: feed.heard == 1)
        assert feed.drain() == [GNRMC]
    finally:
        feed.stop()


# -- a GNSS module --

def test_ownship_reads_a_ublox():
    own = OwnShip()
    assert own.consume(GNRMC, 100.0) and own.consume(GNGGA, 100.0)
    assert own.has_fix()
    assert own.lat == pytest.approx(38.045670) and own.sog == 4.2
    assert own.hdop == 0.62 and own.heading is None     # no compass on it


def test_a_silent_receiver_loses_its_fix():
    own = OwnShip()
    own.consume(GNRMC, 100.0)
    own.expire(100.0 + gnss.STALE_S)
    assert own.has_fix()
    own.expire(100.0 + gnss.STALE_S + 1)
    assert not own.has_fix() and own.lat is not None    # where we were


def test_gps_feed_drives_own_ship():
    bus = FakeBus()
    runner = Runner(bus, OwnShip(), feeds=[FakeFeed([GNRMC, GNGGA])])
    runner.step(1000.0)
    assert bus.lines == [GNRMC, GNGGA]                  # forwarded as sent
    assert runner.own.has_fix()
    # GNSS alone: nobody is transmitting as us, so there is no !AIVDO.
    assert not any(line.startswith("!AIVDO") for line in bus.lines)


def test_feed_going_quiet_voids_the_fix_in_the_loop():
    runner = Runner(FakeBus(), OwnShip(), feeds=[FakeFeed([GNRMC])])
    runner.step(1000.0)
    assert runner.own.has_fix()
    runner.step(1000.0 + gnss.STALE_S + 1)
    assert not runner.own.has_fix()


# -- an AIS transceiver --

def test_transceiver_brings_traffic_and_who_we_are():
    traffic = ais.generate_type5(_target()) + ais.generate_type1(_target())
    own_lines = real_transponder_lines()
    bus = FakeBus()
    runner = Runner(bus, OwnShip(),
                    feeds=[FakeFeed(traffic + own_lines + [GNRMC])])
    runner.step(1000.0)

    # Our only !AIVDO is the one the transceiver sent.
    assert [l for l in bus.lines if l.startswith("!AIVDO")] == own_lines
    # And own ship now knows who it really is.
    c = runner.own.config
    assert runner.own.identity_heard
    assert (c.mmsi, c.name, c.callsign, c.ship_type) == (
        REAL_MMSI, "ARK ONE", "WDX9876", 37)
    # The traffic went through the decoder, as it would for the map.
    [contact] = runner.picture()
    assert contact.mmsi == 366000111 and contact.name == "REAL TUG"
    text = runner.readout(1000.0)
    assert "MMSI {}".format(REAL_MMSI) in text
    assert "CONTACTS - 1\n" in text                  # no simulated radius


def test_ownship_config_is_not_shared():
    config = OwnShip().config
    own = OwnShip(config)
    for line in real_transponder_lines():
        own.consume(line)
    assert own.config.mmsi == REAL_MMSI and config.mmsi != REAL_MMSI


def test_receiver_takes_any_talker():
    line = ais.generate_type1(_target(mmsi=366000222))[0]
    body = line[1:-3].replace("AIVDM", "ABVDM", 1)
    rx = AISReceiver()
    assert rx.consume(frame(body), 0.0)
    assert rx.get(366000222) is not None
    assert not rx.consume(real_transponder_lines()[0], 0.0)   # still not us


# -- the command line --

def test_there_has_to_be_something_to_read():
    with pytest.raises(SystemExit):
        headless.arguments([])
    assert headless.arguments(["--replay", "run.nmea"]).replay == "run.nmea"


def test_baud_rates():
    args = headless.arguments(["--gps", "COM5", "--ais", "/dev/ttyUSB1"])
    assert args.gps_baud is None                  # a real port: detect it
    assert args.ais_baud == 38400
    # Over TCP a baud rate means nothing, so none is detected.
    args = headless.arguments(["--gps", "socket://127.0.0.1:5001"])
    assert args.gps_baud == headless.URL_BAUD
    assert headless.arguments(["--gps", "COM5", "--gps-baud", "9600"]
                              ).gps_baud == 9600


def test_contradictions_are_refused():
    with pytest.raises(SystemExit):
        headless.arguments(["--gps", "COM5", "--ais", "COM5"])


def test_a_missing_port_is_an_error_not_a_hang(capsys):
    pytest.importorskip("serial")
    code = headless.main(["--gps", "/dev/does-not-exist-ark",
                          "--gps-baud", "38400", "--host", "127.0.0.1"])
    assert code == 2
    assert "error" in capsys.readouterr().err


def test_ais_payloads_used_here_are_what_they_claim():
    kinds = [int(ais.reassemble([l])[0:6], 2) for l in real_transponder_lines()]
    assert kinds == [24, 24, 18]
    assert all(l.startswith("!AIVDO,") for l in real_transponder_lines())
