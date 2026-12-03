#!/usr/bin/env python3
"""
Checks on the Pixhawk feed: MAVLink GPS_RAW_INT and GLOBAL_POSITION_INT become
the NMEA own ship already reads, unknowns stay unknown, and the stale
position ArduPilot keeps without a fix never gets out. ATTITUDE and
SYSTEM_TIME add rate of turn and UTC, and GST carries the receiver's error.

No Pixhawk and no pymavlink needed: messages are plain stand-ins.

Run:  python -m pytest CLDP/tests/test_pixhawk.py
"""

import pytest

from CLDP import headless
from CLDP.nav.ownship import OwnShip
from CLDP.nmea import gnss
from CLDP.sensors.pixhawk import (
    UNKNOWN_U16, PixhawkNMEA, gps_sentences, heading_sentence, rot_sentence,
    zda_sentence)

T0 = 1_800_000_000.0
LAT, LON = 38.04567, -84.50252


class Msg:
    def __init__(self, kind, **fields):
        self._kind = kind
        self.__dict__.update(fields)

    def get_type(self):
        return self._kind


def gps_raw(**kw):
    f = dict(fix_type=3, lat=int(LAT * 1e7), lon=int(LON * 1e7), alt=290000,
             eph=120, vel=257, cog=4500, satellites_visible=11,
             time_usec=639217000, h_acc=2500, v_acc=4000)   # time since boot
    f.update(kw)
    return Msg("GPS_RAW_INT", **f)


def own_from(lines, now=T0):
    own = OwnShip()
    for line in lines:
        assert own.consume(line, now) or line[3:6] == "GST", line
    return own


def test_a_3d_fix_becomes_rmc_gga_vtg_that_own_ship_reads():
    m = gps_raw()
    lines = gps_sentences(m.fix_type, m.lat, m.lon, m.alt, m.eph, m.vel,
                          m.cog, m.satellites_visible, T0)
    assert [l[3:6] for l in lines] == ["RMC", "GGA", "VTG"]
    own = own_from(lines)
    assert own.fix_time.year == 2027                      # T0, not 1970
    assert own.has_fix()
    assert own.lat == pytest.approx(LAT, abs=1e-5)
    assert own.lon == pytest.approx(LON, abs=1e-5)
    assert own.sog == pytest.approx(5.0, abs=0.05)      # 257 cm/s
    assert own.cog == pytest.approx(45.0)
    assert own.hdop == pytest.approx(1.2)
    assert own.altitude == pytest.approx(290.0)


def test_no_fix_hides_the_position_ardupilot_left_behind():
    """Seen on the bench: fix_type 1, 0 satellites, lat/lon in the Pacific."""
    lines = gps_sentences(1, 446291595, -1572337788, 10514940, 9999, 0, 0, 0,
                          T0, h_acc_mm=86596856)
    assert [l[3:6] for l in lines] == ["RMC", "GGA"]    # no GST either
    own = own_from(lines)
    assert not own.has_fix()
    assert own.lat is None and own.lon is None


def test_unknown_speed_course_and_hdop_stay_unknown():
    lines = gps_sentences(3, int(LAT * 1e7), int(LON * 1e7), 0, 9999,
                          UNKNOWN_U16, UNKNOWN_U16, 255, T0)
    own = own_from(lines)
    assert own.has_fix()
    assert own.sog is None and own.cog is None and own.hdop is None


def test_gga_quality_follows_the_fix_type():
    def quality(fix_type):
        lines = gps_sentences(fix_type, int(LAT * 1e7), int(LON * 1e7), 0,
                              100, 0, 0, 10, T0)
        return gnss.parse(lines[1])["quality"]
    assert quality(3) == 1 and quality(4) == 2
    assert quality(5) == 5 and quality(6) == 4


def test_heading_is_hdt_in_degrees():
    line = heading_sentence(9683)                       # bench reading, 96.83
    assert line.startswith("$HCHDT")
    assert gnss.parse(line)["heading"] == pytest.approx(96.8)
    assert heading_sentence(UNKNOWN_U16) is None


def test_feed_turns_messages_into_sentences_and_can_leave_heading_out():
    feed = PixhawkNMEA("fake")
    feed.take(gps_raw(), now=T0)
    feed.take(Msg("GLOBAL_POSITION_INT", hdg=18000), now=T0)
    feed.take(Msg("VFR_HUD"), now=T0)                    # not ours, ignored
    lines = feed.drain()
    assert [l[3:6] for l in lines] == ["RMC", "GGA", "VTG", "GST", "HDT"]
    assert feed.heard == 5 and feed.drain() == []

    quiet = PixhawkNMEA("fake", heading=False)
    quiet.take(Msg("GLOBAL_POSITION_INT", hdg=18000), now=T0)
    assert quiet.drain() == []


def test_a_message_missing_fields_is_counted_not_raised():
    feed = PixhawkNMEA("fake")
    feed.take(Msg("GPS_RAW_INT", fix_type=3), now=T0)
    assert feed.bad == 1 and feed.drain() == []


def test_feed_reads_through_an_opener_like_the_real_port():
    sent = [gps_raw(), Msg("GLOBAL_POSITION_INT", hdg=27000)]

    class Link:
        def recv_match(self, **_kw):
            return sent.pop(0) if sent else None

        def close(self):
            pass

    feed = PixhawkNMEA("fake", opener=lambda *_a: Link()).start()
    try:
        import time
        end = time.monotonic() + 2
        while feed.heard < 4 and time.monotonic() < end:
            time.sleep(0.01)
        own = own_from(feed.drain(), now=T0)
        assert own.has_fix() and own.heading == pytest.approx(270.0)
    finally:
        feed.stop()


def test_pixhawk_option_rules():
    args = headless.arguments(["--pixhawk", "COM4"])
    assert args.pixhawk == "COM4" and not args.no_pixhawk_heading
    assert headless.arguments(["--pixhawk", "/dev/ttyACM0", "--nmea",
                               "socket://rover:10111",
                               "--no-pixhawk-heading"]).no_pixhawk_heading
    with pytest.raises(SystemExit):
        headless.arguments(["--pixhawk", "COM4", "--gps", "COM5"])


def test_gst_carries_the_receivers_error_in_metres():
    lines = gps_sentences(3, int(LAT * 1e7), int(LON * 1e7), 0, 120, 0, 0, 9,
                          T0, h_acc_mm=2500, v_acc_mm=4000)
    f = lines[3].split("*")[0].split(",")
    assert f[0] == "$GPGST" and f[6:9] == ["2.5", "2.5", "4.0"]
    assert len(gps_sentences(3, 0, 0, 0, 120, 0, 0, 9, T0)) == 3   # unknown


def test_rot_is_degrees_a_minute_and_signed():
    assert rot_sentence(0.1).split("*")[0] == "$TIROT,343.8,A"
    assert rot_sentence(-0.01).split("*")[0] == "$TIROT,-34.4,A"


def test_system_time_gives_zda_and_the_clock_for_the_fix():
    """Bench reading: SYSTEM_TIME 1793303589.647 s while GPS_RAW_INT's
    time_usec was 639 s - time since boot, which would read as 1970."""
    unix = 1793303589.64716
    assert zda_sentence(0) is None
    assert zda_sentence(int(unix * 1e6)).startswith("$GPZDA,195309.64,29,10,2026")

    feed = PixhawkNMEA("fake")
    feed.take(Msg("SYSTEM_TIME", time_unix_usec=int(unix * 1e6)), now=100.0)
    feed.take(gps_raw(), now=102.0)                      # 2 s later on our clock
    lines = feed.drain()
    assert lines[0].startswith("$GPZDA")
    rmc = gnss.parse(lines[1])
    assert gnss.fix_time(rmc).timestamp() == pytest.approx(unix + 2, abs=1)   # whole seconds
