#!/usr/bin/env python3
"""
Checks on the wire: GNSS sentences say what the fix said, and the bus
delivers them.

Run:  python -m pytest CLDP/tests/test_wire.py
"""

import datetime
import socket

from CLDP.nmea import gnss
from CLDP.nmea.bus import Bus
from CLDP.nmea.sentence import frame, is_valid

WHEN = datetime.datetime(2026, 9, 17, 14, 30, 45, 250000,
                         tzinfo=datetime.timezone.utc)
LAT, LON = 38.04567, -84.50252


# -------------------------------------------------------------------- HDOP --

def test_hdop_is_metres_over_uere():
    assert gnss.UERE_M == 5.0
    assert gnss.hdop(8.0) == 1.6
    assert gnss.hdop(None) is None
    assert gnss.accuracy_from_hdop(1.6) == 8.0


# --------------------------------------------------------------- sentences --

def test_coordinates_in_nmea_spelling():
    rmc = gnss.gprmc(WHEN, LAT, LON, 6.4, 94.2)
    assert ",3802.7402,N,08430.1512,W," in rmc
    assert ",143045.25,A," in rmc and ",170926," in rmc
    assert is_valid(rmc)
    # Southern and eastern hemispheres flip the letters, not the numbers.
    assert ",3802.7402,S,08430.1512,E," in gnss.gprmc(WHEN, -LAT, -LON)


def test_rmc_round_trip():
    d = gnss.parse(gnss.gprmc(WHEN, LAT, LON, 6.4, 94.2))
    assert d["type"] == "RMC" and d["valid"]
    assert abs(d["lat"] - LAT) < 1e-5 and abs(d["lon"] - LON) < 1e-5
    assert d["sog"] == 6.4 and d["cog"] == 94.2
    assert gnss.fix_time(d) == WHEN.replace(microsecond=0)


def test_gga_carries_quality_hdop_and_altitude():
    line = gnss.gpgga(WHEN, LAT, LON, quality=1, hdop_value=1.6, altitude=298.0)
    assert line.startswith("$GPGGA,143045.25,3802.7402,N,08430.1512,W,1,,1.6,298.0,M,,M,,*")
    d = gnss.parse(line)
    assert d["quality"] == 1 and d["hdop"] == 1.6 and d["altitude"] == 298.0
    # No satellite count from the phone, so none on the wire.
    assert d["satellites"] is None


def test_vtg_and_hdt():
    d = gnss.parse(gnss.gpvtg(94.2, 6.4))
    assert d == {"type": "VTG", "cog": 94.2, "sog": 6.4}
    assert ",11.9,K," in gnss.gpvtg(94.2, 6.4)        # knots to km/h
    line = gnss.hdt(91.0)
    assert line.startswith("$HCHDT,91.0,T*")
    assert gnss.parse(line) == {"type": "HDT", "heading": 91.0}


def test_unavailable_fields_are_empty_not_zero():
    rmc = gnss.gprmc(WHEN, LAT, LON, None, None)
    assert ",W,,,170926," in rmc
    d = gnss.parse(rmc)
    assert d["sog"] is None and d["cog"] is None and d["valid"]
    vtg = gnss.parse(gnss.gpvtg(None, None))
    assert vtg["cog"] is None and vtg["sog"] is None


def test_no_fix_is_void():
    lines = gnss.no_fix_sentences(WHEN)
    assert len(lines) == 2 and all(is_valid(x) for x in lines)
    rmc, gga = (gnss.parse(x) for x in lines)
    assert not rmc["valid"] and rmc["lat"] is None and rmc["lon"] is None
    assert gga["quality"] == 0 and gga["lat"] is None


def test_fix_sentences_set():
    lines = gnss.fix_sentences(WHEN, LAT, LON, sog=6.4, cog=94.2, heading=91,
                               accuracy_m=8.0, altitude=298.0)
    assert [x[:6] for x in lines] == ["$GPRMC", "$GPGGA", "$GPVTG", "$HCHDT"]
    assert gnss.parse(lines[1])["hdop"] == 1.6
    # Without a compass there is no heading sentence at all.
    lines = gnss.fix_sentences(WHEN, LAT, LON, sog=6.4, cog=94.2)
    assert [x[:6] for x in lines] == ["$GPRMC", "$GPGGA", "$GPVTG"]


def test_parse_rejects_what_it_should():
    assert gnss.parse("!AIVDM,1,1,,A,15M67FC000G?ufbE`FepT@3n00Sa,0*5C") is None
    good = gnss.gprmc(WHEN, LAT, LON, 6.4, 94.2)
    assert gnss.parse(good[:-1] + "0") is None      # checksum wrong
    assert gnss.parse(frame("GPGSV,1,1,00", "$")) is None   # not ours to read
    assert gnss.parse("") is None


# --------------------------------------------------------------------- bus --

def test_bus_delivers_one_sentence_per_datagram():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(2.0)
    port = sock.getsockname()[1]
    tapped = []
    try:
        with Bus("127.0.0.1", port) as bus:
            bus.tap(tapped.append)
            lines = [gnss.hdt(91.0), gnss.gprmc(WHEN, LAT, LON, 6.4, 94.2)]
            bus.send(lines)
            got = [sock.recv(4096) for _ in lines]
            assert bus.sent == 2 and bus.errors == 0
            assert bus.address == "127.0.0.1:{}".format(port)
        assert got == [(x + "\r\n").encode("ascii") for x in lines]
        assert tapped == lines
    finally:
        sock.close()


def test_a_host_with_a_port_gets_its_copy_there():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as a, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as b:
        for sock in (a, b):
            sock.bind(("127.0.0.1", 0))
            sock.settimeout(2.0)
        with Bus(["127.0.0.1", "127.0.0.1:{}".format(b.getsockname()[1])],
                 a.getsockname()[1]) as bus:
            bus.send(["$GPTXT,hello*00"])
        assert a.recv(200) == b"$GPTXT,hello*00\r\n"
        assert b.recv(200) == b"$GPTXT,hello*00\r\n"
