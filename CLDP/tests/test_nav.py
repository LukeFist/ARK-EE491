#!/usr/bin/env python3
"""
Checks on our own picture: CPA and TCPA come out the way an ARPA would
report them, own ship reads the bus, and the readout never shows a
sentinel.

Run:  python -m pytest CLDP/tests/test_nav.py
"""

import datetime

from CLDP.nav import readout
from CLDP.nav.geo import offset
from CLDP.nav.ownship import OwnShip, cpa_tcpa
from CLDP.nav.receiver import Target
from CLDP.nmea import gnss

WHEN = datetime.datetime(2026, 9, 17, 14, 30, 45, tzinfo=datetime.timezone.utc)
LAT, LON = 38.04567, -84.50252


def _fixed(own, sog=6.4, cog=94.2, heading=91.0, accuracy_m=8.0, now=100.0):
    for line in gnss.fix_sentences(WHEN, LAT, LON, sog=sog, cog=cog,
                                   heading=heading, accuracy_m=accuracy_m):
        own.consume(line, now=now)
    return own


# --------------------------------------------------------------- CPA/TCPA --

def test_cpa_head_on():
    # Us north at 10 kn; a target 10 nm ahead coming south at 10 kn.
    cpa, tcpa = cpa_tcpa(10.0, 0.0, 10.0, 0.0, 10.0, 180.0)
    assert abs(cpa) < 1e-6 and abs(tcpa - 30.0) < 1e-6


def test_cpa_parallel_is_steady():
    # Same course and speed: the bearing never changes and there is no time.
    cpa, tcpa = cpa_tcpa(10.0, 90.0, 10.0, 0.0, 10.0, 0.0)
    assert cpa == 10.0 and tcpa is None


def test_cpa_crossing_ahead():
    # We are stopped; a target 5 nm off the starboard bow crosses westward
    # at 10 kn and passes 3.54 nm north of us in 21 minutes.
    cpa, tcpa = cpa_tcpa(5.0, 45.0, 0.0, None, 10.0, 270.0)
    assert abs(cpa - 5.0 * 0.7071) < 1e-3
    assert abs(tcpa - 21.21) < 0.05


def test_cpa_already_past():
    # A target abeam and drawing away: the closest point was in the past.
    cpa, tcpa = cpa_tcpa(2.0, 90.0, 10.0, 0.0, 10.0, 90.0)
    assert tcpa < 0 and cpa < 2.0


def test_cpa_unknown_without_motion():
    assert cpa_tcpa(5.0, 45.0, None, None, 10.0, 270.0) == (None, None)
    assert cpa_tcpa(5.0, 45.0, 6.0, 90.0, None, None) == (None, None)
    # A speed with no course is only usable when it is as good as stopped.
    assert cpa_tcpa(5.0, 45.0, 8.0, None, 10.0, 270.0) == (None, None)


# ---------------------------------------------------------------- own ship --

def test_ownship_reads_the_bus():
    own = _fixed(OwnShip())
    assert own.has_fix() and own.sentences == 4
    assert abs(own.lat - LAT) < 1e-5 and abs(own.lon - LON) < 1e-5
    assert own.sog == 6.4 and own.cog == 94.2 and own.heading == 91.0
    assert own.hdop == 1.6 and own.accuracy_m == 8.0 and own.quality == 1
    assert own.age(now=101.0) == 1.0
    assert own.fix_time == WHEN
    # Anything that is not GNSS is not ours to read.
    assert not own.consume("!AIVDM,1,1,,B,B52K>;h00Fc>jpUlNV@ikwpUoP06,0*4F")
    assert own.sentences == 4


def test_ownship_void_keeps_last_position():
    own = _fixed(OwnShip())
    for line in gnss.no_fix_sentences(WHEN):
        own.consume(line, now=200.0)
    assert not own.has_fix() and own.lat is not None


def test_ownship_has_nothing_to_transmit():
    """Our !AIVDO is the transceiver's job. Own ship only listens."""
    assert not hasattr(OwnShip(), "due")


def test_picture_ranges_and_sorts():
    own = _fixed(OwnShip(), heading=90.0)
    near = Target(mmsi=1, name="NEAR", sog=10.0, cog=180.0)
    near.lat, near.lon = offset(LAT, LON, 37.0, 4.2)
    far = Target(mmsi=2, name="FAR", sog=0.0, cog=None)
    far.lat, far.lon = offset(LAT, LON, 142.0, 11.7)
    lost = Target(mmsi=3, name="NO POSITION")
    picture = own.picture([far, lost, near])
    assert [c.name for c in picture] == ["NEAR", "FAR"]
    n, f = picture
    assert abs(n.range_nm - 4.2) < 0.05 and abs(n.bearing - 37.0) < 0.5
    assert abs(n.relative - 307.0) < 0.5
    assert n.cpa_nm is not None and n.tcpa_min is not None
    assert abs(f.range_nm - 11.7) < 0.05
    assert f.cpa_nm is not None                  # stopped, so still workable
    assert OwnShip().picture([near]) == []       # nothing to range from


# ----------------------------------------------------------------- readout --

def test_dmm_is_degrees_and_decimal_minutes():
    assert readout.dmm(38.04567, True) == "38° 02.740' N"
    assert readout.dmm(-84.50252, False) == "084° 30.151' W"
    assert readout.dmm(-0.5, True) == "00° 30.000' S"
    assert readout.dmm(38.9999999, True) == "39° 00.000' N"
    assert readout.dmm(None, True) == "---"


def test_readout_renders_the_picture():
    own = _fixed(OwnShip())
    target = Target(mmsi=366145872, name="ATLANTIC VOYAGER", ship_type=70,
                    sog=12.1, cog=200.0)
    target.lat, target.lon = offset(LAT, LON, 37.0, 4.2)
    text = readout.render(own, own.picture([target]), radius_nm=24.0,
                          now=101.0, speed_source="GNSS")
    assert "OWN SHIP   ARK CAPSULE   MMSI 367123450   Class B" in text
    assert "38° 02.740' N   084° 30.151' W" in text
    assert "SOG   6.4 kn      COG  094.2°T      HDG  091°T" in text
    assert "Fix   GPS, ±8 m (HDOP 1.6), 1 s ago, speed from GNSS" in text
    assert "CONTACTS - 1 within 24.0 nm" in text
    row = [line for line in text.splitlines() if "ATLANTIC VOYAGER" in line][0]
    assert "366145872" in row and "Cargo" in row and "4.2nm" in row
    assert "037°" in row and " 12.1 " in row


def test_readout_shows_dashes_never_sentinels():
    own = OwnShip()
    text = readout.render(own, [], radius_nm=24.0)
    assert "---" in text and "Fix   none yet" in text
    assert "CONTACTS - 0 within 24.0 nm" in text
    for sentinel in ("91.0", "181.0", "102.3", "360.0", "511"):
        assert sentinel not in text
    # Heard but unranged: say so rather than showing an empty table.
    text = readout.render(own, [], heard=7)
    assert "CONTACTS - 7, no own position to range them from" in text
    # A contact with nothing known about its motion gets dashes too.
    own = _fixed(OwnShip())
    ghost = Target(mmsi=5)
    ghost.lat, ghost.lon = offset(LAT, LON, 0.0, 1.0)
    row = readout.contacts_block(own.picture([ghost])).splitlines()[-1]
    assert row.count("---") == 4                 # name, sog, cpa, tcpa


def test_readout_survives_accuracy_without_hdop():
    # Seen on the rover 18 Nov: accuracy known (GST) but no HDOP, which
    # used to crash the readout and with it the whole of CLDP.
    own = _fixed(OwnShip())
    own.hdop = None
    own.accuracy_m = 28.0
    line = readout.render(own, own.picture([]), radius_nm=24.0, now=100.0)
    assert "±28 m" in line and "HDOP" not in line
