#!/usr/bin/env python3
"""
Checks on the receiver: what goes on the wire comes back off it intact,
identity and position merge into one target, and a target that stops
talking eventually stops being believed.

Run:  python -m pytest CLDP/tests/test_receiver.py
"""

import datetime

from CLDP.nav.receiver import (
    DROP_AFTER_S, STALE_AFTER_S, AISReceiver, Target)
from CLDP.nav.ownship import OwnShip
from CLDP.nmea import gnss
from CLDP.nmea.ais import (
    encode_rot, generate_type1, generate_type5, generate_type18,
    generate_type24)

OWN = (38.04567, -84.50252)


def _class_b(**kw):
    """One Class B unit, as the type 18 and 24 encoders want it."""
    p = dict(mmsi=367123450, shipname="ARK CAPSULE", callsign="WDE9999",
             ship_type=37, to_bow=2, to_stern=3, to_port=1, to_starboard=1,
             lat=OWN[0], lon=OWN[1], sog=6.0, cog=90.0, heading=91,
             pos_accuracy=0, timestamp=0, vendor_id="ARK", serial=7,
             channel="A")
    p.update(kw)
    return p


def _vessel(**kw):
    """One complete vessel, as both encoders want it."""
    p = dict(mmsi=366145872, shipname="ATLANTIC VOYAGER", callsign="WDE1234",
             imo=9074729, ship_type=70, to_bow=140, to_stern=70, to_port=16,
             to_starboard=16, draught=9.5, destination="NEW YORK",
             lat=38.1, lon=-84.4, sog=12.1, cog=200.0, heading=198,
             nav_status=0, rot_deg_min=0.0, rot_field=encode_rot(0.0),
             pos_accuracy=1, raim=0, radio=0, timestamp=17, maneuver=0,
             fix_type=1, eta_month=6, eta_day=15, eta_hour=14, eta_minute=30,
             dte=0, channel="A")
    p.update(kw)
    return p


# ------------------------------------------------------------------ merging --

def test_position_and_identity_merge_into_one_target():
    """Type 1 says where, type 5 says what. One MMSI, one record."""
    rx = AISReceiver()
    p = _vessel()

    assert rx.consume(generate_type1(p)[0], now=100.0)
    t = rx.get(366145872)
    # Position alone: located, but still anonymous.
    assert t.has_position and not t.has_identity
    assert abs(t.lat - 38.1) < 1e-5 and abs(t.sog - 12.1) < 0.05
    assert t.name == "" and t.transponder_class == "A"

    for line in generate_type5(p):
        rx.consume(line, now=101.0)
    t = rx.get(366145872)
    assert t.has_identity and t.name == "ATLANTIC VOYAGER"
    assert t.callsign == "WDE1234" and t.imo == 9074729
    assert t.ship_type == 70 and t.destination == "NEW YORK"
    assert t.length_m == 210 and t.beam_m == 32
    assert abs(t.draught - 9.5) < 0.05
    # The position from the earlier message is untouched by the static one.
    assert abs(t.lat - 38.1) < 1e-5
    assert t.position_reports == 1 and t.static_reports == 1
    assert len(rx.targets(101.0)) == 1


def test_class_b_parts_a_and_b_both_land():
    """Part B must not blank the name part A supplied."""
    rx = AISReceiver()
    for line in generate_type24(_class_b()) + generate_type18(_class_b()):
        rx.consume(line, now=100.0)
    t = rx.get(367123450)
    assert t.transponder_class == "B"
    assert t.name == "ARK CAPSULE" and t.callsign == "WDE9999"
    assert t.ship_type == 37 and t.length_m == 5
    assert abs(t.sog - 6.0) < 0.05 and t.heading == 91
    # Class B reports neither of these, so they stay unknown rather than 0.
    assert t.nav_status is None and t.rot_deg_min is None
    # Both static parts are kept, so the raw view shows the whole record.
    assert len(t.raw_static) == 2
    assert len(t.raw()) == 3


def test_fragments_are_reassembled_even_when_interleaved():
    """Two vessels sending type 5 at once must not blend into each other."""
    rx = AISReceiver()
    a = generate_type5(_vessel(mmsi=111111111, shipname="FIRST"), msg_id=1)
    b = generate_type5(_vessel(mmsi=222222222, shipname="SECOND",
                               channel="B"), msg_id=2)
    assert len(a) == len(b) == 2
    for line in (a[0], b[0], a[1], b[1]):
        rx.consume(line, now=100.0)
    assert rx.get(111111111).name == "FIRST"
    assert rx.get(222222222).name == "SECOND"
    assert rx.bad == 0


def test_rubbish_is_counted_not_raised():
    rx = AISReceiver()
    good = generate_type1(_vessel())[0]
    assert not rx.consume(good[:-1] + "0")            # checksum wrong
    assert not rx.consume("!AIVDM,1,1,,A,,0*52")      # empty payload
    assert not rx.consume("!AIVDM,1,1,,A")            # truncated
    assert rx.bad >= 2 and rx.targets() == []
    # A good one still gets through afterwards.
    assert rx.consume(good, now=100.0)


def test_own_transmissions_and_gnss_are_not_traffic():
    """A real unit does not hear itself, and GNSS is not its business."""
    rx = AISReceiver()
    own = OwnShip()
    for line in gnss.fix_sentences(
            datetime.datetime.now(datetime.timezone.utc),
            OWN[0], OWN[1], sog=6.0, cog=90.0, heading=91, accuracy_m=8.0):
        own.consume(line)
        assert not rx.consume(line)
    ours = (generate_type24(_class_b(), talker="AIVDO")
            + generate_type18(_class_b(), talker="AIVDO"))
    for line in ours:
        assert line.startswith("!AIVDO,")
        assert not rx.consume(line)
    assert rx.targets() == [] and rx.decoded == 0 and rx.ignored > 0


# ------------------------------------------------------------------ ageing --

def test_stale_then_dropped():
    """Nothing announces a departure, so silence is the only signal."""
    rx = AISReceiver()
    rx.consume(generate_type1(_vessel())[0], now=100.0)
    t = rx.get(366145872)

    assert not rx.stale(t, 100.0 + STALE_AFTER_S - 1)
    assert rx.stale(t, 100.0 + STALE_AFTER_S + 1)
    # Stale is not gone: the last known position still means something.
    assert len(rx.targets(100.0 + STALE_AFTER_S + 1)) == 1

    assert len(rx.targets(100.0 + DROP_AFTER_S - 1)) == 1
    assert len(rx.targets(100.0 + DROP_AFTER_S + 1)) == 0
    assert rx.dropped == 1


def test_any_message_keeps_a_target_alive():
    """A six-minute static report is enough to stay on the plot."""
    rx = AISReceiver()
    p = _vessel()
    rx.consume(generate_type1(p)[0], now=100.0)
    for line in generate_type5(p):
        rx.consume(line, now=340.0)
    # The position is old, but the vessel has been heard from recently.
    assert len(rx.targets(400.0)) == 1
    assert rx.get(366145872).age(400.0) == 60.0


def test_age_before_anything_is_heard():
    assert Target(mmsi=1).age(100.0) is None
    assert Target(mmsi=1).last_heard is None
    assert not Target(mmsi=1).is_stale(100.0)

