#!/usr/bin/env python3
"""
Correctness checks for the AIS encoder.

Proves three things: our checksum matches a real captured sentence, that
sentence decodes to the vessel it really was, and anything we encode decodes
back to what we put in. Then the parts that are easy to get subtly wrong:
the not-available sentinels, the Class B messages, and the two schedules.

Run:  python -m CLDP.tests.test_ais
      python -m pytest
"""

import random
import string
import sys

from CLDP.nmea.ais import (
    FIX_TYPE, NAV_STATUS, SHIP_TYPE, TIMESTAMP_STATE, RADIO_CS,
    STATIC_INTERVAL_S, SOG_NA, COG_NA, HEADING_NA, LAT_NA, LON_NA,
    TIMESTAMP_NA, unarmor, reassemble, encode_rot,
    build_type1, build_type18, decode_type1, decode_type5, decode_type18,
    decode_type24, generate_type1, generate_type5, generate_type18,
    generate_type24, reporting_interval, class_b_interval)
from CLDP.nmea.sentence import checksum, is_valid

# ---------------------------------------------------------------- self-test --

# A well-known real capture: a moored vessel in San Francisco Bay. The payload
# contains a backtick, so it is spliced in via chr(96) to stay shell-safe.
REFERENCE = "!AIVDM,1,1,,B,15M67FC000G?ufbE" + chr(96) + "FepT@3n00Sa,0*5C"


def _word(rng, lo, hi):
    return "".join(rng.choice(string.ascii_uppercase)
                   for _ in range(rng.randint(lo, hi)))


def random_params(rng=random):
    """Every field anywhere in its encodable range, whatever a ship would say.

    Physically silly vessels - a moored tanker doing 90 knots - which is what
    a round trip wants: the encoder has to carry any legal value, not only
    the sensible ones. Text stays short of its field width and never ends in
    a space, because the six-bit padding would eat it.
    """
    return {
        "mmsi": rng.randint(100000000, 999999999),
        "imo": rng.randint(1000000, 9999999),
        "callsign": _word(rng, 3, 7),
        "shipname": "{} {}".format(_word(rng, 3, 8), _word(rng, 3, 8)),
        "destination": _word(rng, 3, 20),
        "channel": rng.choice("AB"),
        "pos_accuracy": rng.randint(0, 1),
        "raim": rng.randint(0, 1),
        "radio": rng.randint(0, 524287),
        "dte": 0,
        "timestamp": rng.randint(0, 59),
        "nav_status": rng.choice(list(NAV_STATUS)),
        "sog": round(rng.uniform(0, 102.2), 1),
        "cog": round(rng.uniform(0, 359.9), 1),
        "heading": rng.randint(0, 359),
        "rot_field": encode_rot(round(rng.uniform(-120, 120), 1)),
        "maneuver": rng.randint(0, 2),
        "lat": round(rng.uniform(-90, 90), 5),
        "lon": round(rng.uniform(-180, 180), 5),
        "ship_type": rng.choice(list(SHIP_TYPE)),
        "to_bow": rng.randint(0, 511),
        "to_stern": rng.randint(0, 511),
        "to_port": rng.randint(0, 63),
        "to_starboard": rng.randint(0, 63),
        "draught": round(rng.uniform(0, 25.5), 1),
        "fix_type": rng.choice(list(FIX_TYPE)),
        "eta_month": rng.randint(0, 12),
        "eta_day": rng.randint(0, 31),
        "eta_hour": rng.randint(0, 24),
        "eta_minute": rng.randint(0, 60),
    }


def selftest():
    """Verify armoring, checksums, and round-trip packing of both messages."""
    ok = True

    body = REFERENCE[1:REFERENCE.index("*")]
    got, want = checksum(body), REFERENCE[-2:]
    print("checksum on reference sentence: {} (expected {}) {}".format(
        got, want, "OK" if got == want else "FAIL"))
    ok &= got == want

    ref = decode_type1(unarmor(REFERENCE.split(",")[5]))
    print("reference decodes to: type={} mmsi={} sog={} lat={:.5f} lon={:.5f}"
          .format(ref["type"], ref["mmsi"], ref["sog"], ref["lat"], ref["lon"]))
    ok &= ref["type"] == 1

    bad1 = bad5 = 0
    for _ in range(2000):
        p = random_params()

        line = generate_type1(p)[0]
        parts = line.split(",")
        b = decode_type1(unarmor(parts[5]))
        good = (b["mmsi"] == p["mmsi"]
                and b["nav_status"] == p["nav_status"]
                and abs(b["sog"] - p["sog"]) < 0.05
                and abs(b["lat"] - p["lat"]) < 1e-5
                and abs(b["lon"] - p["lon"]) < 1e-5
                and abs(b["cog"] - p["cog"]) < 0.05
                and b["heading"] == p["heading"]
                and b["rot_field"] == p["rot_field"]
                and checksum(line[1:line.index("*")]) == line[-2:]
                and len(parts[5]) == 28)
        bad1 += not good

        lines = generate_type5(p)
        d = decode_type5(reassemble(lines))
        good = (len(lines) == 2
                and d["type"] == 5
                and d["mmsi"] == p["mmsi"]
                and d["imo"] == p["imo"]
                and d["callsign"] == p["callsign"][:7]
                and d["shipname"] == p["shipname"][:20]
                and d["destination"] == p["destination"][:20]
                and d["ship_type"] == p["ship_type"]
                and d["to_bow"] == p["to_bow"]
                and d["to_stern"] == p["to_stern"]
                # A zero draught is the not-available sentinel on the wire,
                # so the honest decode of it is None rather than 0.0.
                and (d["draught"] is None if p["draught"] == 0
                     else abs(d["draught"] - p["draught"]) < 0.05)
                and all(checksum(x[1:x.index("*")]) == x[-2:] for x in lines))
        bad5 += not good

    print("type 1 round-trip, 2000 vessels: {} mismatches {}".format(
        bad1, "OK" if bad1 == 0 else "FAIL"))
    print("type 5 round-trip, 2000 vessels: {} mismatches {}".format(
        bad5, "OK" if bad5 == 0 else "FAIL"))
    ok &= bad1 == 0 and bad5 == 0

    print("\nsample: one vessel, both message types")
    p = random_params()
    for line in generate_type5(p):
        print("  " + line)
    print("  " + generate_type1(p)[0])
    print("  -> {} ({}), {} m, bound for {}".format(
        p["shipname"], SHIP_TYPE.get(p["ship_type"], "?"),
        p["to_bow"] + p["to_stern"], p["destination"]))

    return 0 if ok else 1


def test_selftest():
    """The same checks under pytest, so one runner serves CI and the desk."""
    assert selftest() == 0


# ---------------------------------------------------------------- fixtures --

def _kinematics(**overrides):
    """A complete, ordinary position report to poke holes in.

    Shared by the type 1 and type 18 builders, which both ignore the keys
    they have no field for.
    """
    p = dict(mmsi=367123450, nav_status=0, rot_field=encode_rot(0.0), sog=6.4,
             pos_accuracy=1, lon=-84.5025, lat=38.0457, cog=94.2, heading=91,
             timestamp=17, maneuver=0, raim=0, radio=0, channel="A")
    p.update(overrides)
    return p


def _static(**overrides):
    """A complete static block, with the Class B extras alongside the type 5 ones."""
    p = dict(mmsi=367123450, imo=9074729, callsign="WDE1234",
             shipname="ARK CAPSULE", ship_type=37, to_bow=2, to_stern=3,
             to_port=1, to_starboard=1, fix_type=1, eta_month=6, eta_day=15,
             eta_hour=14, eta_minute=30, draught=0.4, destination="LEXINGTON",
             dte=0, channel="A", vendor_id="ARK", unit_model=1, serial=42)
    p.update(overrides)
    return p


SENTINEL_FIELDS = ("sog", "cog", "heading", "lat", "lon", "timestamp")


# --------------------------------------------------------------- sentinels --

def test_sentinels_type1():
    """None goes out as the standard's raw sentinel and comes back as None."""
    bits = build_type1(**_kinematics(**{k: None for k in SENTINEL_FIELDS}))

    def raw(start, length):
        return int(bits[start:start + length], 2)

    assert raw(50, 10) == SOG_NA == 1023
    assert raw(116, 12) == COG_NA == 3600
    assert raw(128, 9) == HEADING_NA == 511
    assert raw(89, 27) == LAT_NA == 54600000
    assert raw(61, 28) == LON_NA == 108600000
    assert raw(137, 6) == TIMESTAMP_NA == 60

    d = decode_type1(bits)
    for key in SENTINEL_FIELDS:
        assert d[key] is None, key
    # The fields around them are untouched.
    assert d["mmsi"] == 367123450 and d["nav_status"] == 0
    assert d["rot_field"] == 0 and d["pos_accuracy"] == 1


def test_sentinels_one_at_a_time():
    """A single missing field must not disturb its neighbours in the layout."""
    for missing in SENTINEL_FIELDS:
        p = _kinematics(**{missing: None})
        for builder, decoder in ((build_type1, decode_type1),
                                 (build_type18, decode_type18)):
            d = decoder(builder(**p))
            assert d[missing] is None, (builder.__name__, missing)
            for key in SENTINEL_FIELDS:
                if key != missing:
                    assert abs(d[key] - p[key]) < 0.05, (builder.__name__, key)


def test_sentinels_type5():
    """No IMO number and no draught are both spelled 0 on the wire."""
    d = decode_type5(reassemble(generate_type5(_static(imo=None, draught=None))))
    assert d["imo"] is None and d["draught"] is None
    # Writing the zero explicitly is the same message, and reads back the same.
    d = decode_type5(reassemble(generate_type5(_static(imo=0, draught=0.0))))
    assert d["imo"] is None and d["draught"] is None
    # And an ordinary value is untouched by any of this.
    d = decode_type5(reassemble(generate_type5(_static())))
    assert d["imo"] == 9074729 and abs(d["draught"] - 0.4) < 0.05


def test_timestamp_states():
    """60 is not-available; 61 to 63 carry information and pass through."""
    for value, expect in ((60, None), (61, 61), (62, 62), (63, 63),
                          (0, 0), (59, 59)):
        d = decode_type1(build_type1(**_kinematics(timestamp=value)))
        assert d["timestamp"] == expect, value
    assert set(TIMESTAMP_STATE) == {60, 61, 62, 63}


# ----------------------------------------------------------------- Class B --

# A payload from a real Class B "CS" unit lying nearly still in New York
# harbour. Kept because it carries a heading sentinel from the wire: the unit
# has no compass, so it sends 511, and a decoder that scaled the field
# would report a heading of 511 degrees.
REFERENCE_18 = "B52K>;h00Fc>jpUlNV@ikwpUoP06"


def test_type18_reference():
    d = decode_type18(unarmor(REFERENCE_18))
    assert d["type"] == 18 and d["mmsi"] == 338087471
    assert d["heading"] is None
    assert abs(d["sog"] - 0.1) < 0.05 and abs(d["cog"] - 79.6) < 0.05
    assert abs(d["lat"] - 40.6845) < 1e-3 and abs(d["lon"] + 74.0721) < 1e-3
    assert d["timestamp"] == 49
    assert d["cs"] == 1 and d["radio"] == RADIO_CS


def test_type18_roundtrip():
    """Class B position reports survive the wire, sentinels included."""
    for _ in range(500):
        p = _kinematics(
            mmsi=random.randint(200000000, 799999999),
            sog=round(random.uniform(0, 102.2), 1),
            cog=round(random.uniform(0, 359.9), 1),
            heading=random.randint(0, 359),
            lat=round(random.uniform(-90, 90), 5),
            lon=round(random.uniform(-180, 180), 5),
            timestamp=random.randint(0, 59),
            pos_accuracy=random.randint(0, 1), raim=random.randint(0, 1),
            channel=random.choice("AB"))
        del p["radio"]        # let the builder supply the CS pattern
        line = generate_type18(p)[0]
        parts = line.split(",")
        assert parts[0] == "!AIVDM" and len(parts[5]) == 28 and is_valid(line)
        d = decode_type18(unarmor(parts[5]))
        assert d["type"] == 18 and d["mmsi"] == p["mmsi"]
        assert abs(d["sog"] - p["sog"]) < 0.05
        assert abs(d["cog"] - p["cog"]) < 0.05
        assert d["heading"] == p["heading"]
        assert abs(d["lat"] - p["lat"]) < 1e-5
        assert abs(d["lon"] - p["lon"]) < 1e-5
        assert d["timestamp"] == p["timestamp"]
        assert d["pos_accuracy"] == p["pos_accuracy"]
        assert d["raim"] == p["raim"]
        # A CS unit, as built by default.
        assert d["cs"] == 1 and d["radio"] == RADIO_CS
        # Nothing a Class B unit does not have leaked into the layout.
        assert "nav_status" not in d and "rot_field" not in d

    d = decode_type18(build_type18(**_kinematics(
        **{k: None for k in SENTINEL_FIELDS})))
    assert all(d[k] is None for k in SENTINEL_FIELDS)


def test_type24_roundtrip():
    """Both halves of the Class B static data, each its own sentence."""
    for _ in range(300):
        p = _static(
            mmsi=random.randint(200000000, 799999999),
            shipname="".join(random.choice("ABCDEFGHIJKLMNOPQRSTUVWXYZ 0123456789")
                             for _ in range(random.randint(0, 24))),
            callsign="".join(random.choice("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789")
                             for _ in range(random.randint(0, 9))),
            ship_type=random.choice(list(SHIP_TYPE)),
            to_bow=random.randint(0, 511), to_stern=random.randint(0, 511),
            to_port=random.randint(0, 63), to_starboard=random.randint(0, 63),
            vendor_id=random.choice(["ARK", "SRT", "GAR", ""]),
            unit_model=random.randint(0, 15), serial=random.randint(0, 1048575),
            channel=random.choice("AB"))
        lines = generate_type24(p)
        assert len(lines) == 2 and all(is_valid(x) for x in lines)
        # Part A is 160 bits, so its payload is 27 characters and 2 fill
        # bits; part B is 168, an even 28 characters.
        assert len(lines[0].split(",")[5]) == 27 and lines[0].endswith(",2*" + lines[0][-2:])
        assert len(lines[1].split(",")[5]) == 28 and lines[1].endswith(",0*" + lines[1][-2:])

        a = decode_type24(reassemble(lines[:1]))
        b = decode_type24(reassemble(lines[1:]))
        assert a["type"] == 24 and a["part"] == 0 and a["mmsi"] == p["mmsi"]
        assert a["shipname"] == p["shipname"][:20].rstrip()
        assert b["type"] == 24 and b["part"] == 1 and b["mmsi"] == p["mmsi"]
        assert b["ship_type"] == p["ship_type"]
        assert b["callsign"] == p["callsign"][:7]
        assert b["vendor_id"] == p["vendor_id"]
        assert b["unit_model"] == p["unit_model"] and b["serial"] == p["serial"]
        assert (b["to_bow"], b["to_stern"], b["to_port"], b["to_starboard"]) == (
            p["to_bow"], p["to_stern"], p["to_port"], p["to_starboard"])
        # Class B carries no voyage data at all.
        for key in ("imo", "draught", "destination", "eta_month"):
            assert key not in a and key not in b


def test_own_talker():
    """The same payload sent as us differs from traffic by one character."""
    p = _kinematics()
    vdm = generate_type18(p)[0]
    vdo = generate_type18(p, talker="AIVDO")[0]
    assert vdm.startswith("!AIVDM,") and vdo.startswith("!AIVDO,")
    assert vdm.split(",")[5] == vdo.split(",")[5]
    assert is_valid(vdm) and is_valid(vdo)
    assert generate_type1(p, talker="AIVDO")[0].startswith("!AIVDO,")
    assert all(x.startswith("!AIVDO,")
               for x in generate_type24(_static(), talker="AIVDO"))


# --------------------------------------------------------------- schedules --

def test_class_b_schedule():
    """Two rates only: three minutes when still, thirty seconds under way."""
    assert class_b_interval(0.0) == 180.0
    assert class_b_interval(1.9) == 180.0
    assert class_b_interval(2.0) == 30.0
    assert class_b_interval(25.0) == 30.0
    assert class_b_interval(None) == 180.0     # no speed known: treat as still
    assert STATIC_INTERVAL_S == 360.0
    # Class A is unchanged: anchored 3 min, cruising 10 s, fast and turning 2 s.
    assert reporting_interval(0.2, 1, 0.0) == 180.0
    assert reporting_interval(12.0, 0, 0.0) == 10.0
    assert reporting_interval(25.0, 0, 20.0) == 2.0


# ------------------------------------------------------------------ runner --

CHECKS = [test_sentinels_type1, test_sentinels_one_at_a_time,
          test_sentinels_type5, test_timestamp_states, test_type18_reference,
          test_type18_roundtrip, test_type24_roundtrip, test_own_talker,
          test_class_b_schedule]


def main():
    """Everything above, with a line per check and a non-zero exit on failure."""
    ok = selftest() == 0
    print()
    for check in CHECKS:
        try:
            check()
            print("{:<30} OK".format(check.__name__))
        except AssertionError as exc:
            ok = False
            print("{:<30} FAIL {}".format(check.__name__, exc))
    print("\n{}".format("ALL CHECKS PASSED" if ok else "SOMETHING FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
