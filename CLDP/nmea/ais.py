#!/usr/bin/env python3
"""
AIS message encoder and decoder - ITU-R M.1371 Class A and Class B.

This is the actual AIS work, and nothing else. It turns vessel parameters into
!AIVDM / !AIVDO NMEA sentences and back again:

    Class A - the commercial traffic around us
    type 1   position report    168 bits, 1 sentence,  sent every 2-10 s
    type 5   static and voyage  424 bits, 2 sentences, sent every 6 min

    Class B "CS" - what a small or uncrewed craft such as ARK carries
    type 18  position report    168 bits, 1 sentence,  every 30 s or 3 min
    type 24  static data, A + B 160 + 168 bits, 1 sentence each, every 6 min

Class B carries no voyage data at all - no IMO number, draught, destination
or ETA - and reports neither navigation status nor rate of turn.

!AIVDM is a message heard from another vessel; !AIVDO is the same payload as
our own transponder sends it. The map has to look at one character to know
which reports are us, which is why own ship is never mixed into the traffic.

Read this file to understand AIS. The GUI, the simulation, and the tests live
in separate files so they do not get in the way.
"""

import math

from CLDP.nmea.sentence import frame

# ------------------------------------------------------------------ tables --

NAV_STATUS = {
    0: "Under way using engine",
    1: "At anchor",
    2: "Not under command",
    3: "Restricted manoeuvrability",
    4: "Constrained by draught",
    5: "Moored",
    6: "Aground",
    7: "Engaged in fishing",
    8: "Under way sailing",
    # 14 is an AIS-SART, MOB-AIS or EPIRB-AIS that has been activated. 15 is
    # the default a transponder sends when nothing has been set - and it is
    # also what those same devices transmit while under test, so a 15 from a
    # beacon MMSI (970, 972, 974 prefixes) is a test, not a casualty.
    14: "AIS-SART / MOB / EPIRB active",
    15: "Undefined / default",
}

MANEUVER = {0: "Not available", 1: "No special maneuver", 2: "Special maneuver"}

SHIP_TYPE = {
    30: "Fishing",
    31: "Towing",
    33: "Dredging",
    35: "Military",
    36: "Sailing",
    37: "Pleasure craft",
    50: "Pilot vessel",
    51: "Search and rescue",
    52: "Tug",
    55: "Law enforcement",
    60: "Passenger",
    70: "Cargo",
    80: "Tanker",
    90: "Other",
}

FIX_TYPE = {
    0: "Undefined",
    1: "GPS",
    2: "GLONASS",
    3: "Combined GPS/GLONASS",
    6: "Integrated nav system",
    7: "Surveyed",
    8: "Galileo",
    15: "Internal GNSS",
}

# What the UTC-second field means above 59. 60 is plain "not available"; the
# other three are real information about where the position came from, so a
# decoder hands them back as they are rather than folding them into None.
TIMESTAMP_STATE = {
    60: "Not available",
    61: "Manual input",
    62: "Dead reckoning",
    63: "Positioning system inoperative",
}

# Not-available sentinels, as the raw field values. Scaling one of these as
# if it were a reading is the classic decoder bug: a stopped ship with no
# speed sensor comes out doing 102.3 knots, and a vessel with no fix sits at
# 91 degrees north. Encoders write these for None; decoders return None for
# them and never the scaled number.
SOG_NA = 1023            # 10 bits, 0.1 kn      -> 102.3
COG_NA = 3600            # 12 bits, 0.1 deg     -> 360.0
HEADING_NA = 511         # 9 bits
LAT_NA = 54600000        # 27 bits, 1/10000 min -> 91.0
LON_NA = 108600000       # 28 bits, 1/10000 min -> 181.0
ROT_NA = -128            # handled by encode_rot / decode_rot
TIMESTAMP_NA = 60
DRAUGHT_NA = 0
IMO_NA = 0

# Position accuracy is one bit: 1 means the fix is good to 10 m or better, 0
# means worse than that or unknown. It says nothing about how the fix was
# made - an ordinary GPS under a clear sky earns a 1, and DGPS is not implied.

# The AIS six-bit character set, used for text fields inside a message. This is
# a different mapping from the payload armoring further down - do not confuse
# the two.
SIXBIT_ASCII = ("@ABCDEFGHIJKLMNOPQRSTUVWXYZ[\\]^_ !\"#$%&'()*+,-./"
                "0123456789:;<=>?")


# ---------------------------------------------------------------- bit-level --

def _u(value, bits):
    """Unsigned integer field -> bit string."""
    return format(int(value) & ((1 << bits) - 1), "0{}b".format(bits))


def _s(value, bits):
    """Signed two's-complement field -> bit string, clamped to range."""
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    value = max(lo, min(hi, int(value)))
    return format(value & ((1 << bits) - 1), "0{}b".format(bits))


def _na(value, scale, sentinel):
    """Scaled numeric field, with None becoming the not-available sentinel."""
    return sentinel if value is None else int(round(value * scale))


def _value(raw, scale, sentinel):
    """Inverse of _na: the sentinel -> None, anything else unscaled."""
    if raw == sentinel:
        return None
    return raw / scale if scale != 1 else raw


def _uint(bits, start, length):
    """Unsigned field out of a payload bit string."""
    return int(bits[start:start + length], 2)


def _sint(bits, start, length):
    """Signed two's-complement field out of a payload bit string."""
    value = _uint(bits, start, length)
    return value - (1 << length) if value & (1 << (length - 1)) else value


def encode_text(text, n_chars):
    """Text -> six-bit character bits, padded or truncated to n_chars.

    Characters outside the AIS set become '?'. Padding is '@' (value 0), which
    decoders strip when displaying the field.
    """
    text = (text or "").upper()[:n_chars]
    bits = ""
    for ch in text:
        idx = SIXBIT_ASCII.find(ch)
        bits += _u(idx if idx >= 0 else 63, 6)
    bits += _u(0, 6) * (n_chars - len(text))
    return bits


def decode_text(bits):
    """Six-bit character bits -> text, with padding stripped."""
    out = ""
    for i in range(0, len(bits) - 5, 6):
        out += SIXBIT_ASCII[int(bits[i:i + 6], 2)]
    return out.rstrip("@").rstrip()


def encode_rot(deg_per_min):
    """Turn rate in deg/min -> the 8-bit AIS ROT field.

    AIS does not store the raw rate; it stores 4.733 * sqrt(rate), which gives
    fine resolution near zero and coarse resolution at high turn rates.
    """
    if deg_per_min is None:
        return -128  # not available
    raw = min(int(round(4.733 * math.sqrt(abs(deg_per_min)))), 126)
    return -raw if deg_per_min < 0 else raw


def decode_rot(field):
    """Inverse of encode_rot, for display and round-trip checks."""
    if field == -128:
        return None
    return math.copysign((abs(field) / 4.733) ** 2, field)


# ------------------------------------------------------------- message body --

def build_type1(mmsi, nav_status, rot_field, sog, pos_accuracy, lon, lat,
                cog, heading, timestamp, maneuver, raim, radio, repeat=0,
                **_ignored):
    """168-bit position report. This is the message sent every few seconds.

    Values are scaled integers: speed in tenths of a knot, coordinates in
    ten-thousandths of a minute, course in tenths of a degree. None for any
    of sog, lon, lat, cog, heading or timestamp writes that field's
    not-available sentinel.
    """
    bits = ""
    bits += _u(1, 6)                              # message type
    bits += _u(repeat, 2)                         # repeat indicator
    bits += _u(mmsi, 30)                          # MMSI
    bits += _u(nav_status, 4)                     # navigation status
    bits += _s(rot_field, 8)                      # rate of turn
    bits += _u(_na(sog, 10, SOG_NA), 10)          # speed over ground
    bits += _u(pos_accuracy, 1)                   # position accuracy, 1 = within 10 m
    bits += _s(_na(lon, 600000, LON_NA), 28)      # longitude
    bits += _s(_na(lat, 600000, LAT_NA), 27)      # latitude
    bits += _u(_na(cog, 10, COG_NA), 12)          # course over ground
    bits += _u(_na(heading, 1, HEADING_NA), 9)    # true heading
    bits += _u(_na(timestamp, 1, TIMESTAMP_NA), 6)  # UTC second
    bits += _u(maneuver, 2)                       # manoeuvre indicator
    bits += _u(0, 3)                              # spare
    bits += _u(raim, 1)                           # RAIM flag
    bits += _u(radio, 19)                         # radio status
    assert len(bits) == 168, len(bits)
    return bits


def build_type5(mmsi, imo, callsign, shipname, ship_type, to_bow, to_stern,
                to_port, to_starboard, fix_type, eta_month, eta_day, eta_hour,
                eta_minute, draught, destination, dte=0, repeat=0, ais_version=0,
                **_ignored):
    """424-bit static and voyage report. Sent every 6 minutes.

    This is what gives a target a name, a size, and a destination. It is too
    long for one NMEA sentence, so it always ships as two fragments.
    """
    bits = ""
    bits += _u(5, 6)                              # message type
    bits += _u(repeat, 2)                         # repeat indicator
    bits += _u(mmsi, 30)                          # MMSI
    bits += _u(ais_version, 2)                    # AIS version
    bits += _u(_na(imo, 1, IMO_NA), 30)           # IMO number, 0 = not available
    bits += encode_text(callsign, 7)              # call sign
    bits += encode_text(shipname, 20)             # vessel name
    bits += _u(ship_type, 8)                      # ship and cargo type
    bits += _u(to_bow, 9)                         # dimension to bow
    bits += _u(to_stern, 9)                       # dimension to stern
    bits += _u(to_port, 6)                        # dimension to port
    bits += _u(to_starboard, 6)                   # dimension to starboard
    bits += _u(fix_type, 4)                       # position fix device
    bits += _u(eta_month, 4)                      # ETA month
    bits += _u(eta_day, 5)                        # ETA day
    bits += _u(eta_hour, 5)                       # ETA hour
    bits += _u(eta_minute, 6)                     # ETA minute
    bits += _u(_na(draught, 10, DRAUGHT_NA), 8)   # maximum draught, 0 = N/A
    bits += encode_text(destination, 20)          # destination
    bits += _u(dte, 1)                            # data terminal ready
    bits += _u(0, 1)                              # spare
    assert len(bits) == 424, len(bits)
    return bits


# What a Class B "CS" unit puts in the 20-bit radio status of a type 18. The
# first bit selects ITDMA, and the rest is the fixed pattern the standard
# assigns to carrier-sense units, which hold no slot map to report.
RADIO_CS = 0b11100000000000000110


def build_type18(mmsi, sog, pos_accuracy, lon, lat, cog, heading, timestamp,
                 raim=0, radio=RADIO_CS, cs=1, display=0, dsc=1, band=1,
                 msg22=1, assigned=0, repeat=0, **_ignored):
    """168-bit Class B position report. The type 1 of a small craft.

    The kinematics are laid out exactly as in type 1 but with no navigation
    status and no rate of turn, since a Class B unit has neither to report.
    The freed bits carry the capability flags of the unit instead.
    """
    bits = ""
    bits += _u(18, 6)                             # message type
    bits += _u(repeat, 2)                         # repeat indicator
    bits += _u(mmsi, 30)                          # MMSI
    bits += _u(0, 8)                              # regional reserved
    bits += _u(_na(sog, 10, SOG_NA), 10)          # speed over ground
    bits += _u(pos_accuracy, 1)                   # position accuracy, 1 = within 10 m
    bits += _s(_na(lon, 600000, LON_NA), 28)      # longitude
    bits += _s(_na(lat, 600000, LAT_NA), 27)      # latitude
    bits += _u(_na(cog, 10, COG_NA), 12)          # course over ground
    bits += _u(_na(heading, 1, HEADING_NA), 9)    # true heading
    bits += _u(_na(timestamp, 1, TIMESTAMP_NA), 6)  # UTC second
    bits += _u(0, 2)                              # regional reserved
    bits += _u(cs, 1)                             # 1 = carrier sense, 0 = SOTDMA
    bits += _u(display, 1)                        # has a display
    bits += _u(dsc, 1)                            # has DSC
    bits += _u(band, 1)                           # can use the whole marine band
    bits += _u(msg22, 1)                          # accepts message 22 channel management
    bits += _u(assigned, 1)                       # assigned mode
    bits += _u(raim, 1)                           # RAIM flag
    bits += _u(radio, 20)                         # radio status
    assert len(bits) == 168, len(bits)
    return bits


def build_type24a(mmsi, shipname, repeat=0, **_ignored):
    """160-bit Class B static data, part A: the name and nothing else."""
    bits = ""
    bits += _u(24, 6)                             # message type
    bits += _u(repeat, 2)                         # repeat indicator
    bits += _u(mmsi, 30)                          # MMSI
    bits += _u(0, 2)                              # part number A
    bits += encode_text(shipname, 20)             # vessel name
    assert len(bits) == 160, len(bits)
    return bits


def build_type24b(mmsi, ship_type, callsign, to_bow, to_stern, to_port,
                  to_starboard, vendor_id="", unit_model=0, serial=0,
                  repeat=0, **_ignored):
    """168-bit Class B static data, part B: type, call sign, dimensions.

    Parts A and B are separate messages, each its own sentence, and a
    receiver pairs them by MMSI. There is no voyage block: Class B has no
    IMO number, draught, destination or ETA to give.
    """
    bits = ""
    bits += _u(24, 6)                             # message type
    bits += _u(repeat, 2)                         # repeat indicator
    bits += _u(mmsi, 30)                          # MMSI
    bits += _u(1, 2)                              # part number B
    bits += _u(ship_type, 8)                      # ship and cargo type
    bits += encode_text(vendor_id, 3)             # vendor ID
    bits += _u(unit_model, 4)                     # unit model code
    bits += _u(serial, 20)                        # serial number
    bits += encode_text(callsign, 7)              # call sign
    bits += _u(to_bow, 9)                         # dimension to bow
    bits += _u(to_stern, 9)                       # dimension to stern
    bits += _u(to_port, 6)                        # dimension to port
    bits += _u(to_starboard, 6)                   # dimension to starboard
    bits += _u(0, 6)                              # spare
    assert len(bits) == 168, len(bits)
    return bits


# ----------------------------------------------------------- NMEA packaging --

def armor(bits):
    """6-bit ASCII armoring: bit string -> (payload text, fill bit count)."""
    fill = (-len(bits)) % 6
    bits += "0" * fill
    out = []
    for i in range(0, len(bits), 6):
        value = int(bits[i:i + 6], 2)
        out.append(chr(value + 48 if value < 40 else value + 56))
    return "".join(out), fill


def unarmor(payload, fill=0):
    """Payload text -> bit string, for verifying what we just built."""
    bits = ""
    for ch in payload:
        value = ord(ch) - 48
        if value > 40:
            value -= 8
        bits += format(value, "06b")
    return bits[:len(bits) - fill] if fill else bits


def sentences(bits, channel="A", msg_id=0, max_chars=60, talker="AIVDM"):
    """Bit string -> list of complete !AIVDM (or !AIVDO) sentences.

    An NMEA line caps out around 82 characters, so anything longer than one
    payload is split into numbered fragments sharing a sequential message ID.
    The fill-bit count belongs to the final fragment only.

    The talker is AIVDM for traffic we hear and AIVDO for what our own
    transponder sends. The payload is identical either way.
    """
    payload, fill = armor(bits)
    chunks = [payload[i:i + max_chars]
              for i in range(0, len(payload), max_chars)]
    total = len(chunks)
    out = []
    for index, chunk in enumerate(chunks, start=1):
        body = "{},{},{},{},{},{},{}".format(
            talker, total, index,
            msg_id % 10 if total > 1 else "",
            channel, chunk,
            fill if index == total else 0)
        out.append(frame(body))
    return out


def generate_type1(p, msg_id=0, talker="AIVDM"):
    """Parameter dict -> the single sentence of a position report."""
    return sentences(build_type1(**p), channel=p["channel"], msg_id=msg_id,
                     talker=talker)


def generate_type5(p, msg_id=0, talker="AIVDM"):
    """Parameter dict -> the two sentences of a static and voyage report."""
    return sentences(build_type5(**p), channel=p["channel"], msg_id=msg_id,
                     talker=talker)


def generate_type18(p, msg_id=0, talker="AIVDM"):
    """Parameter dict -> the single sentence of a Class B position report."""
    return sentences(build_type18(**p), channel=p["channel"], msg_id=msg_id,
                     talker=talker)


def generate_type24(p, msg_id=0, talker="AIVDM"):
    """Parameter dict -> two sentences, part A then part B, each one message."""
    return (sentences(build_type24a(**p), channel=p["channel"], msg_id=msg_id,
                      talker=talker)
            + sentences(build_type24b(**p), channel=p["channel"],
                        msg_id=msg_id, talker=talker))


# ------------------------------------------------------------------ decoding --

def decode_type1(bits):
    """Unpack a type 1 payload back into readable values.

    A not-available field comes back as None, never as its scaled sentinel.
    """
    def u(start, length):
        return _uint(bits, start, length)

    def s(start, length):
        return _sint(bits, start, length)

    return {
        "type": u(0, 6),
        "mmsi": u(8, 30),
        "nav_status": u(38, 4),
        "rot_field": s(42, 8),
        "sog": _value(u(50, 10), 10.0, SOG_NA),
        "pos_accuracy": u(60, 1),
        "lon": _value(s(61, 28), 600000.0, LON_NA),
        "lat": _value(s(89, 27), 600000.0, LAT_NA),
        "cog": _value(u(116, 12), 10.0, COG_NA),
        "heading": _value(u(128, 9), 1, HEADING_NA),
        "timestamp": _value(u(137, 6), 1, TIMESTAMP_NA),
        "maneuver": u(143, 2),
        "raim": u(148, 1),
        "radio": u(149, 19),
    }


def decode_type5(bits):
    """Unpack a type 5 payload back into readable values."""
    def u(start, length):
        return _uint(bits, start, length)

    return {
        "type": u(0, 6),
        "mmsi": u(8, 30),
        "imo": _value(u(40, 30), 1, IMO_NA),
        "callsign": decode_text(bits[70:112]),
        "shipname": decode_text(bits[112:232]),
        "ship_type": u(232, 8),
        "to_bow": u(240, 9),
        "to_stern": u(249, 9),
        "to_port": u(258, 6),
        "to_starboard": u(264, 6),
        "fix_type": u(270, 4),
        "eta_month": u(274, 4),
        "eta_day": u(278, 5),
        "eta_hour": u(283, 5),
        "eta_minute": u(288, 6),
        "draught": _value(u(294, 8), 10.0, DRAUGHT_NA),
        "destination": decode_text(bits[302:422]),
        "dte": u(422, 1),
    }


def decode_type18(bits):
    """Unpack a type 18 payload back into readable values."""
    def u(start, length):
        return _uint(bits, start, length)

    def s(start, length):
        return _sint(bits, start, length)

    return {
        "type": u(0, 6),
        "mmsi": u(8, 30),
        "sog": _value(u(46, 10), 10.0, SOG_NA),
        "pos_accuracy": u(56, 1),
        "lon": _value(s(57, 28), 600000.0, LON_NA),
        "lat": _value(s(85, 27), 600000.0, LAT_NA),
        "cog": _value(u(112, 12), 10.0, COG_NA),
        "heading": _value(u(124, 9), 1, HEADING_NA),
        "timestamp": _value(u(133, 6), 1, TIMESTAMP_NA),
        "cs": u(141, 1),
        "display": u(142, 1),
        "dsc": u(143, 1),
        "band": u(144, 1),
        "msg22": u(145, 1),
        "assigned": u(146, 1),
        "raim": u(147, 1),
        "radio": u(148, 20),
    }


def decode_type24(bits):
    """Unpack either part of a type 24. The 'part' key says which one."""
    def u(start, length):
        return _uint(bits, start, length)

    out = {"type": u(0, 6), "mmsi": u(8, 30), "part": u(38, 2)}
    if out["part"] == 0:
        out["shipname"] = decode_text(bits[40:160])
    else:
        out.update({
            "ship_type": u(40, 8),
            "vendor_id": decode_text(bits[48:66]),
            "unit_model": u(66, 4),
            "serial": u(70, 20),
            "callsign": decode_text(bits[90:132]),
            "to_bow": u(132, 9),
            "to_stern": u(141, 9),
            "to_port": u(150, 6),
            "to_starboard": u(156, 6),
        })
    return out


def reassemble(lines):
    """Join the payloads of a multi-fragment message back into one bit string."""
    parts = [line.split(",") for line in lines]
    payload = "".join(p[5] for p in parts)
    fill = int(parts[-1][6].split("*")[0])
    return unarmor(payload, fill)


# --------------------------------------------------------------- schedules --

# Static data goes out every six minutes from both classes: type 5 from a
# Class A unit, type 24 parts A and B from a Class B one.
STATIC_INTERVAL_S = 360.0


def reporting_interval(sog, nav_status, rot_deg_min):
    """Class A transmit period in seconds, per the ITU-R M.1371 schedule.

    The rate is state-dependent: fast or turning vessels report far more often
    than one sitting at anchor.
    """
    turning = abs(rot_deg_min) > 5
    if nav_status in (1, 5) and sog <= 3:
        return 180.0
    if sog > 23:
        return 2.0
    if sog > 14:
        return 2.0 if turning else 6.0
    return 10.0 / 3 if turning else 10.0


def class_b_interval(sog):
    """Class B "CS" transmit period in seconds for a type 18.

    Only two rates, because a carrier-sense unit has no navigation status or
    turn rate to key on: three minutes while effectively stationary, thirty
    seconds once it is making way.
    """
    return 180.0 if sog is None or sog < 2.0 else 30.0
