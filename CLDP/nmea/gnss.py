#!/usr/bin/env python3
"""
GNSS sentences - what a GPS/IMU chip says on the bus.

    $GPRMC  position, speed and course over ground, date, status A/V
    $GPGGA  position, fix quality, satellites in use, HDOP, altitude
    $GPVTG  course and speed over ground
    $HCHDT  true heading, from the magnetometer

These are the four a chart plotter actually reads. RMC alone is enough to
plot own ship; GGA adds how good the fix is; VTG repeats the motion for
software that only listens to it; HDT is where the bow points, which RMC
cannot say because it only knows where the ship is going.

The HDT talker is HC, a magnetic compass, because that is what a phone's
magnetometer is; a gyro would say HE. The heading is still labelled T for
true, since the local declination is applied before it gets here.

HDOP
----
The phone reports position accuracy in metres: a radius the true position
is inside with about 68 percent probability. $GPGGA carries HDOP, the
horizontal dilution of precision, which is dimensionless - a multiplier on
the receiver's basic ranging error that comes from the geometry of the
satellites in view. A real receiver computes HDOP from that geometry. The
phone does not expose it, so it is estimated here by dividing the metres
back out:

    HDOP = accuracy_m / UERE_M

with UERE_M, the user equivalent range error, taken as 5.0 m - a typical
figure for a single-frequency civilian receiver. This is an estimate, not a
measurement, and it is only as good as the assumed UERE. The metre value
itself is kept for the readout, because "8 m" tells an operator more than
"HDOP 1.6" does.

The parsers at the bottom are the other direction. Own ship reads these
back off the bus rather than reaching into the phone driver, so that a real
receiver can replace the phone without anything downstream noticing.
"""

import datetime

from CLDP.nmea.sentence import frame, is_valid

UERE_M = 5.0

# A fix older than this is reported as void. The phone has stopped posting,
# and a receiver that has lost lock says so rather than repeating the last
# position it had.
STALE_S = 15.0


def hdop(accuracy_m):
    """Metres of accuracy -> an HDOP estimate, on the assumption above."""
    return None if accuracy_m is None else round(accuracy_m / UERE_M, 1)


def accuracy_from_hdop(value):
    """The inverse, for reading a GGA back into metres."""
    return None if value is None else value * UERE_M


# ---------------------------------------------------------------- fields --

def _coord(value, is_lat):
    """Degrees -> (ddmm.mmmm, hemisphere), the NMEA spelling of a coordinate.

    Four decimals of a minute is 0.19 m, well inside what any phone can
    measure, and matches the resolution AIS uses.
    """
    if value is None:
        return "", ""
    hemi = ("N" if value >= 0 else "S") if is_lat else ("E" if value >= 0 else "W")
    value = abs(value)
    degrees = int(value)
    minutes = (value - degrees) * 60.0
    if round(minutes, 4) >= 60.0:          # 38.99999 rounds up a whole degree
        degrees, minutes = degrees + 1, 0.0
    width = 2 if is_lat else 3
    return "{:0{}d}{:07.4f}".format(degrees, width, minutes), hemi


def _time(when):
    return when.strftime("%H%M%S") + ".{:02d}".format(when.microsecond // 10000)


def _date(when):
    return when.strftime("%d%m%y")


def _num(value, spec):
    """A numeric field, or the empty field NMEA uses for 'not available'."""
    return "" if value is None else format(value, spec)


def _float(text):
    return float(text) if text else None


def _parse_coord(text, hemi):
    if not text:
        return None
    point = text.index(".")
    degrees = int(text[:point - 2])
    minutes = float(text[point - 2:])
    value = degrees + minutes / 60.0
    return -value if hemi in ("S", "W") else value


# -------------------------------------------------------------- builders --

def gprmc(when, lat, lon, sog=None, cog=None, valid=True):
    """Recommended minimum: the one sentence every plotter understands.

    Status A means the fix is good; V is a warning that it is not, and a
    receiver without a fix sends V with the position fields empty.
    """
    lat_s, ns = _coord(lat, True)
    lon_s, ew = _coord(lon, False)
    body = "GPRMC,{},{},{},{},{},{},{},{},{},,,{}".format(
        _time(when), "A" if valid else "V", lat_s, ns, lon_s, ew,
        _num(sog, ".1f"), _num(cog, ".1f"), _date(when),
        "A" if valid else "N")
    return frame(body, "$")


def gpgga(when, lat, lon, quality=1, satellites=None, hdop_value=None,
          altitude=None):
    """Fix data: how good the position is, not just where it is.

    Quality 0 is no fix, 1 an ordinary GPS fix, 2 differential. The phone
    never says how many satellites it is using, so that field goes out empty
    rather than invented.
    """
    lat_s, ns = _coord(lat, True)
    lon_s, ew = _coord(lon, False)
    body = "GPGGA,{},{},{},{},{},{},{},{},{},M,,M,,".format(
        _time(when), lat_s, ns, lon_s, ew, quality,
        _num(satellites, "02d"), _num(hdop_value, ".1f"),
        _num(altitude, ".1f"))
    return frame(body, "$")


def gpvtg(cog=None, sog=None):
    """Course and speed made good. Magnetic course is left empty: the
    receiver knows true course from the track, not magnetic."""
    body = "GPVTG,{},T,,M,{},N,{},K,{}".format(
        _num(cog, ".1f"), _num(sog, ".1f"),
        _num(None if sog is None else sog * 1.852, ".1f"),
        "A" if sog is not None else "N")
    return frame(body, "$")


def hdt(heading):
    """True heading from the compass - where the bow points."""
    return frame("HCHDT,{},T".format(_num(heading, ".1f")), "$")


def rot(deg_per_min):
    """Rate of turn, degrees a minute; negative is turning to port."""
    return frame("TIROT,{},A".format(_num(deg_per_min, ".1f")), "$")


def gpgst(when, h_acc_m=None, v_acc_m=None):
    """Position error in metres. The receiver gives one horizontal figure,
    so it goes in both the latitude and longitude fields."""
    body = "GPGST,{},,,,,{},{},{}".format(
        _time(when), _num(h_acc_m, ".1f"), _num(h_acc_m, ".1f"),
        _num(v_acc_m, ".1f"))
    return frame(body, "$")


def gpzda(when):
    """UTC date and time, with the local zone left empty."""
    body = "GPZDA,{},{:02d},{:02d},{:04d},,".format(
        _time(when), when.day, when.month, when.year)
    return frame(body, "$")


def fix_sentences(when, lat, lon, sog=None, cog=None, heading=None,
                  accuracy_m=None, altitude=None, valid=True):
    """The four sentences for one fix, in the order a receiver sends them.

    HDT only goes out when there is a heading: a receiver with no compass
    attached simply does not talk about heading.
    """
    out = [
        gprmc(when, lat, lon, sog, cog, valid),
        gpgga(when, lat, lon, quality=1 if valid else 0,
              hdop_value=hdop(accuracy_m), altitude=altitude),
        gpvtg(cog, sog),
    ]
    if heading is not None:
        out.append(hdt(heading))
    return out


def no_fix_sentences(when):
    """What a receiver says while it has nothing: alive, but void."""
    return [gprmc(when, None, None, valid=False),
            gpgga(when, None, None, quality=0)]


# --------------------------------------------------------------- parsers --

def parse(sentence):
    """One GNSS sentence -> a dict of its values, or None if it is not one.

    The four sentences above are understood, and the three the Pixhawk adds
    (ROT, GST, ZDA); anything else, and anything with a bad checksum, comes
    back as None so a consumer can ignore it in one test. Unavailable fields
    are None, never zero.
    """
    line = sentence.strip()
    if not is_valid(line) or line[0] != "$":
        return None
    fields = line[1:-3].split(",")
    kind = fields[0][2:]
    try:
        if kind == "RMC":
            return {
                "type": "RMC",
                "time": fields[1],
                "valid": fields[2] == "A",
                "lat": _parse_coord(fields[3], fields[4]),
                "lon": _parse_coord(fields[5], fields[6]),
                "sog": _float(fields[7]),
                "cog": _float(fields[8]),
                "date": fields[9],
            }
        if kind == "GGA":
            return {
                "type": "GGA",
                "time": fields[1],
                "lat": _parse_coord(fields[2], fields[3]),
                "lon": _parse_coord(fields[4], fields[5]),
                "quality": int(fields[6]) if fields[6] else 0,
                "satellites": int(fields[7]) if fields[7] else None,
                "hdop": _float(fields[8]),
                "altitude": _float(fields[9]),
            }
        if kind == "VTG":
            return {
                "type": "VTG",
                "cog": _float(fields[1]),
                "sog": _float(fields[5]),
            }
        if kind == "HDT":
            return {
                "type": "HDT",
                "heading": _float(fields[1]),
            }
        if kind == "ROT":
            # Status V means the rate is not to be trusted.
            return {
                "type": "ROT",
                "rot_deg_min": (_float(fields[1]) if fields[2] == "A"
                                else None),
            }
        if kind == "GST":
            # One horizontal figure: the larger of the two axis errors.
            errors = [e for e in (_float(fields[6]), _float(fields[7]))
                      if e is not None]
            return {
                "type": "GST",
                "time": fields[1],
                "accuracy_m": max(errors) if errors else None,
            }
        if kind == "ZDA":
            return {
                "type": "ZDA",
                "utc": datetime.datetime.strptime(
                    "{}{}{}{}".format(fields[4], fields[3], fields[2],
                                      fields[1][:6]),
                    "%Y%m%d%H%M%S").replace(tzinfo=datetime.timezone.utc),
            }
    except (IndexError, ValueError):
        return None
    return None


def fix_time(rmc):
    """The UTC datetime of a parsed RMC, for judging how old a fix is."""
    try:
        return datetime.datetime.strptime(
            rmc["date"] + rmc["time"][:6], "%d%m%y%H%M%S").replace(
                tzinfo=datetime.timezone.utc)
    except (KeyError, ValueError):
        return None
