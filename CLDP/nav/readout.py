#!/usr/bin/env python3
"""
The nav picture as text, for the operator.

Coordinates are in degrees and decimal minutes - the marine convention, and
what NMEA carries natively, so nothing is lost translating. The whole block
renders to a plain string so that the GUI and the headless console show
the same thing, and an unavailable value shows as --- and never as a
sentinel number: a stopped ship is not doing 102.3 knots.
"""

from CLDP.nmea.ais import NAV_STATUS, SHIP_TYPE

NA = "---"

FIX_QUALITY = {
    0: "none",
    1: "GPS",
    2: "DGPS",
    3: "PPS",
    4: "RTK",
    5: "RTK float",
    6: "estimated",
    7: "manual",
    8: "simulated",
}

COLUMNS = ("NAME", "MMSI", "TYPE", "RNG", "BRG", "REL", "SOG", "CPA", "TCPA")
_ROW = "  {:<16} {:<9}  {:<9} {:>7} {:>5} {:>4} {:>5} {:>7} {:>5}"


def dmm(value, is_lat):
    """Degrees -> 'dd° mm.mmm' N', the way it is read off a chart."""
    if value is None:
        return NA
    hemi = ("N" if value >= 0 else "S") if is_lat else ("E" if value >= 0 else "W")
    value = abs(value)
    degrees = int(value)
    minutes = (value - degrees) * 60.0
    if round(minutes, 3) >= 60.0:
        degrees, minutes = degrees + 1, 0.0
    return "{:0{}d}° {:06.3f}' {}".format(degrees, 2 if is_lat else 3,
                                              minutes, hemi)


def _num(value, spec, suffix=""):
    return NA if value is None else format(value, spec) + suffix


def age_text(age):
    """Seconds since something was heard, as words.

    Clamped at zero because a paused loop or a clock that stepped backwards
    would otherwise report a fix arriving in the future, which reads as a
    fault in the receiver rather than in the clock.
    """
    if age is None:
        return NA
    return "{:.0f} s ago".format(max(0.0, age))


def _fix_line(own, now=None, speed_source=None):
    if own.fix_at is None:
        return "Fix   none yet"
    if own.has_fix():
        parts = [FIX_QUALITY.get(own.quality, "?")]
    else:
        parts = ["void" + (", last " + FIX_QUALITY.get(own.quality, "?")
                           if own.lat is not None else "")]
    if own.accuracy_m is not None:
        # GST can give accuracy while the GGA that carries HDOP is missing
        # or blank, so HDOP is shown only when there is one.
        parts.append("±{:.0f} m".format(own.accuracy_m) + (
            "" if own.hdop is None else " (HDOP {:.1f})".format(own.hdop)))
    age = own.age(now)
    if age is not None:
        parts.append(age_text(age))
    if speed_source:
        parts.append("speed from " + speed_source)
    return "Fix   " + ", ".join(parts)


def own_block(own, now=None, speed_source=None):
    """The OWN SHIP lines: who, where, how fast, which way, how sure."""
    c = own.config
    return "\n".join([
        "OWN SHIP   {}   MMSI {}   Class B".format(c.name, c.mmsi),
        "  {}   {}".format(dmm(own.lat if own.has_fix() else None, True),
                           dmm(own.lon if own.has_fix() else None, False)),
        "  SOG {:>5} kn      COG  {:>6}T      HDG  {:>4}T".format(
            _num(own.sog, ".1f"), _num(own.cog, "05.1f", "°"),
            _num(own.heading, "03.0f", "°")),
        "  " + _fix_line(own, now, speed_source),
    ])


def contact_cells(c):
    """One contact as the nine strings of a table row, --- where unknown.

    Shared with the GUI's table so the two never disagree on a format.
    """
    return ((c.name or NA)[:16],
            str(c.mmsi),
            SHIP_TYPE.get(c.vessel.ship_type, "?")[:9],
            _num(c.range_nm, "5.1f", "nm"),
            _num(c.bearing, "03.0f", "°"),
            _num(c.relative, "03.0f"),
            _num(c.vessel.sog, "5.1f"),
            _num(c.cpa_nm, "5.1f", "nm"),
            _num(c.tcpa_min, "4.0f", "m"))


def contacts_block(contacts, radius_nm=None, heard=None):
    """The CONTACTS table, nearest first.

    heard is how many targets the receiver holds; it differs from the table
    length only when there is no own position to range them from.
    """
    count = len(contacts) if heard is None else heard
    title = "CONTACTS - {}".format(count)
    if radius_nm is not None:
        title += " within {:.1f} nm".format(radius_nm)
    if heard and not contacts:
        title += ", no own position to range them from"
    lines = [title]
    if contacts:
        lines.append(_ROW.format(*COLUMNS))
        lines += [_ROW.format(*contact_cells(c)) for c in contacts]
    return "\n".join(lines)


def render(own, contacts, radius_nm=None, now=None, speed_source=None,
           heard=None):
    """The whole picture, own ship above the traffic, as one string."""
    return own_block(own, now, speed_source) + "\n\n" + contacts_block(
        contacts, radius_nm, heard)


# ---------------------------------------------------------- one contact --

def _field(label, value):
    return "  {:<13} {}".format(label, value)


def _cpa_phrase(contact):
    """Closest point of approach in words, or --- when it cannot be worked."""
    if contact.cpa_nm is None:
        return NA
    text = "{:.1f} nm".format(contact.cpa_nm)
    if contact.tcpa_min is None:
        return text + ", bearing steady"
    if contact.tcpa_min >= 0:
        return text + " in {:.0f} min".format(contact.tcpa_min)
    return text + ", passed {:.0f} min ago".format(-contact.tcpa_min)


def target_block(contact, now=None, raw=True):
    """One decoded contact in full, with the sentences behind it.

    Every value here came out of the decoder, so this doubles as a check on
    the encoder: if a field reads wrong, it went onto the wire wrong. The
    raw sentences are appended so the two can be compared without leaving
    the screen.
    """
    t = contact.vessel
    lines = ["{}   MMSI {}   Class {}".format(
        t.name or NA, t.mmsi, t.transponder_class or "?")]

    lines.append(_field("Type", "{} ({})".format(
        SHIP_TYPE.get(t.ship_type, "Unknown"), t.ship_type)
        if t.ship_type is not None else NA))
    lines.append(_field("Call sign", "{}      IMO {}".format(
        t.callsign or NA, t.imo if t.imo is not None else NA)))

    hull = NA
    if t.length_m is not None:
        hull = "{} m x {} m".format(t.length_m, t.beam_m)
    lines.append(_field("Hull", "{}   draught {}".format(
        hull, "{:.1f} m".format(t.draught) if t.draught is not None else NA)))
    lines.append(_field("Destination", t.destination or NA))

    # A Class B unit reports neither of these, so for one they are absent
    # rather than zero - which is the point of showing them at all.
    lines.append(_field("Nav status", NAV_STATUS.get(t.nav_status, NA)
                        if t.nav_status is not None else NA))
    lines.append(_field("Rate of turn", "{:.1f} deg/min".format(t.rot_deg_min)
                        if t.rot_deg_min is not None else NA))

    lines.append(_field("Position", "{}   {}".format(
        dmm(t.lat, True), dmm(t.lon, False))))
    lines.append(_field("Motion", "SOG {} kn   COG {}T   HDG {}T".format(
        _num(t.sog, ".1f"), _num(t.cog, "05.1f", "°"),
        _num(t.heading, "03.0f", "°"))))
    lines.append(_field("Accuracy", "within 10 m" if t.pos_accuracy
                        else "worse than 10 m, or not stated"))
    lines.append(_field("Relative",
                        "range {:.1f} nm   bearing {:03.0f}°   CPA {}".format(
                            contact.range_nm, contact.bearing,
                            _cpa_phrase(contact))))

    lines.append(_field("Heard", "{} position, {} static, last {}".format(
        t.position_reports, t.static_reports, age_text(t.age(now)))))

    if raw:
        lines += ["", "  RAW"]
        lines += ["  " + line for line in t.raw()] or ["  " + NA]
    return "\n".join(lines)
