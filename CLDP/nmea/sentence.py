#!/usr/bin/env python3
"""
NMEA 0183 sentence mechanics - checksum, framing, validation.

Every family on the bus shares one envelope: a leading '!' or '$', a body of
comma-separated fields, then '*' and two hex digits of checksum. AIS (!AIVDM,
!AIVDO) and GNSS ($GPRMC and the rest) differ only in what goes in the body,
so the envelope lives here once and nothing else re-implements it.
"""


def checksum(body):
    """NMEA 0183 checksum: XOR of every character between the leader and '*'."""
    total = 0
    for ch in body:
        total ^= ord(ch)
    return "{:02X}".format(total)


def frame(body, leader="!"):
    """Body -> complete sentence, leader in front and checksum behind.

    AIS uses the '!' encapsulation leader; everything a GNSS receiver says
    takes '$'. The checksum covers the body only, never the leader.
    """
    return "{}{}*{}".format(leader, body, checksum(body))


def is_valid(sentence):
    """True when a sentence is well framed and its checksum matches its body.

    Surrounding whitespace is tolerated because the bus and a log file both
    hand these back with a line ending still attached.
    """
    line = sentence.strip()
    if len(line) < 4 or line[0] not in "!$" or line[-3] != "*":
        return False
    return checksum(line[1:-3]) == line[-2:].upper()
