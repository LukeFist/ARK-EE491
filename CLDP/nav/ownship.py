#!/usr/bin/env python3
"""
Own ship - what the GNSS feed says about us, and what that makes of the traffic.

Two jobs. First, keep our own state: position and motion from the GNSS
sentences, and who we are from the !AIVDO our transceiver sends. Second,
turn a list of contacts into range, bearing, CPA and TCPA against our own
motion - the part that makes this CLDP rather than a
sentence relay.

Everything here comes off the bus as sentences, never out of a device
driver's internals. That boundary is what lets the real M9N and B921
replace the mock devices without this file noticing.

Nothing here transmits. Our !AIVDO is the transceiver's to send.
"""

import dataclasses
import math
import time

from CLDP.nav.geo import NM_M, bearing_deg, distance_m
from CLDP.nav.receiver import Target
from CLDP.nmea import ais, gnss
from CLDP.nmea.sentence import is_valid

# Below this, a vessel with no course is taken to be stopped rather than
# going somewhere unknown, so a CPA can still be worked against it.
STOPPED_KN = 0.5

# A heading older than this is no longer a heading. NAV makes the $HCHDT from
# the ESP32 IMU (INTERFACES.md L10); when they stop, heading goes back to None
# instead of holding a bearing the rover may have turned away from. The send
# rate is still open (Q5), so this allows for a slow one.
HEADING_STALE_S = 5.0


@dataclasses.dataclass
class OwnShipConfig:
    """Who we are on the air, until the transceiver says otherwise.

    PLACEHOLDERS - every value here must be replaced before any real
    transmission. An MMSI is issued by the flag state's licensing authority
    and a call sign with it; transmitting under an invented one is an
    offence, and a lie to every vessel in range. 367 is a United States MID
    and the rest is a number nobody has been issued. The dimensions are
    guesses at a capsule. Vendor, model and serial are what a Class B unit
    reports about itself in type 24 part B and belong to the real hardware.

    This program never transmits these. They label the readout until the
    first !AIVDO arrives, and the mock transceiver sends them as its own.
    """
    mmsi: int = 367123450
    name: str = "ARK CAPSULE"
    callsign: str = "WDE1234"
    # Nothing in the ship type table fits an uncrewed capsule. 90 says so
    # rather than pretending to be a pleasure craft.
    ship_type: int = 90
    to_bow: int = 2
    to_stern: int = 3
    to_port: int = 1
    to_starboard: int = 1
    vendor_id: str = "ARK"
    unit_model: int = 1
    serial: int = 1
    channel: str = "A"


@dataclasses.dataclass
class Contact:
    """One target as seen from own ship. None where nothing can be said."""
    vessel: Target
    range_nm: float
    bearing: float              # true, from own ship to the target
    relative: float             # from the bow, clockwise; None without heading
    cpa_nm: float
    tcpa_min: float             # negative once the closest point is behind us

    @property
    def name(self):
        return self.vessel.name

    @property
    def mmsi(self):
        return self.vessel.mmsi


def _velocity(sog, cog):
    """Knots and degrees -> (east, north) knots, or None if it is unknowable."""
    if sog is None:
        return None
    if cog is None:
        return (0.0, 0.0) if sog < STOPPED_KN else None
    return sog * math.sin(math.radians(cog)), sog * math.cos(math.radians(cog))


def cpa_tcpa(range_nm, bearing, own_sog, own_cog, target_sog, target_cog):
    """Closest point of approach in miles, and minutes until it.

    Straight-line relative motion in a flat frame, which is what an ARPA
    does: the relative velocity is the target's minus ours, and the closest
    point is where the relative track passes nearest the origin. A negative
    TCPA means the closest point is already behind us and the range is
    opening. Both come back None if either vessel's motion is unknown; if
    the relative motion is nil the bearing is steady, the range is not
    changing, and there is no time to report.
    """
    own = _velocity(own_sog, own_cog)
    target = _velocity(target_sog, target_cog)
    if own is None or target is None:
        return None, None
    rx = range_nm * math.sin(math.radians(bearing))
    ry = range_nm * math.cos(math.radians(bearing))
    vx, vy = target[0] - own[0], target[1] - own[1]
    v2 = vx * vx + vy * vy
    if v2 < 1e-9:
        return range_nm, None
    hours = -(rx * vx + ry * vy) / v2
    return math.hypot(rx + vx * hours, ry + vy * hours), hours * 60.0


class OwnShip:
    """Our own state off the bus, and our view of the traffic."""

    def __init__(self, config=None):
        # A copy, because a real transponder's reports can overwrite it.
        self.config = dataclasses.replace(config or OwnShipConfig())
        self.identity_heard = False

        # -- what the receiver last told us --
        self.lat = None
        self.lon = None
        self.sog = None
        self.cog = None
        self.heading = None
        self.heading_at = None      # our clock when the last $HCHDT arrived
        self.rot_deg_min = None     # rate of turn, $TIROT; starboard positive
        self.rot_at = None
        self.valid = False
        self.quality = 0
        self.hdop = None
        self.accuracy_m = None
        self.accuracy_source = None  # "GST" measured, or "HDOP" estimated
        self.gst_at = None
        # The receiver's UTC ($GPZDA) minus our clock. Large means the Pi's
        # clock is off, and every age worked from it is off by as much.
        self.clock_offset_s = None
        self.altitude = None
        self.fix_at = None          # our clock when the last RMC arrived
        self.fix_time = None        # the receiver's UTC for that fix
        self.sentences = 0

    # -- input --

    def consume(self, sentence, now=None):
        """Take one sentence off the bus. Returns False for anything not GNSS.

        Position is kept from the last sentence that had one, even when the
        fix has gone void, so that a plotter can show where we were; valid
        says whether it can be trusted as where we are.
        """
        if sentence.strip()[3:6] == "VDO":
            return self._own_report(sentence)
        d = gnss.parse(sentence)
        if d is None:
            return False
        now = time.time() if now is None else now
        kind = d["type"]
        if kind == "RMC":
            self.valid = d["valid"]
            if d["lat"] is not None:
                self.lat, self.lon = d["lat"], d["lon"]
            self.sog, self.cog = d["sog"], d["cog"]
            self.fix_at = now
            self.fix_time = gnss.fix_time(d)
        elif kind == "GGA":
            self.quality = d["quality"]
            self.hdop = d["hdop"]
            # HDOP is only a guess at metres; a recent GST is the receiver's
            # own figure and wins.
            if self.gst_at is None or now - self.gst_at > gnss.STALE_S:
                self.accuracy_m = gnss.accuracy_from_hdop(d["hdop"])
                self.accuracy_source = (None if d["hdop"] is None
                                        else "HDOP")
            self.altitude = d["altitude"]
            if d["lat"] is not None:
                self.lat, self.lon = d["lat"], d["lon"]
        elif kind == "VTG":
            # RMC already carried these; VTG matters for a receiver that
            # sends it without RMC.
            if d["sog"] is not None:
                self.sog = d["sog"]
            if d["cog"] is not None:
                self.cog = d["cog"]
        elif kind == "HDT":
            self.heading = d["heading"]
            self.heading_at = now
        elif kind == "ROT":
            self.rot_deg_min = d["rot_deg_min"]
            self.rot_at = now
        elif kind == "GST":
            if d["accuracy_m"] is not None:
                self.accuracy_m = d["accuracy_m"]
                self.accuracy_source = "GST"
                self.gst_at = now
        elif kind == "ZDA":
            self.clock_offset_s = d["utc"].timestamp() - now
        self.sentences += 1
        return True

    def _own_report(self, sentence):
        """Who we are, from a real transponder's !AIVDO.

        Once the transceiver is on the bus, the MMSI, name and call sign it
        was programmed with are the truth and the placeholders in
        OwnShipConfig are not. Position still comes from GNSS: a type 18
        arrives every thirty seconds at best, far too slow to steer by.
        """
        line = sentence.strip()
        if not is_valid(line) or line.split(",")[1] != "1":
            return False             # Class B reports are all one sentence
        try:
            bits = ais.reassemble([line])
            kind = int(bits[0:6], 2)
            if kind == 18:
                d = ais.decode_type18(bits)
            elif kind == 24:
                d = ais.decode_type24(bits)
            else:
                return False
        except (ValueError, IndexError):
            return False
        c = self.config
        c.mmsi = d["mmsi"]
        if d.get("shipname"):
            c.name = d["shipname"]
        if d.get("callsign"):
            c.callsign = d["callsign"]
        for key in ("ship_type", "to_bow", "to_stern", "to_port",
                    "to_starboard"):
            if key in d:
                setattr(c, key, d[key])
        self.identity_heard = True
        return True

    def expire(self, now):
        """Void the fix once the receiver has gone quiet.

        A real receiver that loses lock says so with a V. One whose cable
        has been pulled says nothing at all, and without this the last
        position would stay 'valid' forever and go out on our transponder.
        """
        age = self.age(now)
        if age is not None and age > gnss.STALE_S:
            self.valid = False
        if (self.heading_at is not None
                and now - self.heading_at > HEADING_STALE_S):
            self.heading = None
            self.heading_at = None
        if self.rot_at is not None and now - self.rot_at > HEADING_STALE_S:
            self.rot_deg_min = None
            self.rot_at = None

    def heading_age(self, now=None):
        """Seconds since the last $HCHDT, or None while there is no heading."""
        if self.heading_at is None:
            return None
        return (time.time() if now is None else now) - self.heading_at

    def has_fix(self):
        return self.valid and self.lat is not None

    def age(self, now=None):
        """Seconds since the last position sentence, or None before the first."""
        if self.fix_at is None:
            return None
        return (time.time() if now is None else now) - self.fix_at

    # -- output --

    def picture(self, contacts):
        """Every contact as range, bearing, CPA and TCPA, nearest first.

        Empty without a fix: there is nothing to measure from. Relative
        bearing is from the bow when the compass has one, from the course
        made good otherwise, and None when neither is known.
        """
        if not self.has_fix():
            return []
        bow = self.heading if self.heading is not None else self.cog
        out = []
        for v in contacts:
            if v.lat is None or v.lon is None:
                continue
            rng = distance_m(self.lat, self.lon, v.lat, v.lon) / NM_M
            brg = bearing_deg(self.lat, self.lon, v.lat, v.lon)
            cpa, tcpa = cpa_tcpa(rng, brg, self.sog, self.cog, v.sog, v.cog)
            out.append(Contact(
                vessel=v, range_nm=rng, bearing=brg,
                relative=None if bow is None else (brg - bow) % 360.0,
                cpa_nm=cpa, tcpa_min=tcpa))
        out.sort(key=lambda c: c.range_nm)
        return out
