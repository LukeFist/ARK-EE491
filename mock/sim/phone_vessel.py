#!/usr/bin/env python3
"""
MOCK ONLY - the phone as another vessel in the scene.

With the M9N as own ship, the phone can be carried around as a second boat:
a Class B target whose position, speed, course and heading are whatever the
phone last reported. It transmits on the same schedule as any other Class B
unit, so the receiver, the table and CPA see it as ordinary traffic.

Until the phone has a fix it stays where it was put and says nothing new.

The phone page can also change what the vessel says about itself (edit()),
and PhonePanel is what that page shows: what this vessel last sent, and
what the rover's own stream says about the rover.

Simulate mode is for standing still and being a moving ship anyway: the
vessel leaves the phone where simulate was switched on and sails the given
course and speed from there, so the position, speed and course it reports
agree with each other. Switching it off puts the vessel back on the phone.
"""

import collections
import dataclasses
import math
import threading
import time

from CLDP.nav.geo import bearing_deg, distance_m
from CLDP.nav.link import L4Link
from CLDP.nmea.ais import SIXBIT_ASCII
from mock.sim.vessel import Vessel

PHONE_MMSI = 338000777
PHONE_NAME = "PHONE"
REPORT_S = 5.0

# What the page may change, and the limits AIS puts on each.
NAME_MAX = 20
CALLSIGN_MAX = 7
INT_LIMITS = {"mmsi": (100000000, 999999999), "ship_type": (0, 99),
              "to_bow": (0, 511), "to_stern": (0, 511),
              "to_port": (0, 63), "to_starboard": (0, 63)}
REPORT_LIMITS_S = (2.0, 600.0)
SOG_MAX_KN = 102.2
STATIC_FIELDS = ("mmsi", "name", "callsign", "ship_type", "to_bow",
                 "to_stern", "to_port", "to_starboard")


def _text(value, limit):
    """value as AIS six-bit text, or an error string in a tuple."""
    if not isinstance(value, str):
        return None, "must be text"
    text = value.strip().upper()
    if len(text) > limit:
        return None, "at most {} characters".format(limit)
    bad = sorted({ch for ch in text if ch == "@" or ch not in SIXBIT_ASCII})
    if bad:
        return None, "AIS cannot send: " + " ".join(bad)
    return text, None


def _number(value, low, high, whole=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None, "must be a number"
    if whole and value != int(value):
        return None, "must be a whole number"
    if not low <= value <= high:
        return None, "must be {} to {}".format(low, high)
    return (int(value) if whole else float(value)), None


@dataclasses.dataclass(eq=False)
class PhoneVessel(Vessel):
    """A Vessel that is moved by the phone instead of by step()."""

    phone: object = dataclasses.field(default=None, repr=False)
    report_s: float = REPORT_S
    paused: bool = False            # say nothing: a target that drops out
    simulate: bool = False          # sail sim_sog / sim_cog, not the phone
    sim_sog: float = 5.0
    sim_cog: float = 90.0
    sim_heading: int = None         # None: the bow follows the course

    def __post_init__(self):
        self.last_sent = []         # the newest position and static reports
        self.last_sent_at = None
        self.sent = 0
        self._sim_at = None         # unrounded position while simulating
        self._lock = threading.RLock()

    @classmethod
    def following(cls, phone, mmsi=PHONE_MMSI, name=PHONE_NAME):
        v = cls(mmsi=mmsi, name=name, callsign="PHONE", ship_type=37,
                to_bow=2, to_stern=2, to_port=1, to_starboard=1,
                transponder_class="B", vendor_id="ARK", nav_status=15,
                phone=phone)
        v.step(0.0)                      # start where the phone is, if known
        return v

    def position_interval(self):
        """Faster than a real Class B (3 min below 2 kn), so a phone carried
        at walking pace visibly moves in the demo."""
        return self.report_s

    def step(self, dt):
        with self._lock:
            if self.simulate:
                self._sail(max(dt, 0.0))
                return
            self._sim_at = None
            fix = self.phone.latest() if self.phone is not None else None
            if fix is None:
                return
            self.lat, self.lon = fix["lat"], fix["lon"]
            self.sog = fix["sog_best"]
            self.cog = fix["cog_best"]
            heading = fix["heading_best"]
            self.heading = (None if heading is None
                            else int(round(heading)) % 360)

    def _sail(self, dt):
        """Simulate mode: on from where the vessel was, lock held.

        Not Vessel.step(): that rounds each step to a metre, which is
        nothing to a ship and everything to a few knots stepped twenty
        times a second. The unrounded position is kept here instead.
        """
        if self._sim_at is None:
            self._sim_at = (self.lat, self.lon)
        lat, lon = self._sim_at
        nm = self.sim_sog * dt / 3600.0
        course = math.radians(self.sim_cog)
        lat += (nm / 60.0) * math.cos(course)
        lon += (nm / 60.0) * math.sin(course) / max(
            math.cos(math.radians(lat)), 1e-6)
        self._sim_at = (lat, lon)
        self.lat, self.lon = lat, lon
        self.sog, self.cog = self.sim_sog, self.sim_cog
        self.heading = (int(round(self.sim_cog)) % 360
                        if self.sim_heading is None else self.sim_heading)

    def due(self, now, msg_id=0, talker="AIVDM"):
        with self._lock:
            if self.paused:
                return []
            out = super().due(now, msg_id, talker)
            if out:
                # Keep one of each kind: a position report must not push
                # the static one off the page for six minutes.
                kinds = {kind for kind, _line in out}
                self.last_sent = ([pair for pair in self.last_sent
                                   if pair[0] not in kinds] + out)
                self.last_sent.sort(key=lambda pair: pair[0])
                self.last_sent_at = now
                self.sent += len(out)
            return out

    # -- the phone page --

    def edit(self, changes):
        """Apply changes from the page: {field: value}. All or nothing.

        Returns {field: why not}; empty means every change was taken. A
        change of identity goes out at once instead of waiting for the six
        minute static report, and any change brings the next position
        report forward so the page shows its effect.
        """
        if not isinstance(changes, dict):
            return {"": "expected an object of fields"}
        good, bad = {}, {}
        for key, value in changes.items():
            if key == "name":
                new, why = _text(value, NAME_MAX)
            elif key == "callsign":
                new, why = _text(value, CALLSIGN_MAX)
            elif key in INT_LIMITS:
                new, why = _number(value, *INT_LIMITS[key], whole=True)
            elif key == "report_s":
                new, why = _number(value, *REPORT_LIMITS_S)
            elif key in ("paused", "simulate"):
                new, why = ((value, None) if isinstance(value, bool)
                            else (None, "must be true or false"))
            elif key == "sim_sog":
                new, why = _number(value, 0.0, SOG_MAX_KN)
            elif key == "sim_cog":
                new, why = _number(value, 0.0, 359.9)
            elif key == "sim_heading":
                new, why = ((None, None) if value is None
                            else _number(value, 0, 359, whole=True))
            else:
                new, why = None, "not a field the page can change"
            if why:
                bad[key] = why
            else:
                good[key] = new
        if good.get("simulate") and (self.phone is None
                                     or self.phone.latest() is None):
            bad["simulate"] = "needs a phone fix to sail from"
        if bad:
            return bad
        with self._lock:
            for key, value in good.items():
                setattr(self, key, value)
            if any(key in STATIC_FIELDS for key in good):
                self.next_static_at = 0.0
            self.next_position_at = 0.0
        return {}

    def describe(self, now=None):
        """Everything the page shows about this vessel, as a plain dict."""
        now = time.time() if now is None else now
        with self._lock:
            fix = self.phone.latest() if self.phone is not None else None
            return {
                "mmsi": self.mmsi, "name": self.name,
                "callsign": self.callsign, "class": self.transponder_class,
                "ship_type": self.ship_type,
                "to_bow": self.to_bow, "to_stern": self.to_stern,
                "to_port": self.to_port, "to_starboard": self.to_starboard,
                "has_fix": fix is not None,
                "lat": self.lat, "lon": self.lon,
                "sog_kn": self.sog, "cog_deg": self.cog,
                "heading_deg": self.heading,
                "report_s": self.report_s, "paused": self.paused,
                "simulate": self.simulate, "sim_sog": self.sim_sog,
                "sim_cog": self.sim_cog, "sim_heading": self.sim_heading,
                "sent": self.sent,
                "sent_age_s": (None if self.last_sent_at is None
                               else max(0.0, now - self.last_sent_at)),
                "raw": [line for _kind, line in self.last_sent],
            }


# ---------------------------------------------------------- rover listener --

class RoverLink(L4Link):
    """The rover's stream, as navigation hears it, plus the newest raw
    sentence of each kind that says who and where the rover is."""

    KEEP = ("RMC", "HDT")

    def __init__(self, port, host=""):
        super().__init__(port, host)
        # The newest position report, and the two halves of the newest
        # static one: kept apart, or positions every few seconds would
        # push the identity off the page.
        self._position = None
        self._static = collections.deque(maxlen=2)
        self._last = {}

    def feed(self, line, now=None):
        super().feed(line, now)
        with self._lock:
            if line.startswith("!AIVDO"):
                # The payload's first character is the message type:
                # H is 24 (static), anything else here is a position.
                payload = (line.split(",") + [""] * 6)[5]
                if payload.startswith("H"):
                    self._static.append(line)
                else:
                    self._position = line
            elif line.startswith("$") and line[3:6] in self.KEEP:
                self._last[line[3:6]] = line

    def raw(self):
        with self._lock:
            return (([self._position] if self._position else [])
                    + list(self._static)
                    + [self._last[k] for k in self.KEEP if k in self._last])


class PhonePanel:
    """What the phone page shows and may change: the phone's vessel, and
    the rover as its own stream describes it. link may be None."""

    def __init__(self, vessel, link=None):
        self.vessel = vessel
        self.link = link

    def state(self, now=None):
        now = time.time() if now is None else now
        vessel = self.vessel.describe(now)
        return {"vessel": vessel, "rover": self._rover(vessel, now)}

    def edit(self, changes):
        return self.vessel.edit(changes)

    def _rover(self, vessel, now):
        if self.link is None:
            return None
        snap = self.link.snapshot(now)
        own = snap["own"]
        rover = {
            "heard": self.link.heard,
            "link_age_s": snap["link_age_s"],
            "mmsi": own["mmsi"], "name": own["name"],
            "identity_heard": own["identity_heard"],
            "has_fix": own["has_fix"],
            "lat": own["lat"], "lon": own["lon"],
            "sog_kn": own["sog_kn"], "cog_deg": own["cog_deg"],
            "heading_deg": own["heading_deg"],
            "fix_age_s": own["fix_age_s"],
            "accuracy_m": own["accuracy_m"],
            "range_m": None, "bearing_deg": None,
            "raw": self.link.raw(),
        }
        if own["has_fix"] and vessel["has_fix"]:
            rover["range_m"] = distance_m(
                vessel["lat"], vessel["lon"], own["lat"], own["lon"])
            rover["bearing_deg"] = bearing_deg(
                vessel["lat"], vessel["lon"], own["lat"], own["lon"])
        return rover
