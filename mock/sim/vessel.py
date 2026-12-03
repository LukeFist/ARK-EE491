#!/usr/bin/env python3
"""
A vessel with an identity that persists and a state that moves.

The map subsystem draws a track by seeing the same MMSI turn up at a new
position, report after report. A one-shot random parameter set cannot give
it that, so a Vessel keeps its static block fixed from spawn to despawn and
integrates only the dynamic block forward.

random_static() and random_kinematics() are the two halves of what used to
be one random_params(). The realism rules are unchanged - navigation status
drives ship type, ship type drives hull size, hull size drives draught, and
heading sits a few degrees off course - they just live with the thing they
describe. random_params() itself remains as a test fixture: its unrealistic
mode feeds the encoders values no real ship would send, which is exactly
what a round-trip test wants and exactly what a user never should.
"""

import dataclasses
import math
import random

from CLDP.nav.geo import advance
from CLDP.nmea.ais import (
    NAV_STATUS, SHIP_TYPE, FIX_TYPE, RADIO_CS, STATIC_INTERVAL_S,
    encode_rot, generate_type1, generate_type5, generate_type18,
    generate_type24, reporting_interval, class_b_interval)
from mock.sim.profiles import (
    MID_POOL, NAME_FIRST, NAME_SECOND, PORTS, TYPE_PROFILE, imo_number,
    random_callsign)

# How far the bow may wander off the course made good. Wind and current push
# a real ship a few degrees off her track; much more than this and the
# heading would read as a different course altogether.
HEADING_DRIFT_DEG = 8.0

# Below this a vessel is not making way, and heading stops following course:
# a ship at anchor points wherever the tide leaves her.
MAKING_WAY_KN = 0.5


# ------------------------------------------------------------ randomization --

def random_kinematics(rng=random):
    """What a random vessel is doing, with every field agreeing with the rest.

    Navigation status comes first because everything else follows from it:
    a moored vessel is not doing 18 knots or turning, a fishing vessel is
    slow and wandering, and heading stays close to course for anything under
    way. Position is left worldwide here; a scene places the vessel itself.
    """
    k = {}
    k["nav_status"] = rng.choices(
        [0, 1, 5, 7, 8, 3], weights=[60, 12, 12, 8, 5, 3])[0]
    if k["nav_status"] in (1, 5):          # anchored or moored
        k["sog"] = round(rng.uniform(0, 0.4), 1)
        k["rot_deg_min"] = 0.0
    elif k["nav_status"] == 7:             # fishing, slow and wandering
        k["sog"] = round(rng.uniform(1.0, 5.0), 1)
        k["rot_deg_min"] = round(rng.uniform(-20, 20), 1)
    else:
        k["sog"] = round(rng.uniform(4.0, 22.0), 1)
        k["rot_deg_min"] = round(
            rng.choice([0.0, 0.0, rng.uniform(-30, 30)]), 1)
    k["cog"] = round(rng.uniform(0, 359.9), 1)
    # Heading drifts a little off course from wind and current.
    k["heading"] = int(round(k["cog"] + rng.uniform(-8, 8))) % 360
    k["maneuver"] = rng.choice([0, 1, 1, 2])
    k["lat"] = round(rng.uniform(-60, 60), 5)
    k["lon"] = round(rng.uniform(-180, 180), 5)
    # A ship under way that is turning is altering course, not circling, so
    # the turn is given an end. A fishing vessel really does wander; hers has
    # none, which is what leaving the key out means to Vessel.
    if k["nav_status"] != 7:
        k["turn_remaining_deg"] = (rng.uniform(15, 90) if k["rot_deg_min"]
                                   else 0.0)
    return k


def random_identity(rng=random):
    """Who a random vessel is: the registry fields, realistic or not."""
    return {
        "mmsi": rng.choice(MID_POOL) * 1000000 + rng.randint(0, 999999),
        "imo": imo_number(rng),
        "callsign": random_callsign(rng),
        "shipname": "{} {}".format(rng.choice(NAME_FIRST),
                                   rng.choice(NAME_SECOND)),
        "destination": rng.choice(PORTS),
    }


def random_static(rng=random, nav_status=0):
    """A registry entry for a random vessel, sized for what it is doing.

    Ship type follows the navigation status, hull dimensions follow the type
    through TYPE_PROFILE, and draught follows hull length - so a tug does not
    come out 300 metres long and a tanker does not draw half a metre.
    """
    s = random_identity(rng)

    # Ship type follows what the vessel is doing, then size follows type.
    if nav_status == 7:
        s["ship_type"] = 30
    elif nav_status == 8:
        s["ship_type"] = 36
    else:
        s["ship_type"] = rng.choices(
            [70, 80, 60, 52, 37, 90], weights=[35, 25, 12, 10, 10, 8])[0]
    lo_len, hi_len, lo_beam, hi_beam = TYPE_PROFILE[s["ship_type"]]
    length = rng.randint(lo_len, hi_len)
    beam = rng.randint(lo_beam, min(hi_beam, 126))
    # The reported position is the GPS antenna, usually aft of midships.
    s["to_bow"] = int(length * rng.uniform(0.55, 0.8))
    s["to_stern"] = length - s["to_bow"]
    s["to_port"] = beam // 2
    s["to_starboard"] = beam - s["to_port"]
    s["draught"] = round(min(25.5, length * rng.uniform(0.04, 0.07)), 1)
    s["fix_type"] = rng.choices([1, 3, 15, 6], weights=[60, 20, 15, 5])[0]
    s["eta_month"] = rng.randint(1, 12)
    s["eta_day"] = rng.randint(1, 28)
    s["eta_hour"] = rng.randint(0, 23)
    s["eta_minute"] = rng.randint(0, 59)
    return s


def random_unit(rng=random):
    """What the transponder itself adds to every report, whatever the ship."""
    return {
        "channel": rng.choice("AB"),
        "pos_accuracy": rng.choice([0, 0, 0, 1]),
        "raim": rng.choice([0, 0, 0, 1]),
        "radio": rng.randint(0, 524287),
        "dte": 0,
    }


def random_params(realistic=True, near=None, rng=random):
    """Build a random but self-consistent parameter set for both messages.

    In realistic mode the fields agree with each other: a moored vessel is not
    doing 18 knots, heading stays close to course, hull size matches ship type,
    and draught matches hull size. Purely random values still encode correctly,
    they just describe a physically silly ship - which makes that mode a test
    fixture for the encoders, not something a user is offered.
    """
    p = random_unit(rng)
    p["timestamp"] = rng.randint(0, 59)

    if realistic:
        k = random_kinematics(rng)
        p.update(random_static(rng, nav_status=k["nav_status"]))
        p.update(k)
    else:
        p.update(random_identity(rng))
        p["nav_status"] = rng.choice(list(NAV_STATUS))
        p["sog"] = round(rng.uniform(0, 102.2), 1)
        p["cog"] = round(rng.uniform(0, 359.9), 1)
        p["heading"] = rng.randint(0, 359)
        p["rot_deg_min"] = round(rng.uniform(-120, 120), 1)
        p["maneuver"] = rng.randint(0, 2)
        p["lat"] = round(rng.uniform(-90, 90), 5)
        p["lon"] = round(rng.uniform(-180, 180), 5)
        p["ship_type"] = rng.choice(list(SHIP_TYPE))
        p["to_bow"] = rng.randint(0, 511)
        p["to_stern"] = rng.randint(0, 511)
        p["to_port"] = rng.randint(0, 63)
        p["to_starboard"] = rng.randint(0, 63)
        p["draught"] = round(rng.uniform(0, 25.5), 1)
        p["fix_type"] = rng.choice(list(FIX_TYPE))
        p["eta_month"] = rng.randint(0, 12)
        p["eta_day"] = rng.randint(0, 31)
        p["eta_hour"] = rng.randint(0, 24)
        p["eta_minute"] = rng.randint(0, 60)

    if near is not None:
        # Jitter around a supplied position instead of teleporting worldwide.
        base_lat, base_lon = near
        p["lat"] = round(max(-90, min(90, base_lat + rng.uniform(-.2, .2))), 5)
        p["lon"] = round((base_lon + rng.uniform(-.2, .2) + 180) % 360 - 180, 5)

    p["rot_field"] = encode_rot(p["rot_deg_min"])
    return p


# ------------------------------------------------------------------ vessel --

@dataclasses.dataclass
class Vessel:
    """One target: a registry entry, a moving state, and a transponder clock."""

    # -- static block, assigned once at spawn and never changed ---------------
    mmsi: int
    name: str = ""
    callsign: str = ""
    imo: int = None
    ship_type: int = 90
    to_bow: int = 0
    to_stern: int = 0
    to_port: int = 0
    to_starboard: int = 0
    draught: float = None
    destination: str = ""
    eta_month: int = 0
    eta_day: int = 0
    eta_hour: int = 24
    eta_minute: int = 60
    fix_type: int = 1
    transponder_class: str = "A"

    # -- dynamic block, integrated forward by step() --------------------------
    lat: float = 0.0
    lon: float = 0.0
    sog: float = 0.0
    cog: float = 0.0
    heading: int = 0
    rot_deg_min: float = 0.0
    nav_status: int = 15
    maneuver: int = 0
    # Degrees still to go in the current alteration of course. None means
    # the turn has no end - the wandering of a fishing vessel.
    turn_remaining_deg: float = None

    # -- what the unit adds to every report, whatever the ship ----------------
    channel: str = "A"
    pos_accuracy: int = 0
    raim: int = 0
    radio: int = 0
    vendor_id: str = ""
    unit_model: int = 0
    serial: int = 0

    # -- scheduling, in whatever clock the scene ticks in ---------------------
    # Zero means due at the first tick, so a freshly added vessel is on the
    # bus at once rather than up to six minutes later.
    next_position_at: float = 0.0
    next_static_at: float = 0.0

    rng: object = dataclasses.field(default=random, repr=False, compare=False)

    # -- construction --

    @classmethod
    def from_params(cls, p, transponder_class="A", rng=random):
        """A vessel out of an encoder parameter dict, however it was built.

        This is how the form on the Advanced tab and the random fixture both
        become targets. Keys the encoders need but a vessel does not - the
        UTC second, the raw ROT field - are simply not picked up.
        """
        names = {f.name for f in dataclasses.fields(cls)}
        fields = {k: v for k, v in p.items() if k in names}
        fields["name"] = p.get("shipname", "")
        return cls(transponder_class=transponder_class, rng=rng, **fields)

    @classmethod
    def random(cls, rng=random, transponder_class="A"):
        """A random but self-consistent vessel, drawn from the given generator."""
        return cls.from_params(random_params(rng=rng),
                               transponder_class=transponder_class, rng=rng)

    # -- motion --

    def step(self, dt):
        """Integrate the state forward by dt seconds.

        Order matters. The turn rate changes the course first, then the ship
        moves along the new course, then the heading settles a few degrees
        off it. Moving before turning would trace a polygon with corners
        rather than a curve.
        """
        if dt <= 0 or self.sog is None or self.cog is None:
            return

        rot = self.rot_deg_min or 0.0
        if rot:
            turn = rot * dt / 60.0
            if self.turn_remaining_deg is not None:
                # An alteration is a finite thing: once the new course is
                # reached the wheel goes amidships.
                if abs(turn) >= self.turn_remaining_deg:
                    turn = math.copysign(self.turn_remaining_deg, turn)
                    self.turn_remaining_deg = 0.0
                    self.rot_deg_min = 0.0
                else:
                    self.turn_remaining_deg -= abs(turn)
            self.cog = round((self.cog + turn) % 360.0, 1)

        self.lat, self.lon = advance(self.lat, self.lon, self.sog, self.cog, dt)

        if self.heading is not None and self.sog >= MAKING_WAY_KN:
            # A bounded random walk around the course: the bow is pushed off
            # the track and brought back, never allowed far enough away to
            # read as a course of its own.
            off = (self.heading - self.cog + 180.0) % 360.0 - 180.0
            off += self.rng.uniform(-1.0, 1.0) * min(dt, 60.0) / 10.0
            off = max(-HEADING_DRIFT_DEG, min(HEADING_DRIFT_DEG, off))
            self.heading = int(round(self.cog + off)) % 360

    def begin_turn(self, rot_deg_min, degrees):
        """Start altering course by so many degrees at the given rate."""
        self.rot_deg_min = rot_deg_min
        self.turn_remaining_deg = abs(degrees)

    # -- transmission --

    def params(self, now):
        """The encoder parameter dict for this vessel as it stands at now.

        The UTC second is read off the clock rather than stored: it belongs
        to the transmission, not to the ship.
        """
        skip = {"name", "rng", "transponder_class", "turn_remaining_deg",
                "next_position_at", "next_static_at"}
        p = {f.name: getattr(self, f.name)
             for f in dataclasses.fields(self) if f.name not in skip}
        p["shipname"] = self.name
        p["rot_field"] = encode_rot(self.rot_deg_min)
        p["timestamp"] = int(now) % 60
        p["dte"] = 0
        if self.transponder_class == "B":
            # A CS unit holds no slot map; its radio status is a fixed pattern.
            p["radio"] = RADIO_CS
        return p

    def position_interval(self):
        """Seconds between position reports, on the schedule of this class."""
        if self.transponder_class == "B":
            return class_b_interval(self.sog)
        return reporting_interval(self.sog or 0.0, self.nav_status,
                                  self.rot_deg_min or 0.0)

    def position_sentences(self, now, msg_id=0, talker="AIVDM"):
        """The position report of this class: type 1 or type 18."""
        p = self.params(now)
        if self.transponder_class == "B":
            return 18, generate_type18(p, msg_id, talker)
        return 1, generate_type1(p, msg_id, talker)

    def static_sentences(self, now, msg_id=0, talker="AIVDM"):
        """The static report of this class: type 5, or type 24 parts A and B."""
        p = self.params(now)
        if self.transponder_class == "B":
            return 24, generate_type24(p, msg_id, talker)
        return 5, generate_type5(p, msg_id, talker)

    def due(self, now, msg_id=0, talker="AIVDM"):
        """Whatever this transponder has sent by now, as (type, sentence) pairs.

        Static and position reports run on independent clocks, the way they
        do in a real unit, so the two never fall into lockstep with each
        other or with any other vessel in the scene.
        """
        out = []
        if now >= self.next_static_at:
            kind, lines = self.static_sentences(now, msg_id, talker)
            out += [(kind, line) for line in lines]
            self.next_static_at = now + STATIC_INTERVAL_S
        if now >= self.next_position_at:
            kind, lines = self.position_sentences(now, msg_id, talker)
            out += [(kind, line) for line in lines]
            self.next_position_at = now + self.position_interval()
        return out


# -------------------------------------------------------------- one vessel --

def build_stream(params, duration_s=360.0):
    """The sentence traffic one vessel emits over a span of time.

    Position reports go out on the schedule its speed demands, the static
    report every six minutes, and the vessel moves in between - which is
    what makes consecutive positions differ instead of repeating. Returns
    (seconds, message type, sentence) triples from a clock starting at zero.
    """
    vessel = Vessel.from_params(params)
    events, t, msg_id = [], 0.0, 0
    while t <= duration_s:
        if t >= vessel.next_static_at:
            msg_id = (msg_id + 1) % 10
        for kind, line in vessel.due(t, msg_id):
            events.append((t, kind, line))
        # Jump straight to whichever report is next rather than ticking
        # through the silence in between.
        following = min(vessel.next_position_at, vessel.next_static_at)
        vessel.step(following - t)
        t = following
    return events
