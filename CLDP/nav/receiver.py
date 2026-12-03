#!/usr/bin/env python3
"""
An AIS receiver - sentences in, tracked targets out.

This is the other half of the subsystem, and deliberately knows nothing
about the simulation that produced the sentences. It takes !AIVDM lines
exactly as they appear on the bus, decodes them, and merges them into one
record per MMSI. That is the same job the map subsystem has to do, so
building it here means our own display is driven by the decoder rather
than by the simulation's internal state: if the encoder is wrong, the
table is wrong, and somebody notices.

Two things make this more than a decode call.

**Merging.** A vessel's identity and its position arrive in different
messages, minutes apart. Type 1 or 18 says where it is; type 5 or 24 says
what it is. Neither is useful alone, so they are folded into one Target
keyed by MMSI, each message updating only the fields it actually carries.

**Ageing.** Nothing on the air says a target has gone. A ship that sails
over the horizon simply stops being heard, so a receiver has to decide for
itself when to stop believing an old position. A contact goes stale after
a minute of silence and is dropped after six - by which point anything
still in range would have sent its static report.

!AIVDO is skipped. That is our own transponder, and a real unit does not
hear itself; own ship's state comes from the GNSS feed in ownship.py.
"""

import dataclasses
import time

from CLDP.nmea.ais import (
    decode_rot, decode_type1, decode_type5, decode_type18, decode_type24,
    reassemble)
from CLDP.nmea.sentence import is_valid

# Silent for this long and the position is no longer trustworthy enough to
# show as current. The target stays visible, marked, because knowing that
# something was there a minute ago still matters.
STALE_AFTER_S = 60.0

# Silent for this long and it is gone. Six minutes is the static report
# interval, so anything still in range would have said something by now.
DROP_AFTER_S = 360.0

# A fragment that never gets its other half is abandoned after this. Without
# it a lost datagram would pin half a message in memory for the whole run.
FRAGMENT_TIMEOUT_S = 30.0

# Which static slot a message fills. Type 5 carries the whole record at
# once; type 24 splits it, so its two parts are kept apart and the raw
# view shows both rather than whichever arrived last.
_STATIC_SLOT = {5: 0, 24: 1}


@dataclasses.dataclass
class Target:
    """One vessel as heard, assembled from every message it has sent.

    The attribute names match Vessel deliberately, so that anything which
    can range and sort a simulated vessel can range and sort a decoded one
    without knowing the difference.
    """

    mmsi: int

    # -- from a position report, types 1 and 18 --
    lat: float = None
    lon: float = None
    sog: float = None
    cog: float = None
    heading: int = None
    nav_status: int = None          # Class A only; Class B reports none
    rot_deg_min: float = None       # likewise
    pos_accuracy: int = None
    raim: int = None
    timestamp: int = None

    # -- from a static report, types 5 and 24 --
    name: str = ""
    callsign: str = ""
    ship_type: int = None
    imo: int = None
    draught: float = None
    destination: str = ""
    to_bow: int = None
    to_stern: int = None
    to_port: int = None
    to_starboard: int = None

    # -- how it was heard --
    transponder_class: str = None   # "A" or "B", from which messages arrived
    first_heard: float = None
    last_position_at: float = None
    last_static_at: float = None
    position_reports: int = 0
    static_reports: int = 0

    # The sentences behind the state above, kept so the display can show
    # what came off the wire next to what was made of it. Static is keyed
    # by slot so a type 24 keeps both of its parts.
    raw_position: list = dataclasses.field(default_factory=list)
    raw_static: dict = dataclasses.field(default_factory=dict)

    @property
    def last_heard(self):
        """The more recent of the two clocks - any message counts as alive."""
        stamps = [t for t in (self.last_position_at, self.last_static_at)
                  if t is not None]
        return max(stamps) if stamps else None

    def age(self, now=None):
        """Seconds since anything was heard from this vessel."""
        heard = self.last_heard
        if heard is None:
            return None
        return (time.time() if now is None else now) - heard

    def is_stale(self, now=None, after=STALE_AFTER_S):
        age = self.age(now)
        return age is not None and age > after

    @property
    def length_m(self):
        """Overall length, or None until the dimensions have been heard."""
        if self.to_bow is None or self.to_stern is None:
            return None
        return self.to_bow + self.to_stern

    @property
    def beam_m(self):
        if self.to_port is None or self.to_starboard is None:
            return None
        return self.to_port + self.to_starboard

    @property
    def has_position(self):
        return self.lat is not None and self.lon is not None

    @property
    def has_identity(self):
        """True once a static report has named it. Position alone does not."""
        return bool(self.name) or self.ship_type is not None

    def raw(self):
        """Every sentence behind the current state, static first."""
        lines = []
        for slot in sorted(self.raw_static):
            lines += self.raw_static[slot]
        return lines + list(self.raw_position)


class AISReceiver:
    """Decodes !AIVDM traffic into Targets and ages them out."""

    def __init__(self, stale_after_s=STALE_AFTER_S,
                 drop_after_s=DROP_AFTER_S):
        self.stale_after_s = stale_after_s
        self.drop_after_s = drop_after_s
        self.decoded = 0
        self.ignored = 0            # not AIS, or our own !AIVDO
        self.bad = 0                # failed the checksum, or would not decode
        self.dropped = 0            # aged out for going quiet
        self._targets = {}
        self._fragments = {}        # (channel, message id) -> partial message

    # -- input --

    def consume(self, sentence, now=None):
        """Take one line off the bus. True if it updated a target.

        Anything that is not a well-formed !AIVDM is counted and ignored:
        the bus is multiplexed, so most of what arrives here is GNSS and is
        simply not this function's business.
        """
        now = time.time() if now is None else now
        line = sentence.strip()
        # Any talker: a transponder says AI, but a base station says BS
        # and some receivers say AB, and the payload is the same.
        if not (line.startswith("!") and line[3:6] == "VDM"):
            self.ignored += 1
            return False
        if not is_valid(line):
            self.bad += 1
            return False

        try:
            assembled = self._assemble(line, now)
            if assembled is None:
                return False       # a fragment, waiting for the rest
            bits, lines = assembled
            return self._apply(bits, lines, now)
        except (ValueError, IndexError, KeyError):
            self.bad += 1
            return False

    def _assemble(self, line, now):
        """Fragment buffering -> (bits, sentences), or None if incomplete.

        A type 5 arrives as two sentences sharing a sequential message ID.
        They are held per channel and ID until the set is complete, because
        two vessels sending long messages at once would otherwise
        interleave into nonsense.
        """
        fields = line.split(",")
        total, index = int(fields[1]), int(fields[2])
        if total == 1:
            return reassemble([line]), [line]

        key = (fields[4], fields[3])
        self._expire_fragments(now)
        held = self._fragments.setdefault(key, {"at": now, "parts": {}})
        held["at"] = now
        held["parts"][index] = line
        if len(held["parts"]) < total:
            return None
        lines = [held["parts"][i] for i in sorted(held["parts"])]
        del self._fragments[key]
        return reassemble(lines), lines

    def _expire_fragments(self, now):
        for key, held in list(self._fragments.items()):
            if now - held["at"] > FRAGMENT_TIMEOUT_S:
                del self._fragments[key]
                self.bad += 1

    def _apply(self, bits, lines, now):
        """Decode one complete message and fold it into its target."""
        kind = int(bits[0:6], 2)
        if kind in (1, 2, 3):
            return self._position(decode_type1(bits), "A", lines, now)
        if kind == 18:
            return self._position(decode_type18(bits), "B", lines, now)
        if kind == 5:
            return self._static(decode_type5(bits), "A", 5, lines, now)
        if kind == 24:
            return self._static(decode_type24(bits), "B", 24, lines, now)
        self.ignored += 1
        return False

    def _target(self, mmsi, now):
        target = self._targets.get(mmsi)
        if target is None:
            target = Target(mmsi=mmsi, first_heard=now)
            self._targets[mmsi] = target
        return target

    def _position(self, d, klass, lines, now):
        t = self._target(d["mmsi"], now)
        t.transponder_class = klass
        t.lat, t.lon = d["lat"], d["lon"]
        t.sog, t.cog = d["sog"], d["cog"]
        t.heading = d["heading"]
        t.pos_accuracy = d["pos_accuracy"]
        t.raim = d["raim"]
        t.timestamp = d["timestamp"]
        if "nav_status" in d:
            t.nav_status = d["nav_status"]
            t.rot_deg_min = decode_rot(d["rot_field"])
        t.last_position_at = now
        t.position_reports += 1
        t.raw_position = list(lines)
        self.decoded += 1
        return True

    def _static(self, d, klass, kind, lines, now):
        t = self._target(d["mmsi"], now)
        t.transponder_class = klass
        # Only assign what this message actually carries. Type 24 splits
        # the record across two parts, so part B must not blank the name
        # that part A supplied.
        if d.get("shipname"):
            t.name = d["shipname"]
        if d.get("callsign"):
            t.callsign = d["callsign"]
        if d.get("destination"):
            t.destination = d["destination"]
        for key in ("ship_type", "imo", "draught", "to_bow", "to_stern",
                    "to_port", "to_starboard"):
            if key in d:
                setattr(t, key, d[key])
        t.last_static_at = now
        t.static_reports += 1
        slot = _STATIC_SLOT[kind] + d.get("part", 0)
        t.raw_static[slot] = list(lines)
        self.decoded += 1
        return True

    # -- output --

    def targets(self, now=None):
        """Every target still worth believing, longest-silent ones removed."""
        now = time.time() if now is None else now
        for mmsi, target in list(self._targets.items()):
            age = target.age(now)
            if age is not None and age > self.drop_after_s:
                del self._targets[mmsi]
                self.dropped += 1
        return list(self._targets.values())

    def stale(self, target, now=None):
        return target.is_stale(now, self.stale_after_s)

    def get(self, mmsi):
        return self._targets.get(mmsi)

    def clear(self):
        self._targets.clear()
        self._fragments.clear()
