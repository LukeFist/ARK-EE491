#!/usr/bin/env python3
"""
L4: own ship and AIS traffic for navigation, in one import.

Navigation runs this in its own process. It listens to the NMEA stream CLDP
puts on UDP 10110, keeps own ship and the decoded traffic with CLDP's own
classes, and hands back a plain snapshot whenever asked:

    from CLDP.nav.link import L4Link
    link = L4Link().start()          # binds UDP 10110; stop() when done
    s = link.snapshot()
    s["own"]["lat"], s["own"]["heading_deg"], s["own"]["fix_age_s"] ...
    for t in s["targets"]: t["mmsi"], t["range_nm"], t["cpa_nm"] ...

Every field is in INTERFACES.md (L4), and the names are red lines in NAV's
RED_LINES.md: change one only after telling navigation. Units are in the
names. Unknown is None, never 0. Ages are seconds on this machine's clock;
the *_utc fields are ISO 8601 strings.

Nothing is sent back. CLDP takes no commands.

Only one program on a machine can listen on a UDP port, so this and
examples/nav_consume.py cannot both run on the rover at once.
"""

import datetime
import socket
import threading
import time

from CLDP.nav.ownship import OwnShip
from CLDP.nav.receiver import AISReceiver
from CLDP.nmea.bus import DEFAULT_PORT

READ_TIMEOUT_S = 0.5


def _utc(seconds):
    """Our clock as ISO 8601 UTC, or None."""
    if seconds is None:
        return None
    return datetime.datetime.fromtimestamp(
        seconds, datetime.timezone.utc).isoformat(timespec="milliseconds")


class L4Link:
    """Listen to the CLDP stream in the background; snapshot() on demand."""

    def __init__(self, port=DEFAULT_PORT, host=""):
        self.port = port
        self.host = host
        self.own = OwnShip()
        self.receiver = AISReceiver()
        self.heard = 0              # sentences taken
        self.last_heard_at = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._sock = None
        self._thread = None

    # -- lifecycle --

    def start(self):
        """Bind the port and start listening. Raises OSError if the port is
        taken, usually by another listener left running."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((self.host, self.port))
        sock.settimeout(READ_TIMEOUT_S)
        self.port = sock.getsockname()[1]    # the real one, if 0 was asked
        self._sock = sock
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(READ_TIMEOUT_S * 4)
            self._thread = None
        if self._sock is not None:
            self._sock.close()
            self._sock = None

    def __enter__(self):
        return self.start()

    def __exit__(self, *_exc):
        self.stop()

    def _run(self):
        while not self._stop.is_set():
            try:
                data, _peer = self._sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break                # closed under us by stop()
            now = time.time()
            for line in data.decode("ascii", "replace").splitlines():
                if line.strip():
                    self.feed(line.strip(), now)

    # -- input --

    def feed(self, line, now=None):
        """Take one sentence. The listener calls this; so can a test, or a
        program with the stream from somewhere else."""
        now = time.time() if now is None else now
        with self._lock:
            self.own.consume(line, now)
            self.receiver.consume(line, now)
            self.heard += 1
            self.last_heard_at = now

    # -- output --

    def snapshot(self, now=None):
        """Own ship and traffic as plain dicts, aged to now."""
        now = time.time() if now is None else now
        with self._lock:
            own = self.own
            own.expire(now)
            targets = self.receiver.targets(now)
            seen = {c.mmsi: c for c in own.picture(targets)}
            return {
                "time_utc": _utc(now),
                "link_age_s": (None if self.last_heard_at is None
                               else now - self.last_heard_at),
                "own": self._own(own, now),
                "targets": sorted(
                    (self._target(t, seen.get(t.mmsi), now) for t in targets),
                    key=lambda t: (t["range_nm"] is None, t["range_nm"] or 0)),
            }

    @staticmethod
    def _own(own, now):
        c = own.config
        return {
            "has_fix": own.has_fix(),
            "lat": own.lat,
            "lon": own.lon,
            "fix_age_s": own.age(now),
            "fix_utc": (None if own.fix_time is None
                        else own.fix_time.isoformat()),
            "sog_kn": own.sog,
            "cog_deg": own.cog,
            "heading_deg": own.heading,
            "heading_age_s": own.heading_age(now),
            "heading_utc": _utc(own.heading_at),
            "rot_deg_min": own.rot_deg_min,
            "accuracy_m": own.accuracy_m,
            "accuracy_source": own.accuracy_source,
            "clock_offset_s": own.clock_offset_s,
            "mmsi": c.mmsi,
            "name": c.name,
            "identity_heard": own.identity_heard,
        }

    def _target(self, t, contact, now):
        return {
            "mmsi": t.mmsi,
            "name": t.name or None,
            "class": t.transponder_class,
            "lat": t.lat,
            "lon": t.lon,
            "sog_kn": t.sog,
            "cog_deg": t.cog,
            "heading_deg": t.heading,
            "age_s": t.age(now),
            "stale": self.receiver.stale(t, now),
            "range_nm": None if contact is None else contact.range_nm,
            "bearing_deg": None if contact is None else contact.bearing,
            "relative_deg": None if contact is None else contact.relative,
            "cpa_nm": None if contact is None else contact.cpa_nm,
            "tcpa_min": None if contact is None else contact.tcpa_min,
        }
