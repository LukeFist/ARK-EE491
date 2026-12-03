"""Position and heading from CLDP (L4): GPS lat/lon and the Pixhawk compass.

CLDP decodes the GPS and the compass and Navigation reads them through Luke's
`L4Link(port=10110).snapshot()` (red lines 4 to 6). Navigation never talks to
the GPS or the Pixhawk itself.

    L4Source(link).read(now, base)   one reading per tick, on the helm's clock

`base` is the pose the helm already has (gyro odometry on the rover, the sim
otherwise). The compass arrives about twice a second, so between readings the
heading is carried forward by the turn the base has made since: the compass
says where the bow points, the gyro says how fast it is turning. Position is
the GPS fix as it comes; at rover speed it moves well under its own error
between fixes.

FakeL4 stands in for CLDP on the Mac: it reads the sim's true pose and adds
GPS and compass error, in Luke's snapshot format, so the helm can be tried
end to end with no rover and no Pixhawk. Its numbers are made up, not measured.
"""

import math
import random
import sys
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

from arknav.colregs import target_from_l4
from arknav.guidance import wrap180

KNOT = 1852.0 / 3600.0      # m/s
L4_PORT = 10110
HISTORY_S = 3.0             # how far back the base heading is kept for compass samples
HEADING_BLEND = 0.3         # each compass sample moves the correction this far toward it

# Where Luke's CLDP folder (the one holding nav/link.py) may be on the rover.
CLDP_CANDIDATES = ["~/ARK-491/CLDP", "~/ARK/CLDP", "~/CLDP", "/home/luke/ARK-491/CLDP",
                   "/home/luke/ARK/CLDP", "/srv/ark/ARK-491/CLDP", "/srv/ark/cldp/CLDP"]


def _get(obj, key):
    """Field from Luke's snapshot, dict or object; None when absent (red line 4: unknown is None)."""
    if obj is None:
        return None
    if isinstance(obj, dict):
        return obj.get(key)
    return getattr(obj, key, None)


@dataclass
class Reading:
    """What CLDP says this tick, already on the helm's clock."""
    has_fix: bool = False
    lat: float = None
    lon: float = None
    accuracy_m: float = None
    fix_t: float = None          # when the fix was taken; None means never
    heading_true: float = None   # compass carried forward by the base turn; None means never
    compass_true: float = None   # the last compass value as CLDP gave it
    heading_t: float = None      # when the last compass value was taken
    sog: float = None            # m/s
    cog_true: float = None
    rot_deg_min: float = None    # rate of turn as CLDP gives it, starboard positive
    fix_age_s: float = None
    heading_age_s: float = None
    targets: list = field(default_factory=list)   # colregs.Target for every AIS vessel with a position (red line 8)

    @property
    def t(self):
        """When the older of position and heading was measured; -inf if either never was."""
        if self.fix_t is None or self.heading_t is None:
            return -math.inf
        return min(self.fix_t, self.heading_t)


class L4Source:
    def __init__(self, link, name="cldp"):
        self.link = link
        self.name = name
        self.last = Reading()
        self.offset = None              # degrees: compass minus base heading
        self.last_compass = None        # (value, sample time) of the last compass sample used
        self.base_history = deque()     # (now, base heading degrees true)
        self.error = None

    def reset(self):
        """The base heading was reset: the correction has to be learned again."""
        self.offset = None
        self.last_compass = None
        self.base_history.clear()

    def _base_at(self, t):
        for when, heading in reversed(self.base_history):
            if when <= t:
                return heading
        return self.base_history[0][1] if self.base_history else None

    def read(self, now, base_heading_true):
        """Poll CLDP once. base_heading_true is the helm's own heading now (gyro or sim)."""
        self.base_history.append((now, base_heading_true))
        while self.base_history and self.base_history[0][0] < now - HISTORY_S:
            self.base_history.popleft()
        try:
            snap = self.link.snapshot()
            self.error = None
        except Exception as e:          # a broken link reads as no fix, never as a crash
            self.error = f"{type(e).__name__}: {e}"
            snap = None
        own = _get(snap, "own")
        r = Reading()
        lat, lon = _get(own, "lat"), _get(own, "lon")
        r.has_fix = bool(_get(own, "has_fix")) and lat is not None and lon is not None
        r.accuracy_m = _get(own, "accuracy_m")
        r.fix_age_s = _get(own, "fix_age_s")
        r.heading_age_s = _get(own, "heading_age_s")
        sog_kn = _get(own, "sog_kn")
        r.sog = None if sog_kn is None else sog_kn * KNOT
        r.cog_true = _get(own, "cog_deg")
        r.rot_deg_min = _get(own, "rot_deg_min")
        r.targets = [t for t in (target_from_l4(x) for x in (_get(snap, "targets") or [])) if t is not None]
        if r.has_fix:
            r.lat, r.lon = float(lat), float(lon)
            r.fix_t = now - (r.fix_age_s or 0.0)
        else:
            # Keep the last position for the map; it is stale, so nothing steers by it.
            r.lat, r.lon, r.fix_t = self.last.lat, self.last.lon, self.last.fix_t
        compass = _get(own, "heading_deg")
        if compass is not None:
            r.compass_true = float(compass) % 360.0
            r.heading_t = now - (r.heading_age_s or 0.0)
            sample = (round(r.compass_true, 3), round(r.heading_t, 1))
            if sample != self.last_compass:
                self.last_compass = sample
                base_then = self._base_at(r.heading_t)
                if base_then is not None:
                    target = wrap180(r.compass_true - base_then)
                    self.offset = target if self.offset is None else \
                        wrap180(self.offset + HEADING_BLEND * wrap180(target - self.offset))
        else:
            r.heading_t = self.last.heading_t   # the last compass time keeps ageing into stale
        if self.offset is not None and r.heading_t is not None:
            r.heading_true = (base_heading_true + self.offset) % 360.0
        self.last = r
        return r

    def snapshot(self, now):
        r = self.last
        return {
            "source": self.name,
            "has_fix": r.has_fix,
            "lat": r.lat, "lon": r.lon,
            "accuracy_m": r.accuracy_m,
            "fix_age_s": None if r.fix_t is None else now - r.fix_t,
            "compass_true": r.compass_true,
            "heading_true": r.heading_true,
            "heading_age_s": None if r.heading_t is None else now - r.heading_t,
            "sog_m_s": r.sog,
            "cog_true": r.cog_true,
            "rot_deg_min": r.rot_deg_min,
            "targets": len(r.targets),
            "error": self.error,
        }


def find_cldp(path=None):
    """The CLDP folder holding nav/link.py: the one given, or the first candidate that has it."""
    for p in ([path] if path else CLDP_CANDIDATES):
        d = Path(p).expanduser()
        if (d / "nav" / "link.py").exists():
            return d
    return None


def open_cldp(path=None, port=L4_PORT):
    """Luke's L4Link on this port (red line 4). Raises SystemExit with what to do if it is not found."""
    d = find_cldp(path)
    if d is None:
        where = path or ", ".join(CLDP_CANDIDATES)
        raise SystemExit(f"no CLDP nav/link.py in {where}; pass --cldp <folder holding nav/link.py>")
    for p in (str(d.parent), str(d)):
        if p not in sys.path:
            sys.path.insert(0, p)
    try:
        from CLDP.nav.link import L4Link
    except ImportError:
        from nav.link import L4Link
    link = L4Link(port=port)
    if hasattr(link, "start"):
        link.start()
    return link


class FakeL4:
    """CLDP's L4 as the Mac imagines it: the sim's true pose plus GPS and compass error.

    truth() returns (lat, lon, heading_true, speed m/s), optionally with the rate of
    turn (degrees a minute, starboard positive) as a fifth value. GPS error wanders
    slowly like a real receiver's rather than jumping every fix. Every number
    is made up for dry runs; none is measured.
    """

    def __init__(self, truth, clock=time.monotonic, fix_hz=1.0, heading_hz=2.0, sigma_m=1.5,
                 tau_s=30.0, accuracy_m=2.5, heading_sigma_deg=2.0, seed=None):
        self.truth, self.clock = truth, clock
        self.fix_every, self.heading_every = 1.0 / fix_hz, 1.0 / heading_hz
        self.sigma_m, self.tau_s, self.accuracy_m = sigma_m, tau_s, accuracy_m
        self.heading_sigma = heading_sigma_deg
        self.rng = random.Random(seed)
        self.err = [0.0, 0.0]           # metres east, north
        self.err_t = None
        self.fix = None                 # (t, lat, lon, sog_kn, cog)
        self.heading = None             # (t, degrees true)
        self.gps_on = True              # off: as if the GPS were unplugged
        self.compass_on = True
        self.vessels = []               # made up AIS traffic: (mmsi, name, lat, lon, sog_kn, cog, t0)

    def add_vessel(self, lat, lon, sog_kn, cog_deg, name=None):
        """A made up AIS vessel that holds course and speed from now."""
        mmsi = 990000001 + len(self.vessels)
        self.vessels.append((mmsi, name, lat, lon, sog_kn, cog_deg % 360.0, self.clock()))
        return mmsi

    def add_encounter(self, kind, lat, lon, course, own_speed, speed=0.5, t_s=60.0):
        """A vessel set to meet us t_s from now if we hold course at own_speed (m/s).
        kind: head_on, crossing_starboard, crossing_port, overtaking (it overtakes us), stationary."""
        meet = _move(lat, lon, course, own_speed * t_s)
        cog = {"head_on": course + 180.0, "crossing_starboard": course - 90.0,
               "crossing_port": course + 90.0, "overtaking": course, "stationary": course}[kind]
        if kind == "overtaking":
            speed = max(speed, 2.0 * own_speed)
        if kind == "stationary":
            speed = 0.0
        start = _move(*meet, cog + 180.0, speed * t_s)
        return self.add_vessel(*start, speed / KNOT, cog, name=kind.replace("_", " "))

    def _targets(self, now):
        out = []
        for mmsi, name, lat, lon, sog_kn, cog, t0 in self.vessels:
            la, lo = _move(lat, lon, cog, sog_kn * KNOT * (now - t0))
            out.append({"mmsi": mmsi, "name": name, "lat": la, "lon": lo, "sog_kn": sog_kn, "cog_deg": cog,
                        "heading_deg": cog, "age_s": 0.0, "stale": False, "range_nm": None,
                        "bearing_deg": None, "cpa_nm": None, "tcpa_min": None})
        return out

    def _wander(self, now):
        if self.err_t is None:
            self.err = [self.rng.gauss(0, self.sigma_m) for _ in range(2)]
        else:
            a = math.exp(-(now - self.err_t) / self.tau_s)
            s = self.sigma_m * math.sqrt(1 - a * a)
            self.err = [a * e + self.rng.gauss(0, s) for e in self.err]
        self.err_t = now

    def snapshot(self):
        now = self.clock()
        truth = self.truth()
        lat, lon, heading, speed = truth[:4]
        rot = truth[4] if len(truth) > 4 else None    # rate of turn, deg/min starboard positive, when the sim has it
        if self.gps_on and (self.fix is None or now - self.fix[0] >= self.fix_every):
            self._wander(now)
            dlat = self.err[1] / (1852.0 * 60.0)
            dlon = self.err[0] / (1852.0 * 60.0 * max(math.cos(math.radians(lat)), 1e-6))
            self.fix = (now, lat + dlat, lon + dlon, speed / KNOT, heading)
        if self.compass_on and (self.heading is None or now - self.heading[0] >= self.heading_every):
            self.heading = (now, (heading + self.rng.gauss(0, self.heading_sigma)) % 360.0)
        own = {"has_fix": False, "lat": None, "lon": None, "sog_kn": None, "cog_deg": None,
               "accuracy_m": None, "fix_age_s": None, "heading_deg": None, "heading_age_s": None,
               "rot_deg_min": None, "fix_utc": None}
        if self.fix is not None:
            age = now - self.fix[0]
            if age <= 15.0:                     # red line 5: fix void after 15 s
                own.update(has_fix=True, lat=self.fix[1], lon=self.fix[2], sog_kn=self.fix[3],
                           cog_deg=self.fix[4], accuracy_m=self.accuracy_m)
            own["fix_age_s"] = age
        if self.heading is not None and now - self.heading[0] <= 5.0:   # red line 5: 5 s
            own.update(heading_deg=self.heading[1], heading_age_s=now - self.heading[0], rot_deg_min=rot)
        return {"own": own, "targets": self._targets(now)}


def _move(lat, lon, course_deg, metres):
    """The point metres along course_deg true from (lat, lon), flat."""
    c = math.radians(course_deg)
    dlat = metres * math.cos(c) / (1852.0 * 60.0)
    dlon = metres * math.sin(c) / (1852.0 * 60.0 * max(math.cos(math.radians(lat)), 1e-9))
    return lat + dlat, lon + dlon
