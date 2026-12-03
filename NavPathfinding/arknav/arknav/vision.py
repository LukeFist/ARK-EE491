"""Detections from Vision (L1): what the camera sees, placed on Navigation's map.

Vision sends one UDP JSON message per processed frame to port 5005, even when
it sees nothing (an empty list), so silence means Vision is down, not that the
sea is empty. INTERFACES.md L1 is the contract:

    {"timestamp": <UTC seconds, frame capture>, "frame_id": 812,
     "detections": [{"class": "capsule", "bearing_rel_deg": -12.4,
                     "range_m": 3.81, "confidence": 0.83}]}

Bearing is degrees from the bow, starboard positive. Range is metres, None
when the box touches the frame edge (bearing still good). The older shape
from capsule_live.py (object_class, distance_m, bearing_deg) is read too.

    VisionLink(port)          the UDP listener, in its own thread
    VisionSource(link).read(now, pose)   once per helm tick, on the helm's clock

Navigation turns each detection into a position with its own pose at the
moment the frame was taken (heading and position history), so a turn made
while the frame was in flight does not throw the capsule sideways. Every
detection is kept for the log; only those at or above `min_confidence` with a
range feed the capsule track. The track is the median of recent sightings.

Persistence rule (11 Nov 2026, from the 4 and 5 Nov logs): a capsule track only
forms once `track_min` different frames inside `confirm_s` have sightings within
`agree_m` of their median. On 5 Nov a real capsule met 6 frames in 2 s within
0.5 m about 1 s after it came into view; the 4 Nov false hits (4 and 8 frames
in 20 s) were too sparse to. Agreement is judged in the base frame (odometry),
which does not jump with the GPS. Once formed, the track holds through gaps
until nothing is seen for `lost_s` (hysteresis).

Obstacles (class "obstacle", Adam's cones) are placed the same way, in the base
frame, and handed to obstacles.py each tick in `obstacle_sightings`.

The capsule is not an obstacle (18 Nov 2026): on 17 Nov (run 2) the model
reported the capsule as an "obstacle" too, in 581 of 583 frames that saw it,
on the same bearing (within 4 deg) and at 0.72 of the capsule's range (the cone
fit assumes a cone's size). An obstacle detection within capsule_mask_deg of a
confident capsule detection in the same frame is logged and not used.

Capsule sightings beyond the range fit (18 Nov 2026): Vision's capsule range
fit holds to capsule_fit_m (7.8 m, 26 ft); on 17 Nov sightings came in at up to
24 m. Their bearing is good and their range is not. So they count as seeing the
capsule (the approach steers by the newest sighting's bearing) and they can form
the track, but while the track window holds any sighting inside the fit, the
track's position is the median of those alone. A track placed only from
sightings beyond the fit is marked `far`.
"""

import json
import math
import socket
import statistics
import threading
import time
from collections import deque
from dataclasses import dataclass, field

from arknav.guidance import wrap180

L1_PORT = 5005
HISTORY_S = 3.0          # pose history kept for detections still in flight


@dataclass(frozen=True)
class VisionParams:
    min_confidence: float = 0.5   # placeholder until the baseline runs (OPEN_ITEMS.md)
    silent_s: float = 1.0         # no message this long: Vision is down
    track_s: float = 3.0          # sightings this recent make the capsule track
    track_min: int = 6            # frames with agreeing sightings before the track forms
    confirm_s: float = 2.0        # ... inside this window
    agree_m: float = 0.5          # ... within this of their median (base frame)
    lost_s: float = 5.0           # no sighting this long: capsule not seen
    camera_forward_m: float = 0.0  # camera ahead of the position reference
    camera_yaw_deg: float = 0.0    # camera axis minus the bow, starboard positive
    capsule_mask_deg: float = 4.0  # an obstacle this close in bearing to a capsule in the same frame is the capsule
    capsule_fit_m: float = 7.8     # the capsule range fit holds to here; beyond, the range only places a far track


ROVER = VisionParams()


@dataclass
class Detection:
    cls: str
    bearing_rel_deg: float
    range_m: float               # None at the frame edge
    confidence: float
    t_wall: float                # frame capture, UTC seconds (time.time())
    zoom: bool = False


def parse_message(raw):
    """One UDP datagram to (t_wall, frame_id, [Detection]). Raises ValueError if it is not L1."""
    obj = json.loads(raw)
    if not isinstance(obj, dict) or not isinstance(obj.get("detections"), list):
        raise ValueError("no detections list")
    t = obj.get("timestamp")
    t = float(t) if t is not None else None
    dets = []
    for d in obj["detections"]:
        cls = d.get("class", d.get("object_class"))
        b = d.get("bearing_rel_deg", d.get("bearing_deg"))
        r = d.get("range_m", d.get("distance_m"))
        c = d.get("confidence")
        dt = d.get("timestamp", t)
        if cls is None or b is None or c is None or dt is None:
            continue
        dets.append(Detection(str(cls), float(b), None if r is None else float(r), float(c),
                              float(dt), bool(d.get("zoom", False))))
    if t is None:
        raise ValueError("no timestamp")
    return t, obj.get("frame_id"), dets


class VisionLink:
    """Listens on UDP for L1. pop() hands over everything received since the last call."""

    def __init__(self, port=L1_PORT, host="0.0.0.0"):
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, port))
        self.sock.settimeout(0.5)
        self.lock = threading.Lock()
        self.inbox = []               # (received monotonic, t_wall, frame_id, [Detection])
        self.received = 0
        self.bad = 0
        self.last_error = None
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.running:
            try:
                raw, _ = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            got = time.monotonic()
            try:
                t, fid, dets = parse_message(raw)
            except (ValueError, TypeError, AttributeError) as e:
                with self.lock:
                    self.bad += 1
                    self.last_error = f"{type(e).__name__}: {e}"
                continue
            with self.lock:
                self.received += 1
                self.inbox.append((got, t, fid, dets))

    def pop(self):
        with self.lock:
            out, self.inbox = self.inbox, []
            return out

    def close(self):
        self.running = False
        self.sock.close()


@dataclass
class Sighting:
    t: float                     # helm clock (monotonic) of the frame
    x: float                     # metres east of the map origin
    y: float                     # metres north
    range_m: float
    bearing_true: float
    confidence: float
    bx: float = None             # the same point in the base frame (odometry)
    by: float = None


OBSTACLE = "obstacle"            # Vision's class for cones and other obstacles (red line V3)


@dataclass
class Capsule:
    """The capsule track. x, y are None until enough confident sightings arrive."""
    x: float = None
    y: float = None
    n: int = 0                   # sightings in the track window
    spread_m: float = None       # median distance of those sightings from the track point
    last_t: float = None         # helm clock of the newest confident sighting
    last: Sighting = None
    best_confidence: float = None
    bx: float = None             # the track point in the base frame (odometry)
    by: float = None
    far: bool = False            # placed only from sightings beyond the range fit


@dataclass
class VisionReading:
    status: str = "never"        # never, alive, silent
    last_msg_t: float = None     # helm clock of the newest message
    frame_id: object = None
    latency_s: float = None      # frame capture to arrival, newest message
    detections: list = field(default_factory=list)   # the newest frame's, raw
    capsule: Capsule = field(default_factory=Capsule)
    frames: int = 0
    frames_with_capsule: int = 0


class VisionSource:
    def __init__(self, link, params=ROVER, wall=time.time, mono=time.monotonic):
        self.link = link
        self.params = params
        self.wall, self.mono = wall, mono
        self.poses = deque()          # (now, x, y, heading_true, bx, by, b_heading_true)
        self.sightings = deque()
        self.last = VisionReading()
        self.new = []                 # (Detection, Sighting or None, frame_id) this tick, for the log
        self.obstacle_sightings = []  # confident obstacle Sightings this tick
        self.masked = set()           # id() of this tick's obstacle detections taken to be the capsule

    def reset(self):
        """The map was reset: old sightings are in the old frame."""
        self.poses.clear()
        self.sightings.clear()
        self.last.capsule = Capsule()

    def _pose_at(self, t):
        best = None
        for p in self.poses:
            if p[0] <= t:
                best = p
            else:
                return best or p
        return best

    def _project(self, x, y, heading, d):
        pr = self.params
        brg = (heading + pr.camera_yaw_deg + d.bearing_rel_deg) % 360.0
        cx = x + pr.camera_forward_m * math.sin(math.radians(heading))
        cy = y + pr.camera_forward_m * math.cos(math.radians(heading))
        return (cx + d.range_m * math.sin(math.radians(brg)),
                cy + d.range_m * math.cos(math.radians(brg)), brg)

    def place(self, d, now):
        """A detection to a Sighting in the map (and the base frame), or None without a range or a pose."""
        if d.range_m is None:
            return None
        t = now - (self.wall() - d.t_wall) if d.t_wall else now
        p = self._pose_at(t)
        if p is None:
            return None
        _, x, y, heading, bx, by, bh = p
        sx, sy, brg = self._project(x, y, heading, d)
        sbx, sby, _ = self._project(bx, by, bh, d)
        return Sighting(t, sx, sy, d.range_m, brg, d.confidence, sbx, sby)

    def _agreeing_frames(self, now):
        """Different frames inside confirm_s whose sightings sit within agree_m of their median (base frame)."""
        pr = self.params
        recent = [s for s in self.sightings if s.t >= now - pr.confirm_s]
        if not recent:
            return 0
        mx = statistics.median(s.bx for s in recent)
        my = statistics.median(s.by for s in recent)
        return len({s.t for s in recent if math.hypot(s.bx - mx, s.by - my) <= pr.agree_m})

    def read(self, now, x, y, heading_true, base=None):
        """Once per tick with Navigation's pose now, and the base pose (bx, by, heading true)
        when it differs (under --gps). Returns the VisionReading."""
        pr = self.params
        bx, by, bh = base if base is not None else (x, y, heading_true)
        self.poses.append((now, x, y, heading_true, bx, by, bh))
        while self.poses and self.poses[0][0] < now - HISTORY_S:
            self.poses.popleft()
        r = self.last
        self.new = []
        self.obstacle_sightings = []
        self.masked = set()
        for got, t_wall, fid, dets in self.link.pop():
            r.last_msg_t, r.frame_id = got, fid
            r.latency_s = self.wall() - t_wall - (self.mono() - got)
            r.detections = dets
            r.frames += 1
            seen = False
            caps = [d.bearing_rel_deg for d in dets if d.cls == "capsule" and d.confidence >= pr.min_confidence]
            for d in dets:
                s = self.place(d, now) if d.cls in ("capsule", OBSTACLE) else None
                self.new.append((d, s, fid))
                if s is None or d.confidence < pr.min_confidence:
                    continue
                if d.cls == OBSTACLE and any(abs(wrap180(d.bearing_rel_deg - b)) <= pr.capsule_mask_deg for b in caps):
                    self.masked.add(id(d))
                    continue
                if d.cls == OBSTACLE:
                    self.obstacle_sightings.append(s)
                else:
                    self.sightings.append(s)
                    seen = True
            r.frames_with_capsule += seen
        while self.sightings and self.sightings[0].t < now - pr.track_s:
            self.sightings.popleft()
        if r.last_msg_t is None:
            r.status = "never"
        elif now - r.last_msg_t > pr.silent_s:
            r.status = "silent"
        else:
            r.status = "alive"
        c = r.capsule
        if self.sightings:
            near = [s for s in self.sightings if s.range_m <= pr.capsule_fit_m]
            use = near or list(self.sightings)
            xs = [s.x for s in use]
            ys = [s.y for s in use]
            c.n = len(self.sightings)
            c.last = self.sightings[-1]
            c.last_t = c.last.t
            c.best_confidence = max(s.confidence for s in self.sightings)
            if c.x is not None or self._agreeing_frames(now) >= pr.track_min:
                c.x, c.y = statistics.median(xs), statistics.median(ys)
                c.bx, c.by = statistics.median(s.bx for s in use), statistics.median(s.by for s in use)
                c.far = not near
                c.spread_m = statistics.median(math.hypot(s.x - c.x, s.y - c.y) for s in use)
        else:
            c.n = 0
        if c.last_t is not None and now - c.last_t > pr.lost_s:
            r.capsule = Capsule()
        return r

    def snapshot(self, now, x=None, y=None, heading_true=None):
        """For /api/state. Range and relative bearing to the track from the pose given."""
        r, c = self.last, self.last.capsule
        cap = None
        if c.last_t is not None:
            cap = {"tracked": c.x is not None, "x": c.x, "y": c.y, "n": c.n,
                   "spread_m": c.spread_m, "age_s": now - c.last_t,
                   "best_confidence": c.best_confidence,
                   "last": {"range_m": c.last.range_m, "bearing_true": c.last.bearing_true,
                            "confidence": c.last.confidence}}
            if c.x is not None and x is not None:
                dx, dy = c.x - x, c.y - y
                cap["range_m"] = math.hypot(dx, dy)
                cap["bearing_true"] = math.degrees(math.atan2(dx, dy)) % 360.0
                if heading_true is not None:
                    cap["bearing_rel_deg"] = wrap180(cap["bearing_true"] - heading_true)
        return {
            "status": r.status,
            "port": getattr(self.link, "port", None),
            "age_s": None if r.last_msg_t is None else now - r.last_msg_t,
            "latency_s": r.latency_s,
            "frame_id": r.frame_id,
            "frames": r.frames,
            "frames_with_capsule": r.frames_with_capsule,
            "min_confidence": self.params.min_confidence,
            "silent_s": self.params.silent_s,
            "detections": [{"class": d.cls, "bearing_rel_deg": d.bearing_rel_deg,
                            "range_m": d.range_m, "confidence": d.confidence, "zoom": d.zoom}
                           for d in r.detections],
            "capsule": cap,
            "bad": getattr(self.link, "bad", 0),
            "error": getattr(self.link, "last_error", None),
        }
