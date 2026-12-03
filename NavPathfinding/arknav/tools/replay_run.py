#!/usr/bin/env python3
"""Replay a recorded run as if the helm were live, for watching it again in the HMI.

    python3 tools/replay_run.py RECORDING.jsonl [--port 8935] [--speed 1.0] [--from SECONDS]
                                [--loop] [--camera camera_x.mjpeg] [--hmi] [--list]

RECORDING is either kind of recording: the rover's run_<time>.jsonl (helm.py) or
the laptop's hmi_<time>.jsonl (an HMI that records with ARK_RECORD_DIR set). With no
RECORDING, the newest run_*.jsonl or hmi_*.jsonl under ARK_RECORD_DIR and
field_logs is used.

Serves on 127.0.0.1:
    GET  /api/state    the recorded state at the replay clock (track rebuilt from x, y when absent)
    POST /api/...      {"ok": true}; each one other than a heartbeat is printed
    GET  /api/replay   position, length, recorded clock time, speed, paused
    POST /api/replay   {"seek": seconds} or {"speed": x} or {"pause": true|false}
    GET  /stream       with --camera: MJPEG of the saved camera file, in step with the clock

--list prints the moments of the recording (phase changes, latches, obstacle and
AIS actions, operator requests) with seconds from the start and the clock time.

Standard library only.
"""

import argparse
import bisect
import glob
import json
import os
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

DEFAULT_PORT = 8935
TRACK_POINTS = 600      # as helm.py
TRACK_STEP_M = 0.10     # as helm.py
BOUNDARY = "arkframe"   # as deploy/restream.py
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


# ---------------------------------------------------------------------------
# Reading a recording
# ---------------------------------------------------------------------------

class Recording:
    """States in time order with their wall times, plus the requests and button presses."""

    def __init__(self, lines, path=""):
        self.path = path
        self.header = None
        self.walls = []
        self.states = []
        self.posts = []         # {"wall", "path", "body", ...}
        self.uis = []
        self.bad_lines = 0
        for line in lines:
            line = line.strip()
            if not line:
                continue
            try:
                obj = json.loads(line)
            except ValueError:
                self.bad_lines += 1
                continue
            if not isinstance(obj, dict):
                self.bad_lines += 1
                continue
            kind = obj.get("kind")
            wall = obj.get("wall")
            if kind == "header":
                self.header = obj
            elif kind == "state" and isinstance(obj.get("state"), dict) and wall is not None:
                self.walls.append(float(wall))
                self.states.append(obj["state"])
            elif kind == "post" and wall is not None:
                self.posts.append(obj)
            elif kind == "ui" and wall is not None:
                self.uis.append(obj)
        if self.walls != sorted(self.walls):
            order = sorted(range(len(self.walls)), key=self.walls.__getitem__)
            self.walls = [self.walls[i] for i in order]
            self.states = [self.states[i] for i in order]
        self._build_track()

    @classmethod
    def load(cls, path):
        with open(path, encoding="utf-8", errors="replace") as fh:
            return cls(fh, path)

    @property
    def start(self):
        return self.walls[0] if self.walls else 0.0

    @property
    def length(self):
        return self.walls[-1] - self.walls[0] if self.walls else 0.0

    def _build_track(self):
        """Every point the helm would have kept, once, with how many there were at each state."""
        self._points = []
        self._count = []
        for st in self.states:
            x, y = st.get("x"), st.get("y")
            if isinstance(x, (int, float)) and isinstance(y, (int, float)):
                if not self._points:
                    self._points.append((x, y))
                else:
                    lx, ly = self._points[-1]
                    if ((x - lx) ** 2 + (y - ly) ** 2) ** 0.5 > TRACK_STEP_M:
                        self._points.append((x, y))
            self._count.append(len(self._points))

    def track_at(self, i):
        k = self._count[i]
        return [list(p) for p in self._points[max(0, k - TRACK_POINTS):k]]

    def index_at(self, wall):
        """The newest state at or before this wall time (the first one before the start)."""
        return max(0, bisect.bisect_right(self.walls, wall) - 1)

    def state_at_index(self, i):
        st = self.states[i]
        if "track" in st:
            return st
        out = dict(st)
        out["track"] = self.track_at(i)
        return out

    def moments(self):
        """(wall, what, detail) for each change worth finding in the footage."""
        out = []
        prev = {}
        for wall, st in zip(self.walls, self.states):
            phase = (st.get("mission") or {}).get("phase")
            latched = bool(st.get("latched"))
            reason = st.get("latch_reason")
            obst = (st.get("obstacles") or {}).get("action")
            ais = (st.get("ais") or {}).get("action")
            if not prev:
                out.append((wall, "phase", str(phase)))
            else:
                if phase != prev["phase"]:
                    out.append((wall, "phase", str(phase)))
                if latched and (not prev["latched"] or reason != prev["reason"]):
                    out.append((wall, "latched", str(reason)))
                elif prev["latched"] and not latched:
                    out.append((wall, "resumed", ""))
                if obst != prev["obst"]:
                    out.append((wall, "obstacles", str(obst)))
                if ais != prev["ais"]:
                    out.append((wall, "ais", str(ais)))
            prev = {"phase": phase, "latched": latched, "reason": reason, "obst": obst, "ais": ais}
        last_drive = None
        for p in self.posts:
            if p.get("path") == "/api/heartbeat":
                continue
            body = p.get("body")
            if p.get("path") == "/api/helm":
                # Manual drive goes out 10 times a second: listed when the values change.
                if body == last_drive and p.get("ok") is not False:
                    continue
                last_drive = body
            detail = json.dumps(body, separators=(",", ":")) if body not in (None, {}) else ""
            if p.get("ok") is False:
                detail = (detail + " failed: " + str(p.get("error") or p.get("code"))).strip()
            out.append((float(p["wall"]), "POST " + str(p.get("path")), detail))
        for u in self.uis:
            out.append((float(u["wall"]), "button", str(u.get("text"))))
        out.sort(key=lambda m: m[0])
        return out


def clock_text(wall):
    return time.strftime("%H:%M:%S", time.localtime(wall)) + ".%d" % int((wall % 1) * 10)


def length_text(seconds):
    m, s = divmod(int(round(seconds)), 60)
    return "%d min %02d s" % (m, s) if m else "%d s" % s


# ---------------------------------------------------------------------------
# The replay clock
# ---------------------------------------------------------------------------

class Clock:
    """Seconds into the recording: elapsed real time times speed, from where it was last set."""

    def __init__(self, length, start_at=0.0, speed=1.0, loop=False, now=time.monotonic):
        self.length = max(0.0, length)
        self.loop = loop
        self._now = now
        self._lock = threading.Lock()
        self._speed = speed
        self._paused = False
        self._base_pos = self._clamp(start_at)
        self._base_t = now()

    def _clamp(self, pos):
        if self.loop and self.length > 0:
            return pos % self.length if pos >= self.length or pos < 0 else pos
        return min(max(pos, 0.0), self.length)

    def position(self):
        with self._lock:
            return self.position_unlocked()

    def _rebase(self):
        self._base_pos = self.position_unlocked()
        self._base_t = self._now()

    def position_unlocked(self):
        if self._paused:
            return self._base_pos
        return self._clamp(self._base_pos + (self._now() - self._base_t) * self._speed)

    def seek(self, pos):
        with self._lock:
            self._base_pos = self._clamp(float(pos))
            self._base_t = self._now()

    def set_speed(self, speed):
        with self._lock:
            self._rebase()
            self._speed = float(speed)

    def pause(self, paused):
        with self._lock:
            self._rebase()
            self._paused = bool(paused)

    @property
    def speed(self):
        return self._speed

    @property
    def paused(self):
        return self._paused


# ---------------------------------------------------------------------------
# Saved camera file: raw JPEGs back to back, NAME.idx has "<wall> <offset> <length>" per frame
# ---------------------------------------------------------------------------

class Camera:
    def __init__(self, path):
        self.path = path
        self.walls, self.spans = [], []
        rows = []
        with open(os.path.splitext(path)[0] + ".idx", encoding="utf-8") as fh:
            for line in fh:
                parts = line.split()
                if len(parts) != 3:
                    continue
                try:
                    rows.append((float(parts[0]), int(parts[1]), int(parts[2])))
                except ValueError:
                    continue
        rows.sort()
        self.walls = [r[0] for r in rows]
        self.spans = [(r[1], r[2]) for r in rows]

    def index_at(self, wall):
        """The newest frame at or before this wall time, or None before the first."""
        i = bisect.bisect_right(self.walls, wall) - 1
        return i if i >= 0 else None

    def frame(self, fh, i):
        off, n = self.spans[i]
        fh.seek(off)
        return fh.read(n)


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------

class Replay:
    def __init__(self, rec, clock, camera=None, quiet=False):
        self.rec, self.clock, self.camera, self.quiet = rec, clock, camera, quiet
        self._cache_i, self._cache_body = None, b""
        self.last_drive = None
        self._lock = threading.Lock()

    def wall(self):
        return self.rec.start + self.clock.position()

    def state_body(self):
        if not self.rec.states:
            return b"{}"
        i = self.rec.index_at(self.wall())
        with self._lock:
            if i != self._cache_i:
                self._cache_body = json.dumps(self.rec.state_at_index(i)).encode()
                self._cache_i = i
            return self._cache_body

    def replay_info(self):
        pos = self.clock.position()
        return {"position_s": round(pos, 2), "length_s": round(self.rec.length, 2),
                "clock": clock_text(self.rec.start + pos), "speed": self.clock.speed,
                "paused": self.clock.paused, "file": self.rec.path}

    def replay_command(self, body):
        if "seek" in body:
            self.clock.seek(float(body["seek"]))
        if "speed" in body:
            self.clock.set_speed(float(body["speed"]))
        if "pause" in body:
            self.clock.pause(bool(body["pause"]))
        return dict(self.replay_info(), ok=True)


def make_handler(replay):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def _json(self, obj, code=200, raw=None):
            body = raw if raw is not None else json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/api/state":
                self._json(None, raw=replay.state_body())
            elif path == "/api/replay":
                self._json(replay.replay_info())
            elif path == "/stream" and replay.camera is not None:
                self._stream()
            else:
                self._json({"ok": False, "error": "not found"}, 404)

        def do_POST(self):
            path = self.path.split("?")[0]
            try:
                n = int(self.headers.get("Content-Length") or 0)
            except ValueError:
                n = 0
            raw = self.rfile.read(n) if n > 0 else b""
            try:
                body = json.loads(raw.decode() or "{}")
            except ValueError:
                body = {}
            if path == "/api/replay":
                try:
                    self._json(replay.replay_command(body if isinstance(body, dict) else {}))
                except (TypeError, ValueError) as exc:
                    self._json({"ok": False, "error": str(exc)}, 400)
                return
            quiet = path == "/api/heartbeat" or replay.quiet
            if path == "/api/helm":   # manual drive, 10 a second: printed when the values change
                quiet = quiet or body == replay.last_drive
                replay.last_drive = body
            if not quiet:
                print("%s  POST %s %s" % (clock_text(replay.wall()), path,
                                          json.dumps(body, separators=(",", ":"))), flush=True)
            self._json({"ok": True})

        def _stream(self):
            cam = replay.camera
            self.send_response(200)
            self.send_header("Age", "0")
            self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Pragma", "no-cache")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=" + BOUNDARY)
            self.end_headers()
            self.close_connection = True
            last, sent_at = None, 0.0
            try:
                with open(cam.path, "rb") as fh:
                    while True:
                        i = cam.index_at(replay.wall())
                        # The same frame again every 0.5 s while paused or between
                        # frames, so the reader does not time out.
                        if i is not None and (i != last or time.monotonic() - sent_at > 0.5):
                            last, sent_at = i, time.monotonic()
                            jpg = cam.frame(fh, i)
                            head = ("--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                                    % (BOUNDARY, len(jpg))).encode()
                            self.wfile.write(head + jpg + b"\r\n")
                            self.wfile.flush()
                        time.sleep(0.02)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

    return Handler


# ---------------------------------------------------------------------------
# Finding things
# ---------------------------------------------------------------------------

def newest_recording():
    roots = [os.environ.get("ARK_RECORD_DIR", ""), os.path.join(HERE, "field_logs")]
    found = []
    for root in roots:
        if root and os.path.isdir(root):
            for pat in ("run_*.jsonl", "hmi_*.jsonl"):
                found += glob.glob(os.path.join(root, "**", pat), recursive=True)
    return max(found, key=os.path.getmtime) if found else None


def find_hmi():
    """(ARK_HMI folder, its Python) for an HMI checkout, or (None, None)."""
    home = os.path.expanduser("~")
    for repo in sorted(glob.glob(os.path.join(home, "Code", "ARK-491*"))):
        hmi, py = os.path.join(repo, "ARK_HMI"), os.path.join(repo, ".venv-hmi", "bin", "python")
        if os.path.isfile(os.path.join(hmi, "main.py")) and os.path.exists(py):
            return hmi, py
    return None, None


def hmi_command(port, camera):
    hmi, py = find_hmi()
    video = "http://127.0.0.1:%d/stream" % port if camera else ""
    if hmi is None:
        return None, None, None
    short = lambda p: p.replace(os.path.expanduser("~"), "~", 1)
    text = "cd %s && ARK_HELM_URL=http://127.0.0.1:%d ARK_VIDEO_URL=%s %s main.py" % (
        short(hmi), port, video or "''", short(py))
    return text, hmi, py


def print_moments(rec):
    print("%9s  %-10s  %-16s  %s" % ("seconds", "clock", "what", "detail"))
    for wall, what, detail in rec.moments():
        print("%9.1f  %-10s  %-16s  %s" % (wall - rec.start, clock_text(wall), what, detail))


def main(argv=None):
    ap = argparse.ArgumentParser(description="Replay a recorded run for the HMI.")
    ap.add_argument("recording", nargs="?", help="run_*.jsonl or hmi_*.jsonl (default: the newest found)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--from", dest="start_at", type=float, default=0.0, help="seconds into the recording")
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--camera", help="saved camera file (raw JPEGs) with its .idx beside it")
    ap.add_argument("--hmi", action="store_true", help="also start the HMI on the replay")
    ap.add_argument("--list", action="store_true", help="print the recording's moments and exit")
    args = ap.parse_args(argv)

    path = args.recording or newest_recording()
    if not path:
        print("replay_run: no recording given and none found under ARK_RECORD_DIR or field_logs")
        return 2
    try:
        rec = Recording.load(path)
    except OSError as exc:
        print("replay_run: %s" % exc)
        return 2
    if not rec.states:
        print("replay_run: no state lines in %s" % path)
        return 2
    if args.list:
        print_moments(rec)
        return 0

    camera = None
    if args.camera:
        try:
            camera = Camera(args.camera)
        except OSError as exc:
            print("replay_run: camera not loaded: %s" % exc)
        else:
            if not camera.walls:
                print("replay_run: camera index is empty: %s" % args.camera)
                camera = None

    clock = Clock(rec.length, args.start_at, args.speed, args.loop)
    replay = Replay(rec, clock, camera)
    try:
        server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(replay))
    except OSError as exc:
        print("replay_run: port %d: %s" % (args.port, exc))
        return 1
    server.daemon_threads = True

    print("Replay of %s: %s, %s to %s on %s, %d states%s" % (
        os.path.basename(path), length_text(rec.length), clock_text(rec.start),
        clock_text(rec.walls[-1]), time.strftime("%d %b %Y", time.localtime(rec.start)),
        len(rec.states),
        ", camera %d frames" % len(camera.walls) if camera else ""), flush=True)
    text, hmi, py = hmi_command(args.port, camera)
    print("HMI on it: %s" % (text or "HMI not found under ~/Code/ARK-491*"), flush=True)

    child = None
    if args.hmi and hmi:
        env = {k: v for k, v in os.environ.items() if k not in ("ARK_RECORD_DIR", "ARK_DROP_FT")}
        env["ARK_HELM_URL"] = "http://127.0.0.1:%d" % args.port
        env["ARK_VIDEO_URL"] = "http://127.0.0.1:%d/stream" % args.port if camera else ""
        child = subprocess.Popen([py, "main.py"], cwd=hmi, env=env)

    try:
        if child is None:
            server.serve_forever()
        else:
            threading.Thread(target=server.serve_forever, daemon=True).start()
            child.wait()
    except KeyboardInterrupt:
        pass
    finally:
        if child is not None and child.poll() is None:
            child.terminate()
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
