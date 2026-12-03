#!/usr/bin/env python3
"""A light copy of the rover camera stream, for the HMI over a weak link.

Reads Adam's viewer MJPEG (http://127.0.0.1:8000/stream, 1280 by 960, JPEG
quality 75, about 5.6 Mbit/s) and serves its own MJPEG with smaller frames,
lower JPEG quality and a frame rate cap:

    python3 restream.py --port 8010 --width 480 --quality 40 --fps 5   (the defaults)

Measured on a Mac against a synthetic 1280 by 960 source at 10 frames a
second (70 KB frames, 5.5 Mbit/s, like the viewer on 17 Nov): the defaults
send 12 to 13 KB frames at 5 a second, 0.48 to 0.54 Mbit/s, adding about
3 ms of delay. Not yet measured on the rover's Pi.

    GET /stream   multipart/x-mixed-replace MJPEG, same framing as the viewer
    GET /health   JSON: frames in, frames out, bytes a second out, settings

Rules it keeps:
- Never behind. Only the newest frame from the viewer is kept; a frame is
  decoded only when it is about to be sent, and the rest are dropped unread.
- One encode per output frame, shared by every client.
- Each client socket has a small send buffer (32 KB, which Linux doubles to
  64 KB, about five frames at the defaults), so old frames cannot pile up.
  A client that takes longer than --client-timeout to accept one frame is
  dropped.
- Reconnects to the viewer by itself when it restarts or is not up yet.

--save DIR (19 Nov 2026) also writes the viewer's JPEGs as they arrive, not
decoded or encoded again, at most --save-fps a second (default 5), to
DIR/camera_<time>.mjpeg, with DIR/camera_<time>.idx holding one line a frame:
"<epoch seconds> <byte offset> <length>". Its own thread and a queue of 4
frames (a full queue drops the frame). It saves whether or not a client is
watching. It does not start under 3 GB free and stops under 1.5 GB (checked
every 30 s). /health gains "save": {file, frames, bytes, free_gb, stopped,
error, dropped}. Read it back with ffmpeg -f mjpeg -i camera_<time>.mjpeg.

Standard library plus OpenCV and numpy only: on the rover run it with the
viewer's venv Python (/srv/ark/vision/.venv/bin/python).
"""

import argparse
import json
import os
import queue
import shutil
import socket
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

try:
    import cv2
except ImportError:          # only needed to shrink frames for a watching client
    cv2 = None

BOUNDARY = "arkframe"

# Saving the full quality frames to disk (--save).
SAVE_START_MIN_FREE_GB = 3.0   # do not start saving with less free than this
SAVE_STOP_MIN_FREE_GB = 1.5    # stop saving when free space falls under this
SAVE_DISK_CHECK_S = 30.0       # how often free space is checked while saving
SAVE_FLUSH_S = 1.0             # how often the files are flushed
SAVE_QUEUE_MAX = 4             # frames waiting for the writer, the rest are dropped


class Latest:
    """The newest JPEG (bytes) with a sequence number, waited on by readers."""

    def __init__(self):
        self.cond = threading.Condition()
        self.jpg = None
        self.seq = 0
        self.t = 0.0

    def put(self, jpg):
        with self.cond:
            self.jpg = jpg
            self.seq += 1
            self.t = time.monotonic()
            self.cond.notify_all()

    def wait_newer(self, seq, timeout):
        with self.cond:
            if self.seq == seq:
                self.cond.wait(timeout)
            return self.jpg, self.seq, self.t


class Meter:
    """Bytes and frames counted over a sliding window of a few seconds."""

    def __init__(self, window=5.0):
        self.window = window
        self.lock = threading.Lock()
        self.events = []   # (monotonic time, bytes)
        self.total_frames = 0
        self.total_bytes = 0

    def add(self, n):
        now = time.monotonic()
        with self.lock:
            self.events.append((now, n))
            self.total_frames += 1
            self.total_bytes += n
            cut = now - self.window
            while self.events and self.events[0][0] < cut:
                self.events.pop(0)

    def rate(self):
        """(frames a second, bytes a second) over the window."""
        now = time.monotonic()
        with self.lock:
            cut = now - self.window
            while self.events and self.events[0][0] < cut:
                self.events.pop(0)
            if not self.events:
                return 0.0, 0.0
            span = self.window
            return len(self.events) / span, sum(n for _, n in self.events) / span


STATS = {
    "source_up": False,
    "source_connects": 0,
    "source_error": None,
    "clients": 0,
    "clients_dropped": 0,
    "encode_ms": None,
}
SAVER = [None]           # the FrameSaver when --save is on
IN_METER = Meter()       # JPEGs read from the viewer
OUT_METER = Meter()      # JPEGs encoded by this relay (one per output frame)
SENT_METER = Meter()     # JPEG parts written to clients (one per client per frame)
RAW = Latest()           # newest JPEG from the viewer, not decoded
OUT = Latest()           # newest re-encoded JPEG
CLIENTS = [0]
WATCHING = threading.Event()   # set while at least one client is connected


# --------------------------------------------------------------------------
# Saving the viewer's frames, untouched, to disk
# --------------------------------------------------------------------------

class FrameSaver:
    """Appends the viewer's JPEG bytes as they arrive to DIR/camera_<time>.mjpeg.

    DIR/camera_<time>.idx has one line per frame: "<epoch seconds> <offset> <length>".
    Own writer thread and a short queue: offer() never blocks, and a frame
    that finds the queue full is dropped and counted. No decode, no encode.
    """

    def __init__(self, directory, fps):
        self.dir = directory
        self.period = 1.0 / fps if fps > 0 else 0.0
        self.q = queue.Queue(maxsize=SAVE_QUEUE_MAX)
        self.lock = threading.Lock()
        self.active = False
        self.stopped = False
        self.error = None
        self.path = None
        self.frames = 0
        self.bytes = 0
        self.dropped = 0
        self.free_gb = None
        self._last_kept = None
        self._mj = None
        self._idx = None
        self._offset = 0
        self._thread = None

    def _free(self):
        self.free_gb = shutil.disk_usage(self.dir).free / 1e9
        return self.free_gb

    def start(self):
        """Open the files and start the writer. False (saving off) on any trouble."""
        try:
            os.makedirs(self.dir, exist_ok=True)
            free = self._free()
            if free < SAVE_START_MIN_FREE_GB:
                self.error = "only %.1f GB free, needs %.1f" % (free, SAVE_START_MIN_FREE_GB)
                print("restream: saving is off, %s" % self.error, flush=True)
                return False
            stamp = time.strftime("%Y%m%d-%H%M%S")
            self.path = os.path.join(self.dir, "camera_%s.mjpeg" % stamp)
            self._mj = open(self.path, "ab")
            self._offset = self._mj.tell()
            self._idx = open(os.path.join(self.dir, "camera_%s.idx" % stamp), "a")
        except Exception as exc:
            self._fail(exc, "cannot start")
            return False
        self.active = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        print("restream: saving to %s at up to %.1f fps, %.1f GB free"
              % (self.path, 1.0 / self.period if self.period else 0.0, self.free_gb), flush=True)
        return True

    def offer(self, jpg):
        """Called by the reader for every frame. Never blocks."""
        if not self.active:
            return
        now = time.monotonic()
        if self._last_kept is not None and now - self._last_kept < self.period:
            return
        self._last_kept = now
        try:
            self.q.put_nowait((time.time(), jpg))
        except queue.Full:
            self.dropped += 1

    def _fail(self, exc, what):
        self.active = False
        self.error = "%s: %s" % (what, exc)
        print("restream: saving is off, %s" % self.error, flush=True)
        self._close_files()

    def _close_files(self):
        for f in (self._mj, self._idx):
            try:
                if f is not None:
                    f.close()
            except Exception:
                pass
        self._mj = self._idx = None

    def _run(self):
        last_flush = last_check = time.monotonic()
        dirty = False
        while self.active:
            try:
                stamp, jpg = self.q.get(timeout=0.2)
            except queue.Empty:
                stamp = None
            try:
                if stamp is not None:
                    self._mj.write(jpg)
                    self._idx.write("%.3f %d %d\n" % (stamp, self._offset, len(jpg)))
                    self._offset += len(jpg)
                    self.frames += 1
                    self.bytes += len(jpg)
                    dirty = True
                now = time.monotonic()
                if dirty and now - last_flush >= SAVE_FLUSH_S:
                    self._mj.flush()
                    self._idx.flush()
                    last_flush, dirty = now, False
                if now - last_check >= SAVE_DISK_CHECK_S:
                    last_check = now
                    free = self._free()
                    if free < SAVE_STOP_MIN_FREE_GB:
                        self.stopped = True
                        self.active = False
                        print("restream: saving stopped, %.1f GB free is under %.1f GB"
                              % (free, SAVE_STOP_MIN_FREE_GB), flush=True)
            except Exception as exc:
                self._fail(exc, "write failed")
                return
        self._flush_close()

    def _flush_close(self):
        try:
            self._mj.flush()
            self._idx.flush()
        except Exception:
            pass
        self._close_files()

    def close(self):
        """Stop and flush, for a clean exit."""
        was = self.active
        self.active = False
        if was and self._thread is not None:
            self._thread.join(2.0)

    def health(self):
        return {"file": None if self.error else self.path,
                "frames": self.frames, "bytes": self.bytes,
                "free_gb": None if self.free_gb is None else round(self.free_gb, 2),
                "stopped": self.stopped, "error": self.error,
                "dropped": self.dropped}


# --------------------------------------------------------------------------
# Reading the viewer's MJPEG
# --------------------------------------------------------------------------

def _read_line(f):
    line = f.readline(1024)
    if not line:
        raise EOFError("source closed")
    return line


def read_parts(f):
    """Yield each JPEG in a multipart/x-mixed-replace body read from file f.

    Uses Content-Length when the part has one (the viewer always sends it),
    otherwise scans for the JPEG start and end markers.
    """
    while True:
        line = _read_line(f)
        if not line.startswith(b"--"):
            continue                      # blank line or trailing CRLF
        length = None
        while True:
            h = _read_line(f).strip()
            if not h:
                break
            k, _, v = h.partition(b":")
            if k.strip().lower() == b"content-length":
                try:
                    length = int(v.strip())
                except ValueError:
                    length = None
        if length is not None:
            data = f.read(length)
            if len(data) < length:
                raise EOFError("source closed mid frame")
            yield data
        else:
            buf = b""
            while True:
                chunk = f.read1(65536) if hasattr(f, "read1") else f.read(4096)
                if not chunk:
                    raise EOFError("source closed mid frame")
                buf += chunk
                s = buf.find(b"\xff\xd8")
                e = buf.find(b"\xff\xd9", s + 2) if s >= 0 else -1
                if e >= 0:
                    yield buf[s:e + 2]
                    break
                if len(buf) > 8_000_000:
                    raise ValueError("no JPEG end marker in 8 MB")


def source_loop(url, stop):
    u = urllib.parse.urlsplit(url)
    host, port = u.hostname or "127.0.0.1", u.port or 80
    path = (u.path or "/") + ("?" + u.query if u.query else "")
    while not stop.is_set():
        sock = None
        try:
            sock = socket.create_connection((host, port), timeout=3.0)
            sock.settimeout(3.0)          # no byte for 3 s means the viewer stalled
            sock.sendall(("GET %s HTTP/1.1\r\nHost: %s\r\nConnection: close\r\n\r\n"
                          % (path, host)).encode())
            f = sock.makefile("rb", buffering=262144)
            status = _read_line(f)
            if b" 200" not in status:
                raise ValueError("source answered %r" % status.strip()[:80])
            while _read_line(f).strip():
                pass                      # response headers
            STATS["source_up"] = True
            STATS["source_connects"] += 1
            STATS["source_error"] = None
            print("restream: reading %s" % url, flush=True)
            for jpg in read_parts(f):
                IN_METER.add(len(jpg))
                RAW.put(jpg)
                if SAVER[0] is not None:
                    try:
                        SAVER[0].offer(jpg)   # reads on whether or not anyone watches
                    except Exception:
                        pass
                if stop.is_set():
                    break
        except (OSError, EOFError, ValueError) as exc:
            if STATS["source_up"] or STATS["source_error"] != str(exc):
                print("restream: source %s: %s; retrying" % (url, exc), flush=True)
            STATS["source_error"] = str(exc)
        finally:
            STATS["source_up"] = False
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
        stop.wait(1.0)


# --------------------------------------------------------------------------
# Re-encoding
# --------------------------------------------------------------------------

def shrink(jpg, width, quality):
    """Decode, scale to width (aspect kept), encode at quality. None on failure."""
    arr = np.frombuffer(jpg, dtype=np.uint8)
    # Let libjpeg drop resolution while decoding when it can (much cheaper than
    # a full decode then a resize). Needs the source width, read from the header.
    flag = cv2.IMREAD_COLOR if cv2 is not None else 0
    src_w = jpeg_width(jpg)
    if width and src_w:
        for k, f in ((8, "IMREAD_REDUCED_COLOR_8"), (4, "IMREAD_REDUCED_COLOR_4"),
                     (2, "IMREAD_REDUCED_COLOR_2")):
            if cv2 is not None and src_w // k >= width and hasattr(cv2, f):
                flag = getattr(cv2, f)
                break
    if cv2 is None:
        return None
    img = cv2.imdecode(arr, flag)
    if img is None:
        return None
    h, w = img.shape[:2]
    if width and w > width:
        img = cv2.resize(img, (width, max(1, round(h * width / w))), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    return buf.tobytes() if ok else None


def jpeg_width(jpg):
    """Image width from the JPEG SOF marker, or None."""
    i, n = 2, len(jpg)
    while i + 9 < n:
        if jpg[i] != 0xFF:
            i += 1
            continue
        m = jpg[i + 1]
        if m in (0xC0, 0xC1, 0xC2):
            return (jpg[i + 7] << 8) | jpg[i + 8]
        if m == 0xD8 or m == 0x01 or 0xD0 <= m <= 0xD7:
            i += 2
            continue
        i += 2 + ((jpg[i + 2] << 8) | jpg[i + 3])
    return None


def encode_loop(args, stop):
    """Encode the first viewer frame that arrives once the next slot is due.

    Frames that arrive before the slot are dropped without decoding, so the
    frame sent is always one that has only just come in (no waiting on a frame
    that is already old). Slots advance by the period, so the average rate
    is the --fps asked for even when it does not divide the viewer's rate.
    """
    period = 1.0 / args.fps if args.fps > 0 else 0.0
    last_seq = 0
    next_due = 0.0
    while not stop.is_set():
        if not WATCHING.wait(0.5):
            continue                      # nobody watching: decode nothing
        jpg, seq, _ = RAW.wait_newer(last_seq, 0.5)
        if seq == last_seq or jpg is None:
            continue
        last_seq = seq
        now = time.monotonic()
        if now < next_due:
            continue                      # too soon: drop it unread
        # After a gap (viewer down, nobody watching) start the slots afresh
        # instead of sending a burst to catch up.
        next_due = max(next_due + period, now + period / 2)
        t0 = now
        out = shrink(jpg, args.width, args.quality)
        if out is None:
            continue
        STATS["encode_ms"] = round((time.monotonic() - t0) * 1000, 1)
        OUT_METER.add(len(out))
        OUT.put(out)


# --------------------------------------------------------------------------
# Serving
# --------------------------------------------------------------------------

class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    args = None

    def log_message(self, *a):
        pass

    def do_GET(self):
        path = urllib.parse.urlsplit(self.path).path
        if path == "/stream":
            self._stream()
        elif path == "/health":
            self._health()
        else:
            self.send_error(404)

    def _health(self):
        a = self.args
        fin, bin_ = IN_METER.rate()
        fout, bout = OUT_METER.rate()
        fsent, bsent = SENT_METER.rate()
        age = None if RAW.t == 0 else round(time.monotonic() - RAW.t, 2)
        body = json.dumps({
            "ok": True,
            "source": a.source,
            "source_up": STATS["source_up"],
            "source_error": STATS["source_error"],
            "source_connects": STATS["source_connects"],
            "last_source_frame_age_s": age,
            "clients": CLIENTS[0],
            "clients_dropped": STATS["clients_dropped"],
            "frames_in": IN_METER.total_frames,
            "frames_out": OUT_METER.total_frames,
            "frames_sent": SENT_METER.total_frames,
            "fps_in": round(fin, 1),
            "fps_out": round(fout, 1),
            "bytes_per_s_in": round(bin_),
            "bytes_per_s_out": round(bsent),
            "mbit_per_s_in": round(bin_ * 8 / 1e6, 3),
            "mbit_per_s_out": round(bsent * 8 / 1e6, 3),
            "encode_ms": STATS["encode_ms"],
            "save": SAVER[0].health() if SAVER[0] is not None else None,
            "settings": {"width": a.width, "quality": a.quality, "fps": a.fps,
                         "port": a.port, "client_timeout_s": a.client_timeout},
        }).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(body)

    def _stream(self):
        sock = self.connection
        # A small kernel send buffer: when the link is slow, writes block after
        # a few frames instead of queueing seconds of old video, and the
        # next frame sent is the newest one.
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, self.args.sndbuf)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        sock.settimeout(self.args.client_timeout)
        self.send_response(200)
        self.send_header("Age", "0")
        self.send_header("Cache-Control", "no-cache, private")
        self.send_header("Pragma", "no-cache")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=" + BOUNDARY)
        self.end_headers()
        CLIENTS[0] += 1
        WATCHING.set()
        last = OUT.seq
        try:
            while True:
                jpg, seq, _ = OUT.wait_newer(last, 1.0)
                if seq == last or jpg is None:
                    continue
                last = seq
                head = ("--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                        % (BOUNDARY, len(jpg))).encode()
                self.wfile.write(head + jpg + b"\r\n")
                self.wfile.flush()
                SENT_METER.add(len(jpg))
        except socket.timeout:
            STATS["clients_dropped"] += 1
            print("restream: dropped a client that took over %.1f s to take one frame (%s)"
                  % (self.args.client_timeout, self.client_address[0]), flush=True)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            CLIENTS[0] -= 1
            if CLIENTS[0] <= 0:
                WATCHING.clear()
            self.close_connection = True


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--source", default="http://127.0.0.1:8000/stream",
                    help="MJPEG to read (default: Adam's viewer on this machine)")
    ap.add_argument("--port", type=int, default=8010, help="port to serve on (default 8010)")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--width", type=int, default=480,
                    help="output width in pixels, height keeps the aspect (0 keeps the source size)")
    ap.add_argument("--quality", type=int, default=40, help="output JPEG quality, 1 to 100")
    ap.add_argument("--fps", type=float, default=5.0, help="most frames a second sent")
    ap.add_argument("--client-timeout", type=float, default=3.0,
                    help="drop a client that takes longer than this to accept one frame, seconds")
    ap.add_argument("--sndbuf", type=int, default=32768,
                    help="kernel send buffer per client, bytes (keeps old frames from piling up)")
    ap.add_argument("--save", metavar="DIR", default=None,
                    help="also save the viewer's frames untouched, at most --save-fps a second, to "
                         "DIR/camera_<time>.mjpeg with an index DIR/camera_<time>.idx (default off)")
    ap.add_argument("--save-fps", type=float, default=5.0,
                    help="most frames a second saved with --save (default 5)")
    args = ap.parse_args(argv)
    if not 1 <= args.quality <= 100:
        ap.error("--quality must be 1 to 100")

    stop = threading.Event()
    SAVER[0] = None
    if args.save:
        saver = FrameSaver(args.save, args.save_fps)
        saver.start()
        SAVER[0] = saver
    threading.Thread(target=source_loop, args=(args.source, stop), daemon=True).start()
    threading.Thread(target=encode_loop, args=(args, stop), daemon=True).start()
    Handler.args = args
    ThreadingHTTPServer.daemon_threads = True
    ThreadingHTTPServer.allow_reuse_address = True
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    print("restream on port %d: %s at width %d, quality %d, %.1f fps"
          % (args.port, args.source, args.width, args.quality, args.fps), flush=True)
    try:
        srv.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if SAVER[0] is not None:
            SAVER[0].close()
        srv.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
