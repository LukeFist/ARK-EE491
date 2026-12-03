#!/usr/bin/env python3
"""
ARK Vision - live viewer with detection overlay and dataset capture.

Streams what the detector actually sees: boxes drawn live, with a HUD showing
the real cost of the chosen config so you can watch it behave rather than
trust a benchmark table.

CONFIG THIS DEFAULTS TO (from the sweep):
    capture   1296x972  - full sensor read. Every 16:9 mode on the OV5647 is a
                          centre crop reading only 41% of the sensor.
    imgsz     512       - 80% of 640's linear resolution for half the CPU.
    infer     1 core    - 0.94 cores at 10 fps. Giving NCNN all 4 cores costs
                          2.72 cores for the SAME frame rate (over-threading).
    rate      10 fps    - paced. Running flat out burns cores for frames
                          nobody asked for.

DISTANCE TAGGING
Each still can be tagged with the capsule's true distance, which gets written
into the filename:

    capsule_d12.5m_20260916_141530_123.jpg

Distance is the one thing that cannot be recovered from the photo later, and it
is what the range fit needs: S and f only ever appear multiplied, so fitting
w_px = k/Z across known distances measures k = S*f directly, and absorbs any
systematic bias in how the detector draws boxes. Shots left untagged are saved
as _dNA_ and are still perfectly good detector training data.

IMPORTANT: /capture returns the CLEAN frame, never the annotated one. Training
images with boxes burnt into them would poison the dataset.

Affinity is set on the detect thread BEFORE the model loads, so NCNN's worker
threads inherit it. Camera and HTTP serving stay unpinned so the stream stays
responsive while inference is boxed into its core.

Run on the Pi:
    ./.venv/bin/python src/viewer.py
    ./.venv/bin/python src/viewer.py --imgsz 640 --infer-cores 0,1,2
    ./.venv/bin/python src/viewer.py --no-detect      # plain feed
    ./.venv/bin/python src/viewer.py --model capsule/capsule_v1_512_ncnn_model \\
        --also-coco      # capsule (magenta) + COCO in parallel, cores 0 and 1

ROVER (USB camera, 1280x960 = full field of view; every 16:9 mode crops it):
    ./.venv/bin/python src/viewer.py --source usb \\
        --model capsule/capsule_v1_512_ncnn_model   # distance shots
    ./.venv/bin/python src/viewer.py --source usb --calib   # chessboard
  With a capsule model, every capsule box shows live range and bearing
  (calib/intrinsics.json + calib/range_fit.json); /stats carries range_m and
  bearing_deg. The USB camera is found by its by-id name and reopened by a
  watchdog if frames stop for 2 s (it has dropped off USB mid-session).

SAVING ON THE PI (/save, the Capture button and spacebar)
  normal  The clean frame the detector actually ran on goes to
          data/real/<date>/capsule_d<m>m_<time>.jpg, and one row goes to
          data/real/<date>/log.csv with that frame's detections. Frame and
          boxes are the same instant, so the row is fit-ready.
  --calib The chessboard frame goes to calib/frames/ as PNG (lossless), but
          only if all inner corners were found in that exact frame. The live
          view draws the corners and greys in each grid cell that saved
          frames already cover, so the frame edges get filled deliberately.
/capture (browser download) is kept for grab.sh.
"""

import argparse
import csv
import glob
import json
import math
import os
import sys
import re
import threading
import time
import urllib.parse
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

VISION = Path(__file__).resolve().parent.parent
BOUNDARY = "arkframe"

_raw = {"frame": None, "seq": 0, "t": None}   # clean frame, for /capture; t = capture time, UTC s
_shown = {"frame": None, "seq": 0}        # annotated frame, for /stream
_stats = {"fps": 0.0, "detect_ms": 0.0, "cores": 0.0, "dets": 0, "imgsz": 0}
_lock = threading.Lock()
_stop = threading.Event()

# The clean frame the detector last ran on, with its boxes - what /save writes
# in normal mode, so a saved photo and its logged detections always match.
_det = {"frame": None, "boxes": [], "model": "", "imgsz": 0}

# --calib state. _board is the latest frame the corner finder ran on and what
# it found; _cover counts saved board corners per cell of a COVER_GRID grid.
COVER_GRID = (8, 6)                        # cells across, down
_board = {"frame": None, "corners": None, "found": False, "ms": 0.0}
_cover = np.zeros((COVER_GRID[1], COVER_GRID[0]), dtype=np.int32)
_saved = {"n": 0}
_cam = {"lost": False, "drops": 0}         # USB watchdog state


# L1 to Navigation (INTERFACES.md L1, VIS.4; added 2026-11-03 with Adam's OK).
# One UDP JSON message per processed frame, an empty list when nothing is seen,
# so Navigation can tell "nothing seen" from "Vision down". Frames from the
# CAMERA LOST placeholder are not sent: Navigation sees silence instead.
_l1 = {"sock": None, "dests": [], "sent": 0, "errors": 0}


L1_CLASSES = ("capsule", "obstacle")   # cones to Navigation since 2026-11-11 (obstacles.py), Adam OK


def send_l1(t_frame, frame_id, det_boxes):
    if _l1["sock"] is None or t_frame is None:
        return
    dets = [{"class": d["cls"],
             "bearing_rel_deg": d.get("bearing_deg"),
             "range_m": d.get("range_m"),
             "confidence": d["conf"],
             "zoom": bool(d.get("zoom", False))}
            for d in det_boxes
            if d.get("bearing_deg") is not None and d["cls"] in L1_CLASSES]
    msg = json.dumps({"timestamp": round(t_frame, 3), "frame_id": frame_id,
                      "detections": dets}).encode()
    for dest in _l1["dests"]:
        try:
            _l1["sock"].sendto(msg, dest)
            _l1["sent"] += 1
        except OSError:
            _l1["errors"] += 1


class RangeEstimator:
    """Live range and bearing to the capsule from one detection box.

    Uses calib/intrinsics.json (fisheye lens) and calib/range_fit.json. The
    box's left and right edges are the sight lines that graze the capsule's
    rim, so half the azimuth between them gives range: z = s*R / sin(half - b),
    with s and b fitted to tape-measured shots (median 2.9% leave-one-out,
    0.25-7.8 m, 2026-10-06). Bearing is the middle of the two edges, + = right.
    """

    def __init__(self, width, height, fit_name="range_fit.json"):
        sys.path.insert(0, str(VISION / "capsule"))
        from capsule_range.lens import OpenCVLens
        lens = OpenCVLens.from_json(str(VISION / "calib" / "intrinsics.json"))
        if (lens.width, lens.height) != (width, height):
            print("range: WARNING - calibrated at {}x{}, running at {}x{}; "
                  "scaling the lens".format(lens.width, lens.height, width,
                                            height), flush=True)
            lens = lens.scaled(width, height)
        fit = json.loads((VISION / "calib" / fit_name).read_text())
        self.lens = lens
        self.R, self.s, self.b = fit["R_m"], fit["scale"], fit["bias_rad"]
        self.W, self.H = width, height

    def estimate(self, xyxy):
        """-> (range_m or None if the box is cut by the frame edge, bearing_deg)"""
        x1, y1, x2, y2 = xyxy
        ym = 0.5 * (y1 + y2)
        d = self.lens.pixel_to_ray(np.array([[x1, ym], [x2, ym]], dtype=np.float64))
        az = np.arctan2(d[:, 0], d[:, 2])
        bearing = math.degrees(0.5 * (az[0] + az[1]))
        if x1 <= 1 or x2 >= self.W - 1:
            return None, bearing
        half = 0.5 * (az[1] - az[0])
        return self.s * self.R / math.sin(max(half - self.b, 1e-4)), bearing

PALETTE = [(80, 220, 120), (90, 170, 250), (250, 200, 80),
           (200, 120, 250), (120, 230, 230), (250, 130, 130)]

# --also-coco: the pretrained COCO model runs as a second detector on its own
# core and publishes its latest boxes here; detect_loop draws them. When it is
# on, the primary (capsule) model's boxes get one fixed colour so a capsule can
# never be mistaken for a COCO class that happens to share its class index.
_coco = {"boxes": [], "ms": 0.0, "fps": 0.0}
CAPSULE_COL = (255, 0, 255)                # BGR magenta

# accepts 5, 5.5, 0.75 - nothing else becomes a distance
DIST_RE = re.compile(r"^\d{1,4}(\.\d{1,2})?$")


def camera_loop(width, height, flip, source="csi", device=0):
    if source == "usb":
        usb_camera_loop(width, height, device)
        return
    import libcamera
    from picamera2 import Picamera2

    cam = Picamera2()
    kwargs = {"main": {"format": "RGB888", "size": (width, height)}}
    if flip:
        kwargs["transform"] = libcamera.Transform(hflip=1, vflip=1)
    cam.configure(cam.create_video_configuration(**kwargs))
    cam.start()
    time.sleep(1.0)
    print("camera: {}x{} flip180={}".format(width, height, flip), flush=True)

    try:
        while not _stop.is_set():
            frame = cam.capture_array()
            t_cap = time.time()
            with _lock:
                _raw["frame"] = frame
                _raw["t"] = t_cap
                _raw["seq"] += 1
    finally:
        cam.stop()
        cam.close()


USB_BY_ID = "/dev/v4l/by-id/*-video-index0"


def resolve_usb(device):
    """'auto' = the camera's stable by-id name. The rover camera has dropped
    off USB and come back as a different /dev/videoN (2026-10-06, twice), so a
    bare index goes stale; the by-id link always points at the live node."""
    if str(device) != "auto":
        return int(device) if str(device).isdigit() else str(device)
    hits = sorted(glob.glob(USB_BY_ID))
    return os.path.realpath(hits[0]) if hits else None


def publish_lost(width, height, why):
    """Put an unmistakable frame on the stream instead of freezing on the last
    good one, so a dead camera can never look like a quiet scene."""
    img = np.zeros((height, width, 3), dtype=np.uint8)
    cv2.putText(img, "CAMERA LOST - reconnecting", (40, height // 2 - 20),
                cv2.FONT_HERSHEY_SIMPLEX, 1.6, (60, 60, 255), 3, cv2.LINE_AA)
    cv2.putText(img, why, (40, height // 2 + 40), cv2.FONT_HERSHEY_SIMPLEX,
                0.8, (180, 180, 180), 2, cv2.LINE_AA)
    with _lock:
        _raw["frame"] = img
        _raw["t"] = None
        _raw["seq"] += 1


def open_usb(dev, width, height, settle_s):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not cap.isOpened():
        cap.release()
        return None, None
    t_end = time.perf_counter() + settle_s
    frame = None
    while time.perf_counter() < t_end:
        ok, f = cap.read()
        if ok:
            frame = f
    if frame is None:
        cap.release()
        return None, None
    return cap, frame


def usb_camera_loop(width, height, device, settle_s=1.5, stale_s=2.0):
    """Rover USB camera through V4L2. MJPG, because YUYV tops out at 10 fps at
    1280x720 and 1 fps at 2048x1536 on this camera. The first ~second of
    frames comes out green while auto white balance settles, so it is read and
    thrown away before anything reaches _raw.

    Watchdog: if no frame arrives for stale_s, the handle is dead (USB
    dropout), so release it, show CAMERA LOST, and reopen by stable name."""
    first = True
    while not _stop.is_set():
        dev = resolve_usb(device)
        cap, frame = (None, None) if dev is None else open_usb(
            dev, width, height, settle_s)
        if cap is None:
            with _lock:
                _cam["lost"] = True
            publish_lost(width, height, "no camera at {}".format(dev or USB_BY_ID))
            time.sleep(1.0)
            continue
        h, w = frame.shape[:2]
        with _lock:
            was_lost = _cam["lost"] and not first
            _cam["lost"] = False
        print("camera: {} {}x{} (asked {}x{}){}".format(
            dev, w, h, width, height,
            "  RECONNECTED " + datetime.now().strftime("%H:%M:%S") if was_lost
            else ""), flush=True)
        if (w, h) != (width, height):
            print("camera: WARNING - delivered size differs from the request",
                  flush=True)
        first = False
        last_ok = time.perf_counter()
        try:
            while not _stop.is_set():
                ok, frame = cap.read()
                if ok:
                    last_ok = time.perf_counter()
                    t_cap = time.time()
                    with _lock:
                        _raw["frame"] = frame
                        _raw["t"] = t_cap
                        _raw["seq"] += 1
                    continue
                if time.perf_counter() - last_ok > stale_s:
                    with _lock:
                        _cam["lost"] = True
                        _cam["drops"] += 1
                        n = _cam["drops"]
                    print("camera: LOST {} (no frame for {:.0f} s, drop #{}) - "
                          "reopening".format(datetime.now().strftime("%H:%M:%S"),
                                             stale_s, n), flush=True)
                    publish_lost(width, height, "drop #{} at {}".format(
                        n, datetime.now().strftime("%H:%M:%S")))
                    break
                time.sleep(0.01)
        finally:
            cap.release()


def draw_hud(img, lines):
    pad, lh = 10, 22
    w = 320
    h = pad * 2 + lh * len(lines)
    overlay = img.copy()
    cv2.rectangle(overlay, (0, 0), (w, h), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.55, img, 0.45, 0, img)
    for i, (label, val) in enumerate(lines):
        y = pad + lh * (i + 1) - 6
        cv2.putText(img, label, (pad, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.46, (170, 170, 170), 1, cv2.LINE_AA)
        cv2.putText(img, val, (pad + 150, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.46, (90, 230, 140), 1, cv2.LINE_AA)


def draw_box(img, xyxy, tag, col, thick=2):
    x1, y1, x2, y2 = xyxy
    cv2.rectangle(img, (x1, y1), (x2, y2), col, thick)
    (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
    cv2.rectangle(img, (x1, y1 - th - 8), (x1 + tw + 8, y1), col, -1)
    cv2.putText(img, tag, (x1 + 4, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (15, 15, 15), 1, cv2.LINE_AA)


def pin(cores, who):
    # Pin BEFORE the model loads so NCNN's workers inherit this mask.
    if cores:
        try:
            os.sched_setaffinity(0, set(cores))
            print("{} thread pinned to cores {}".format(who, sorted(cores)),
                  flush=True)
        except Exception as exc:
            print("affinity failed: {}".format(exc), flush=True)


def coco_loop(imgsz, cores, target_fps):
    """Second detector: pretrained COCO, paced and pinned on its own core(s).

    Runs independently of detect_loop so the two models infer in parallel
    instead of taking turns; each keeps ~10 fps for ~1 core.
    """
    pin(cores, "coco")
    from ultralytics import YOLO
    model_dir = VISION / "models" / "yolo26n_{}_ncnn_model".format(imgsz)
    model = YOLO(str(model_dir), task="detect")
    names = model.names
    print("coco model: {}".format(model_dir.name), flush=True)

    period = 1.0 / target_fps
    recent = deque(maxlen=20)
    last_seq = -1
    next_due = time.perf_counter()
    while not _stop.is_set():
        now = time.perf_counter()
        if next_due > now:
            time.sleep(next_due - now)
        next_due += period

        with _lock:
            frame = _raw["frame"]
            seq = _raw["seq"]
        if frame is None or seq == last_seq:
            continue
        last_seq = seq

        t0 = time.perf_counter()
        res = model.predict(frame, imgsz=imgsz, verbose=False, device="cpu")
        dt = (time.perf_counter() - t0) * 1000.0
        recent.append(time.perf_counter())

        boxes = []
        r = res[0]
        if r.boxes is not None:
            for b in r.boxes:
                cls = int(b.cls[0])
                boxes.append((tuple(int(v) for v in b.xyxy[0].tolist()),
                              "{} {:.0f}%".format(names.get(cls, cls),
                                                  float(b.conf[0]) * 100),
                              PALETTE[cls % len(PALETTE)]))
        fps = 0.0
        if len(recent) > 1:
            fps = (len(recent) - 1) / (recent[-1] - recent[0])
        with _lock:
            _coco.update(boxes=boxes, ms=dt, fps=fps)


_stream_clients = [0]  # open /stream connections, each encodes its own JPEG per frame
MIN_ASPECT = 1.15   # capsule box width / height must be at least this
ZOOM_MAX_W = 100    # px; a zoom hit wider than this is not a far capsule
# Range fit per class. The cone fit is the orange test cone, 36 tape-measured
# shots 0.5-7.9 m, 3.2% median leave-one-out error (2026-11-10).
RANGE_FITS = {"capsule": "range_fit.json", "obstacle": "range_fit_cone.json"}


def capsule_blueness(frame, xyxy):
    """Mean (blue - red) over the TOP half of a box, in 0-255 units.

    The capsule's top is a blue shell, so this is strongly positive on it
    (52 to 113 on all 40 real detections, 0.25 to 7.8 m, 2026-10-06) and near
    zero on dark or grey look-alikes (a black chair wheel scored 8 to 9).
    Hue/saturation tests failed far out because small boxes wash out to low
    saturation, but blue still beats red there.
    """
    x1, y1, x2, y2 = (int(round(v)) for v in xyxy)
    roi = frame[max(y1, 0):max(y2, y1 + 1), max(x1, 0):max(x2, x1 + 1)]
    top = roi[: max(1, roi.shape[0] // 2)]
    if top.size == 0:
        return 0.0
    return float(top[..., 0].astype(np.int16).mean() - top[..., 2].astype(np.int16).mean())


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def blue_candidates(frame, min_area=12):
    """Clearly blue patches, best first: (cx, cy, area, white_below).

    The capsule is a blue shell over a white heat shield, so a blue patch
    with white directly under it ranks first. Used only to aim one zoomed
    detector pass; the detector and the colour check still decide.
    """
    small = frame[::2, ::2]                       # half size: 4x cheaper
    b = small[..., 0].astype(np.int16)
    g = small[..., 1].astype(np.int16)
    r = small[..., 2].astype(np.int16)
    blue = (((b - r) >= 40) & (b >= 70)).astype(np.uint8)
    white = (np.abs(b - r) <= 25) & (np.minimum(np.minimum(b, g), r) >= 150)
    n, _, st, _ = cv2.connectedComponentsWithStats(blue)
    out = []
    for i in range(1, n):
        x, y, w, h, a = st[i]
        if a * 4 < min_area:
            continue
        below = white[y + h: y + h + max(2, int(1.2 * h)), x: x + w]
        wb = float(below.mean()) if below.size else 0.0
        out.append((2 * (x + w // 2), 2 * (y + h // 2), int(a * 4), wb))
    # A capsule on the floor or the water sits near the horizon, which for a
    # level camera is the optical centre row (cy 499 of 960). Window glare and
    # ceiling lights are far above it, so weight by distance from that row.
    horizon = 0.52 * frame.shape[0]
    out.sort(key=lambda c: c[2] * (1.0 + 10.0 * c[3])
             * math.exp(-((c[1] - horizon) / (0.19 * frame.shape[0])) ** 2),
             reverse=True)
    return out


def detect_loop(imgsz, cores, target_fps, model_path=None, also_coco=False,
                color_min=0.0, zoom_crop=0):
    pin(cores, "detect")
    from ultralytics import YOLO
    model_dir = (Path(model_path) if model_path
                 else VISION / "models" / "yolo26n_{}_ncnn_model".format(imgsz))
    model = YOLO(str(model_dir), task="detect")
    names = model.names
    print("model: {}".format(model_dir.name), flush=True)

    period = 1.0 / target_fps
    recent = deque(maxlen=20)
    last_seq = -1
    next_due = time.perf_counter()
    c = os.times()
    cpu_prev = c.user + c.system
    wall_prev = time.perf_counter()
    rng, rng_tried = None, False           # {class: RangeEstimator}, built on frame 1
    color_rejects = 0                      # capsule boxes dropped by the colour check
    shape_rejects = 0                      # capsule boxes failing the shape check
    zoom_frame = zoom_runs = 0             # zoom pacing: frames seen, zoom passes run
    zoom_turn = zoom_hits = 0              # blue guided zoom: rotation, finds
    zoom_track = None                      # centre of the last capsule zoom found
    zoom_ms = 0.0
    if zoom_crop > 0:
        print("zoom: one {} px look per frame at the best blue patch".format(
            zoom_crop), flush=True)
    if color_min > 0:
        print("color check: capsule boxes need blue minus red >= {:g} "
              "on their top half".format(color_min), flush=True)

    # Per stage timing for /stats (2026-10-13): smoothed ms per processed frame.
    stage = {}

    def lap(name, t_prev):
        t = time.perf_counter()
        v = (t - t_prev) * 1000.0
        stage[name] = v if name not in stage else 0.9 * stage[name] + 0.1 * v
        return t

    t_end = time.perf_counter()
    while not _stop.is_set():
        now = time.perf_counter()
        if next_due > now:
            time.sleep(next_due - now)
        next_due += period

        with _lock:
            frame = None if _raw["frame"] is None else _raw["frame"].copy()
            seq = _raw["seq"]
            t_frame = _raw["t"]
        if frame is None or seq == last_seq:
            continue
        last_seq = seq
        tp = lap("wait_frame", t_end)        # pacing sleep + waiting for a new camera frame + copy

        t0 = time.perf_counter()
        res = model.predict(frame, imgsz=imgsz, verbose=False, device="cpu")
        dt = (time.perf_counter() - t0) * 1000.0
        tp = lap("detect", tp)
        recent.append(time.perf_counter())

        if not rng_tried and "capsule" in [str(v) for v in names.values()]:
            rng_tried = True
            rng = {}
            for cls_name, fit_name in RANGE_FITS.items():
                if cls_name not in [str(v) for v in names.values()]:
                    continue
                try:
                    rng[cls_name] = RangeEstimator(frame.shape[1], frame.shape[0],
                                                   fit_name)
                    print("range: live estimates for {} (calib/intrinsics.json + "
                          "{})".format(cls_name, fit_name), flush=True)
                except Exception as exc:
                    print("range: {} OFF - {}".format(cls_name, exc), flush=True)
            rng = rng or None

        def accept(b, dx=0.0, dy=0.0, zoom=False):
            """Box -> dict in full frame coordinates, after the colour check
            and with range/bearing added; None if the colour check rejects it."""
            nonlocal color_rejects, shape_rejects
            cls = int(b.cls[0])
            xy = b.xyxy[0].tolist()
            db = {"cls": str(names.get(cls, cls)), "cls_id": cls,
                  "conf": round(float(b.conf[0]), 4),
                  "xyxy": [round(float(v), 2) for v in
                           (xy[0] + dx, xy[1] + dy, xy[2] + dx, xy[3] + dy)]}
            if zoom:
                db["zoom"] = True
            if db["cls"] == "capsule":
                # Shape check: the capsule always looks wider than tall
                # (w/h 1.24 to 1.64 over 40 real photos, 2026-10-06); a blue
                # shirt was 0.84 to 1.0 (2026-10-13). Boxes cut off by the
                # frame edge are exempt, their shape is not the real one.
                x1, y1, x2, y2 = db["xyxy"]
                fh, fw = frame.shape[:2]
                at_edge = x1 <= 2 or y1 <= 2 or x2 >= fw - 2 or y2 >= fh - 2
                if not at_edge and (x2 - x1) < MIN_ASPECT * (y2 - y1):
                    shape_rejects += 1
                    return None
                # The zoom exists for far capsules only; a near one is found
                # by the full pass, so a big zoom box is a false hit.
                if zoom and (x2 - x1) > ZOOM_MAX_W:
                    shape_rejects += 1
                    return None
            if db["cls"] == "capsule" and color_min > 0:
                db["blue_minus_red"] = round(capsule_blueness(frame, db["xyxy"]), 1)
                if db["blue_minus_red"] < color_min:
                    color_rejects += 1
                    return None            # not blue on top: not the capsule
            if rng is not None and db["cls"] in rng:
                z, brg = rng[db["cls"]].estimate(db["xyxy"])
                db["range_m"] = None if z is None else round(z, 3)
                db["bearing_deg"] = round(brg, 2)
            return db

        # Keep the clean frame + float boxes for /save BEFORE drawing on it.
        det_boxes = []
        if res[0].boxes is not None:
            for b in res[0].boxes:
                db = accept(b)
                if db is not None:
                    det_boxes.append(db)
        tp = lap("checks", tp)               # shape, colour and range on the full pass boxes

        # Blue guided zoom: a far capsule can be too small for the full frame
        # pass, so take one zoomed look at the most capsule like blue patch.
        # Speed: no zoom when the full pass already has the capsule, and only
        # every other frame while searching; every frame while tracking a far
        # capsule the zoom found (2026-10-13, about 3.9 fps before).
        full_cap = any(d["cls"] == "capsule" for d in det_boxes)
        if full_cap:
            zoom_track = None
        zoom_frame += 1
        run_zoom = (not full_cap) and (zoom_track is not None or zoom_frame % 2 == 0)
        if run_zoom:
            zoom_runs += 1
        if run_zoom and zoom_crop > 0 and "capsule" in [str(v) for v in names.values()]:
            cands = [c for c in blue_candidates(frame)
                     if not any(d["xyxy"][0] - 4 <= c[0] <= d["xyxy"][2] + 4 and
                                d["xyxy"][1] - 4 <= c[1] <= d["xyxy"][3] + 4
                                for d in det_boxes if d["cls"] == "capsule")]
            # Always centre the crop on a blue patch itself: the detector is
            # very sensitive to crop alignment (a 3 px shift took a 0.8 hit to
            # 0 on some frames, 2026-10-06), and patch centres gave 0.6-0.85.
            if cands and zoom_track is not None:
                # stay on the patch nearest the capsule zoom found last frame
                cx, cy = min(cands, key=lambda c: (c[0] - zoom_track[0]) ** 2
                             + (c[1] - zoom_track[1]) ** 2)[:2]
            elif cands:
                # best ranked patch, with a look at #2 or #3 every 4th frame
                zoom_turn += 1
                pick = 0 if zoom_turn % 4 else 1 + (zoom_turn // 4) % 2
                cx, cy = cands[min(pick, len(cands) - 1)][:2]
            if cands:
                found = None
                fh, fw = frame.shape[:2]
                side = min(zoom_crop, fw, fh)
                x0 = int(min(max(cx - side // 2, 0), fw - side))
                y0 = int(min(max(cy - side // 2, 0), fh - side))
                tz = time.perf_counter()
                # Lower confidence bar than the full pass (0.25): the crop is
                # aimed at a blue patch and every box still has to pass the
                # colour check, so 0.15 trades little risk for steadier hits.
                zres = model.predict(frame[y0:y0 + side, x0:x0 + side],
                                     imgsz=imgsz, conf=0.15, verbose=False,
                                     device="cpu")
                zoom_ms = (time.perf_counter() - tz) * 1000.0
                for b in (zres[0].boxes if zres[0].boxes is not None else []):
                    db = accept(b, x0, y0, zoom=True)
                    if db is None or db["cls"] != "capsule":
                        continue
                    if any(iou(db["xyxy"], d["xyxy"]) > 0.3 for d in det_boxes):
                        continue           # already found by the full pass
                    zoom_hits += 1
                    det_boxes.append(db)
                    if found is None or db["conf"] > found["conf"]:
                        found = db
                # Track: zoom the same spot next frame while it keeps finding
                # the capsule; drop back to searching blue patches once lost.
                zoom_track = None if found is None else (int(cx), int(cy))
        tp = lap("zoom", tp)                 # blue patch search + zoom inference (0 on skipped frames)
        send_l1(t_frame, seq, det_boxes)
        with _lock:
            _det.update(frame=frame.copy(), boxes=det_boxes,
                        model=model_dir.name, imgsz=imgsz)

        coco_boxes = []
        if also_coco:
            with _lock:
                coco_boxes = list(_coco["boxes"])
                co = dict(_coco)
            # COCO first, so capsule boxes are drawn on top.
            for xyxy, tag, col in coco_boxes:
                draw_box(frame, xyxy, tag, col)

        n = 0
        for db in det_boxes:
            xyxy = tuple(int(v) for v in db["xyxy"])
            tag = "{}{} {:.0f}%".format(db["cls"], " (zoom)" if db.get("zoom") else "",
                                        db["conf"] * 100)
            if "bearing_deg" in db:
                tag += "  {}  {:+.0f} deg".format(
                    "edge" if db["range_m"] is None
                    else "{:.2f} m".format(db["range_m"]), db["bearing_deg"])
            if also_coco:
                draw_box(frame, xyxy, tag, CAPSULE_COL, 3)
            else:
                draw_box(frame, xyxy, tag, PALETTE[db["cls_id"] % len(PALETTE)])
            n += 1
        caps = [d for d in det_boxes if "bearing_deg" in d and d["cls"] == "capsule"]
        best = max(caps, key=lambda d: d["conf"]) if caps else None
        # Nearest obstacle with a range; a box cut by the frame edge only
        # counts when nothing has a range.
        obs = [d for d in det_boxes if "bearing_deg" in d and d["cls"] == "obstacle"]
        near = (min((d for d in obs if d["range_m"] is not None),
                    key=lambda d: d["range_m"], default=None)
                or (max(obs, key=lambda d: d["conf"]) if obs else None))
        tp = lap("draw_boxes", tp)

        fps = 0.0
        if len(recent) > 1:
            fps = (len(recent) - 1) / (recent[-1] - recent[0])

        wall_now = time.perf_counter()
        c = os.times()
        cpu_now = c.user + c.system
        if wall_now - wall_prev >= 1.0:
            cores_used = (cpu_now - cpu_prev) / (wall_now - wall_prev)
            cpu_prev, wall_prev = cpu_now, wall_now
            with _lock:
                _stats["cores"] = cores_used

        with _lock:
            _stats.update(fps=fps, detect_ms=dt, dets=n, imgsz=imgsz)
            if rng is not None and "capsule" in rng:
                _stats.update(range_m=best["range_m"] if best else None,
                              bearing_deg=best["bearing_deg"] if best else None)
            if color_min > 0:
                _stats.update(color_rejects=color_rejects)
            if zoom_crop > 0:
                _stats.update(zoom_hits=zoom_hits, zoom_ms=round(zoom_ms, 1))
                _stats.update(shape_rejects=shape_rejects)
                _stats.update(zoom_runs=zoom_runs)
            _stats["stage_ms"] = {k: round(v, 1) for k, v in stage.items()}
            _stats["stage_ms"]["total"] = round(sum(stage.values()), 1)
            _stats["stream_clients"] = _stream_clients[0]
            _stats["l1_sent"] = _l1["sent"]
            if also_coco:
                _stats.update(coco_ms=co["ms"], coco_fps=co["fps"],
                              coco_dets=len(coco_boxes))
            st = dict(_stats)

        if also_coco:
            draw_hud(frame, [
                ("input size", "{}px".format(st["imgsz"])),
                ("capsule model", "{:.0f} ms  {:.1f} fps".format(
                    st["detect_ms"], st["fps"])),
                ("coco model", "{:.0f} ms  {:.1f} fps".format(
                    st["coco_ms"], st["coco_fps"])),
                ("cpu", "{:.2f} of {} cores".format(st["cores"],
                                                    os.cpu_count())),
                ("detections", "{} capsule  {} coco".format(
                    st["dets"], st["coco_dets"])),
            ])
        else:
            hud = [
                ("input size", "{}px".format(st["imgsz"])),
                ("inference", "{:.0f} ms".format(st["detect_ms"])),
                ("rate", "{:.1f} fps".format(st["fps"])),
                ("cpu", "{:.2f} of {} cores".format(st["cores"],
                                                    os.cpu_count())),
                ("detections", str(st["dets"])),
            ]
            if rng is not None and "capsule" in rng:
                hud.append(("capsule", "-" if best is None else
                            "{}  {:+.1f} deg".format(
                                "edge of frame" if best["range_m"] is None
                                else "{:.2f} m".format(best["range_m"]),
                                best["bearing_deg"])))
            if rng is not None and "obstacle" in rng:
                hud.append(("obstacle", "-" if near is None else
                            "{}  {:+.1f} deg".format(
                                "edge of frame" if near["range_m"] is None
                                else "{:.2f} m".format(near["range_m"]),
                                near["bearing_deg"])))
            draw_hud(frame, hud)

        tp = lap("hud", tp)
        with _lock:
            _shown["frame"] = frame
            _shown["seq"] += 1
        t_end = time.perf_counter()


CB_FLAGS = (cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
            | cv2.CALIB_CB_FAST_CHECK)


def find_board_fast(gray, cols, rows):
    """Live preview: search a half-size copy (4x fewer pixels), then refine
    the corners at full size so the overlay sits exactly on the board."""
    small = cv2.resize(gray, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
    ok, c = cv2.findChessboardCorners(small, (cols, rows), CB_FLAGS)
    if not ok:
        return None
    term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-6)
    return cv2.cornerSubPix(gray, (c * 2.0).astype(np.float32), (5, 5),
                            (-1, -1), term)


def find_board_full(gray, cols, rows):
    """Exactly calib/calibrate_fisheye.py's find_corners: a frame is only
    saved if the solver will accept it."""
    ok, corners = cv2.findChessboardCorners(gray, (cols, rows), CB_FLAGS)
    if not ok:
        return None
    term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-6)
    return cv2.cornerSubPix(gray, corners, (3, 3), (-1, -1), term)


def cover_cells(corners, w, h):
    gx, gy = COVER_GRID
    pts = corners.reshape(-1, 2)
    cx = np.clip((pts[:, 0] / w * gx).astype(int), 0, gx - 1)
    cy = np.clip((pts[:, 1] / h * gy).astype(int), 0, gy - 1)
    return set(zip(cy.tolist(), cx.tolist()))


def draw_cover(img, cover):
    gx, gy = COVER_GRID
    h, w = img.shape[:2]
    overlay = img.copy()
    for r in range(gy):
        for c in range(gx):
            if cover[r, c]:
                cv2.rectangle(overlay, (int(c * w / gx), int(r * h / gy)),
                              (int((c + 1) * w / gx), int((r + 1) * h / gy)),
                              (60, 200, 60), -1)
    cv2.addWeighted(overlay, 0.28, img, 0.72, 0, img)
    for c in range(1, gx):
        x = int(c * w / gx)
        cv2.line(img, (x, 0), (x, h), (110, 110, 110), 1)
    for r in range(1, gy):
        y = int(r * h / gy)
        cv2.line(img, (0, y), (w, y), (110, 110, 110), 1)


def load_existing_calib(cols, rows):
    """Count frames already in calib/frames and rebuild their coverage, so a
    restarted viewer shows the true state rather than starting from zero."""
    frames = sorted((VISION / "calib" / "frames").glob("*.png"))
    for p in frames:
        img = cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)
        if img is None:
            continue
        c = find_board_full(img, cols, rows)
        if c is None:
            continue
        h, w = img.shape[:2]
        with _lock:
            for rc in cover_cells(c, w, h):
                _cover[rc] += 1
            _saved["n"] += 1
    if frames:
        print("calib: {} existing frames loaded".format(_saved["n"]), flush=True)


def calib_loop(cols, rows, rate=6.0):
    load_existing_calib(cols, rows)
    period = 1.0 / rate
    last_seq = -1
    gx, gy = COVER_GRID
    while not _stop.is_set():
        t_start = time.perf_counter()
        with _lock:
            frame = None if _raw["frame"] is None else _raw["frame"].copy()
            seq = _raw["seq"]
        if frame is None or seq == last_seq:
            time.sleep(0.02)
            continue
        last_seq = seq

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        t0 = time.perf_counter()
        corners = find_board_fast(gray, cols, rows)
        ms = (time.perf_counter() - t0) * 1000.0
        with _lock:
            _board.update(frame=frame.copy(), corners=corners,
                          found=corners is not None, ms=ms)
            cover = _cover.copy()
            n = _saved["n"]

        draw_cover(frame, cover)
        if corners is not None:
            cv2.drawChessboardCorners(frame, (cols, rows), corners, True)
        draw_hud(frame, [
            ("board", "FOUND - capture now" if corners is not None
             else "not found ({}x{} corners)".format(cols, rows)),
            ("saved", "{}  (aim for 25+)".format(n)),
            ("coverage", "{} of {} cells".format(int((cover > 0).sum()),
                                                 gx * gy)),
            ("search", "{:.0f} ms".format(ms)),
        ])
        with _lock:
            _shown["frame"] = frame
            _shown["seq"] += 1

        rest = period - (time.perf_counter() - t_start)
        if rest > 0:
            time.sleep(rest)


def dist_tag(raw_d):
    # Anything not a plain number becomes NA rather than a bad label. A
    # wrong distance is worse than no distance: it silently corrupts the fit.
    raw_d = (raw_d or "").strip()
    return ("d{}m".format(raw_d), float(raw_d)) if DIST_RE.match(raw_d) \
        else ("dNA", None)


LOG_FIELDS = ["time", "photo", "true_m", "width", "height", "model", "imgsz",
              "n_dets", "best_conf", "x1", "y1", "x2", "y2", "box_w_px",
              "box_h_px", "all_boxes", "est_range_m", "est_bearing_deg",
              "est_err_pct"]


def append_log(log, row):
    """Append one row. If the file predates newer columns, rewrite its header
    once (old rows keep their values, new columns blank) - never misalign."""
    if log.exists():
        with open(log, newline="") as f:
            rd = csv.DictReader(f)
            old_fields, old_rows = rd.fieldnames or [], list(rd)
        if old_fields != LOG_FIELDS:
            tmp = log.with_suffix(".csv.tmp")
            with open(tmp, "w", newline="") as f:
                wr = csv.DictWriter(f, fieldnames=LOG_FIELDS, extrasaction="ignore")
                wr.writeheader()
                wr.writerows(old_rows)
            os.replace(tmp, log)
    new = not log.exists()
    with open(log, "a", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=LOG_FIELDS)
        if new:
            wr.writeheader()
        wr.writerow(row)


def save_normal(raw_d):
    tag, true_m = dist_tag(raw_d)
    with _lock:
        if _cam["lost"]:
            return {"ok": False, "error": "camera lost - wait for it to reconnect"}
        frame = _det["frame"]
        boxes = list(_det["boxes"])
        model, imgsz = _det["model"], _det["imgsz"]
    if frame is None:                      # --no-detect, or model still loading
        frame, boxes, model, imgsz = get_raw(), [], "", 0
    if frame is None:
        return {"ok": False, "error": "no camera frame yet"}

    now = datetime.now()
    folder = VISION / "data" / "real" / now.strftime("%Y-%m-%d") / "viewer"
    folder.mkdir(parents=True, exist_ok=True)
    # Named after the best box's class, so cone shots are not called capsule.
    top = max(boxes, key=lambda b: b["conf"]) if boxes else None
    prefix = "".join(ch for ch in str(top["cls"]) if ch.isalnum()) if top else ""
    name = "{}_{}_{}.jpg".format(prefix or "photo", tag,
                                 now.strftime("%Y%m%d_%H%M%S_%f")[:-3])
    if not cv2.imwrite(str(folder / name), frame,
                       [int(cv2.IMWRITE_JPEG_QUALITY), 95]):
        return {"ok": False, "error": "could not write " + name}

    h, w = frame.shape[:2]
    best = max(boxes, key=lambda b: b["conf"]) if boxes else None
    row = {"time": now.isoformat(timespec="seconds"), "photo": name,
           "true_m": "" if true_m is None else true_m, "width": w, "height": h,
           "model": model, "imgsz": imgsz, "n_dets": len(boxes),
           "best_conf": best["conf"] if best else "",
           "all_boxes": json.dumps(boxes)}
    est = ""
    if best:
        x1, y1, x2, y2 = best["xyxy"]
        row.update(x1=x1, y1=y1, x2=x2, y2=y2, box_w_px=round(x2 - x1, 2),
                   box_h_px=round(y2 - y1, 2))
        if best.get("range_m") is not None:
            row.update(est_range_m=best["range_m"],
                       est_bearing_deg=best["bearing_deg"])
            est = "  est {:.2f} m {:+.0f} deg".format(best["range_m"],
                                                     best["bearing_deg"])
            if true_m:
                err = (best["range_m"] - true_m) / true_m * 100
                row["est_err_pct"] = round(err, 1)
                est += " ({:+.1f}%)".format(err)
        elif "bearing_deg" in best:
            est = "  est: edge of frame"
    append_log(folder / "log.csv", row)
    with _lock:
        _saved["n"] += 1
        n = _saved["n"]
    msg = "{}  {}{}".format(
        "no distance" if true_m is None else "{} m".format(true_m),
        "box {:.0f}px, {:.0f}%".format(row["box_w_px"], best["conf"] * 100)
        if best else "NO capsule detected", est)
    return {"ok": True, "name": name, "count": n, "msg": msg}


_last_calib = {"corners": None}


def save_calib(cols, rows):
    with _lock:
        if _cam["lost"]:
            return {"ok": False, "error": "camera lost - wait for it to reconnect"}
        frame = _board["frame"]
        found = _board["found"]
    if frame is None:
        return {"ok": False, "error": "no camera frame yet"}
    if not found:
        return {"ok": False, "error": "board not found - get all of it in view"}
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners = find_board_full(gray, cols, rows)
    if corners is None:
        return {"ok": False,
                "error": "board not sharp enough at full size - hold still"}
    prev = _last_calib["corners"]
    if prev is not None:
        # Flatten: corner arrays are (N,1,2) or (N,2) depending on OpenCV build.
        moved = float(np.linalg.norm(corners.reshape(-1, 2) - prev.reshape(-1, 2),
                                     axis=1).mean())
        if moved < 15.0:
            return {"ok": False,
                    "error": "same pose as the last shot - move or tilt the board"}

    folder = VISION / "calib" / "frames"
    folder.mkdir(parents=True, exist_ok=True)
    name = "calib_{}.png".format(datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3])
    if not cv2.imwrite(str(folder / name), frame):
        return {"ok": False, "error": "could not write " + name}
    _last_calib["corners"] = corners
    h, w = frame.shape[:2]
    with _lock:
        for rc in cover_cells(corners, w, h):
            _cover[rc] += 1
        _saved["n"] += 1
        n = _saved["n"]
        covered = int((_cover > 0).sum())
    return {"ok": True, "name": name, "count": n,
            "msg": "coverage {} of {} cells".format(
                covered, COVER_GRID[0] * COVER_GRID[1])}


def get_shown(detect_on):
    with _lock:
        src = _shown if detect_on else _raw
        f = src["frame"]
        return None if f is None else f.copy()


def get_raw():
    with _lock:
        f = _raw["frame"]
        return None if f is None else f.copy()


PAGE = """<!doctype html>
<title>ARK camera</title>
<style>
  /* One screen, no scrolling: the feed takes whatever height is left after
     the controls, scaled to fit (object-fit keeps the aspect ratio), and the
     capture button always sits directly under it. */
  html, body { height:100%; }
  body { margin:0; background:#111; color:#eee; height:100vh; height:100dvh;
         display:flex; flex-direction:column; overflow:hidden;
         font:14px system-ui,-apple-system,sans-serif; text-align:center; }
  h1 { flex:none; font-size:13px; font-weight:600; letter-spacing:.08em;
       text-transform:uppercase; color:#8ab; padding:6px 0 4px; margin:0; }
  img { flex:1 1 0; min-height:0; width:100%; object-fit:contain;
        display:block; margin:0; background:#000; }
  .bar { flex:none; padding:8px 16px; display:flex; gap:14px;
         justify-content:center; align-items:center; flex-wrap:wrap; }
  button { background:#2d7; color:#000; border:0; padding:13px 30px;
           font-size:15px; font-weight:700; border-radius:7px; cursor:pointer; }
  button:active { transform:translateY(1px); }
  .hint { color:#777; font-size:12px; }
  #n { color:#2d7; font-weight:700; }
  .dist { display:flex; align-items:center; gap:8px;
          background:#1c1c1c; border:1px solid #333; border-radius:8px;
          padding:8px 12px; }
  .dist label { color:#8ab; font-size:12px; text-transform:uppercase;
                letter-spacing:.06em; }
  #d { background:#000; color:#2d7; border:1px solid #444; border-radius:5px;
       font:700 22px ui-monospace,SFMono-Regular,Menlo,monospace;
       width:100px; text-align:center; padding:4px 6px; }
  #d.unset { color:#c55; border-color:#833; }
  .unit { color:#888; font-size:16px; font-weight:700; }
  .log { flex:none; color:#666; font-size:12px; padding:0 16px 8px;
         width:100%; max-width:640px; margin:0 auto; text-align:left;
         box-sizing:border-box; height:4.5em; overflow-y:auto;
         white-space:pre-wrap; font-family:ui-monospace,Menlo,monospace; }
  .log .bad { color:#e66; }
  .log .good { color:#2d7; }
  .status { min-height:20px; font-weight:700; padding-top:0; padding-bottom:4px; }
  .hint { padding-top:0; padding-bottom:4px; }
  /* Short screens (a phone held sideways): give the height to the picture.
     The status line still says whether each shot saved. */
  @media (max-height:500px) {
    h1, .hint, .log { display:none; }
    .bar { padding:4px 16px; }
  }
</style>
<h1>ARK camera &mdash; __TITLE__</h1>
<img src="/stream" alt="live feed">
<div class="bar">
  <span class="dist" __DISTSTYLE__>
    <label for="d">distance</label>
    <input id="d" type="text" inputmode="decimal" placeholder="--"
           autocomplete="off">
    <span class="unit">m</span>
  </span>
  <button onclick="grab()">Capture &nbsp;&#9679;</button>
</div>
<div class="bar hint">
  press <b>space</b> to capture &nbsp;&middot;&nbsp;
  __HINT__ &nbsp;&middot;&nbsp;
  saved: <span id="n">-</span>
</div>
<div class="bar status" id="st"></div>
<div class="log" id="log"></div>
<script>
const d = document.getElementById('d');
const logEl = document.getElementById('log');
const st = document.getElementById('st');
const lines = [];
let busy = false;

function mark() {
  d.classList.toggle('unset', d.value.trim() === '');
}
d.addEventListener('input', mark);
mark();

function show(ok, text) {
  st.textContent = text;
  st.style.color = ok ? '#2d7' : '#e66';
  const li = document.createElement('div');
  li.className = ok ? 'good' : 'bad';
  li.textContent = text;
  lines.unshift(li);
  logEl.replaceChildren(...lines.slice(0, 10));
}

function grab() {
  // Saves on the Pi. No browser download, nothing to move afterwards.
  if (busy) return;
  busy = true;
  const v = d.value.trim();
  let url = '/save?t=' + Date.now();
  if (v !== '') url += '&d=' + encodeURIComponent(v);
  fetch(url).then(r => r.json()).then(j => {
    if (j.ok) {
      document.getElementById('n').textContent = j.count;
      show(true, '#' + String(j.count).padStart(3, '0') + '  ' + j.msg +
                 '   ' + j.name);
    } else {
      show(false, 'NOT SAVED: ' + j.error);
    }
  }).catch(e => show(false, 'NOT SAVED: ' + e)).finally(() => { busy = false; });
}

addEventListener('keydown', e => {
  // never hijack space while typing the distance
  const t = e.target;
  if (t && (t.tagName === 'INPUT' || t.tagName === 'TEXTAREA')) {
    if (e.code === 'Enter') { e.preventDefault(); t.blur(); }
    return;
  }
  if (e.code === 'Space') { e.preventDefault(); grab(); }
});
</script>
"""


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    detect_on = True
    calib = False
    board = (9, 6)
    _save_lock = threading.Lock()          # one save at a time

    def log_message(self, *a):
        pass

    def do_GET(self):
        parts = urllib.parse.urlsplit(self.path)
        path = parts.path
        if path == "/":
            self._page()
        elif path == "/stream":
            self._stream()
        elif path == "/capture":
            self._capture(urllib.parse.parse_qs(parts.query))
        elif path == "/save":
            self._save(urllib.parse.parse_qs(parts.query))
        elif path == "/stats":
            self._stats()
        else:
            self.send_error(404)

    def _save(self, query):
        with self._save_lock:
            try:
                if self.calib:
                    res = save_calib(*self.board)
                else:
                    res = save_normal((query.get("d") or [""])[0])
            except Exception as exc:       # never kill the server over one save
                res = {"ok": False, "error": repr(exc)}
        body = json.dumps(res).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _page(self):
        if self.calib:
            page = (PAGE.replace("__TITLE__", "chessboard calibration")
                    .replace("__DISTSTYLE__", 'style="display:none"')
                    .replace("__HINT__", "saves only when the whole board is "
                             "found; fill every grid cell, tilt the board"))
        else:
            page = (PAGE.replace("__TITLE__", "capsule distance capture")
                    .replace("__DISTSTYLE__", "")
                    .replace("__HINT__", "saves the <b>clean</b> frame + its "
                             "detection on the Pi"))
        body = page.encode()
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _stats(self):
        with _lock:
            st = dict(_stats)
        body = repr(st).encode()
        self.send_response(200)
        self.send_header("Content-Type", "text/plain")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _stream(self):
        self.send_response(200)
        self.send_header("Age", "0")
        self.send_header("Cache-Control", "no-cache, private")
        self.send_header("Content-Type",
                         "multipart/x-mixed-replace; boundary=" + BOUNDARY)
        self.end_headers()
        last = -1
        _stream_clients[0] += 1
        try:
            while not _stop.is_set():
                with _lock:
                    seq = (_shown if self.detect_on else _raw)["seq"]
                if seq == last:
                    time.sleep(0.005)
                    continue
                last = seq
                frame = get_shown(self.detect_on)
                if frame is None:
                    time.sleep(0.05)
                    continue
                ok, buf = cv2.imencode(".jpg", frame,
                                       [int(cv2.IMWRITE_JPEG_QUALITY), 75])
                if not ok:
                    continue
                jpg = buf.tobytes()
                self.wfile.write(b"--" + BOUNDARY.encode() + b"\r\n")
                self.wfile.write(b"Content-Type: image/jpeg\r\n")
                self.wfile.write(
                    ("Content-Length: %d\r\n\r\n" % len(jpg)).encode())
                self.wfile.write(jpg)
                self.wfile.write(b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            _stream_clients[0] -= 1

    def _capture(self, query):
        frame = get_raw()          # CLEAN frame - never the annotated one
        if frame is None:
            self.send_error(503, "no frame yet")
            return
        ok, buf = cv2.imencode(".jpg", frame,
                               [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        if not ok:
            self.send_error(500, "encode failed")
            return
        jpg = buf.tobytes()

        tag, _ = dist_tag((query.get("d") or [""])[0])

        name = "capsule_{}_{}.jpg".format(
            tag, datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3])
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Disposition",
                         'attachment; filename="%s"' % name)
        self.send_header("Content-Length", str(len(jpg)))
        self.end_headers()
        self.wfile.write(jpg)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--source", choices=["csi", "usb"], default="csi",
                    help="csi = picamera2 (ark-pi OV5647); usb = rover camera")
    ap.add_argument("--device", default="auto",
                    help="USB camera: 'auto' (stable /dev/v4l/by-id name, "
                         "survives re-enumeration), an index, or a path")
    ap.add_argument("--width", type=int, default=None,
                    help="default 1296 (csi) / 1280 (usb)")
    ap.add_argument("--height", type=int, default=None,
                    help="default 972 (csi) / 960 (usb)")
    ap.add_argument("--calib", action="store_true",
                    help="chessboard calibration mode: no detection")
    ap.add_argument("--cols", type=int, default=9, help="board inner corners across")
    ap.add_argument("--rows", type=int, default=6, help="board inner corners down")
    ap.add_argument("--imgsz", type=int, default=512)
    ap.add_argument("--infer-cores", default="0",
                    help="comma list, e.g. 0 or 0,1,2. empty = unpinned")
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--no-flip", action="store_true")
    ap.add_argument("--no-detect", action="store_true")
    ap.add_argument("--model", default=None,
                    help="NCNN model folder; default models/yolo26n_<imgsz>_ncnn_model")
    ap.add_argument("--also-coco", action="store_true",
                    help="also run the pretrained COCO model in parallel "
                         "(needs --model); ~1 more core")
    ap.add_argument("--color-min", type=float, default=25.0,
                    help="capsule boxes need mean blue minus red of at least "
                         "this on their top half (0 = off). Real capsules "
                         "scored 52 to 113, a black wheel 8 to 9")
    ap.add_argument("--zoom-crop", type=int, default=384,
                    help="each frame, also run the detector on this size square "
                         "around the most capsule like blue patch (0 = off). "
                         "384 found a far capsule the full frame missed (0.80)")
    ap.add_argument("--coco-cores", default="1",
                    help="cores for the --also-coco detector, e.g. 1")
    ap.add_argument("--udp", default="127.0.0.1:5005",
                    help="L1 detections to Navigation: host:port, comma separated "
                         "for more than one, or none (default 127.0.0.1:5005)")
    args = ap.parse_args()
    if args.udp and args.udp.lower() != "none":
        import socket
        dests = []
        for item in args.udp.split(","):
            host, _, port = item.strip().rpartition(":")
            if not host or not port.isdigit():
                ap.error("--udp wants host:port, got {!r}".format(item))
            dests.append((host, int(port)))
        _l1.update(sock=socket.socket(socket.AF_INET, socket.SOCK_DGRAM), dests=dests)
        print("L1: detections to {}".format(", ".join("{}:{}".format(*d) for d in dests)),
              flush=True)
    if args.also_coco and not args.model:
        ap.error("--also-coco needs --model: without it the primary model "
                 "already is COCO")
    if args.also_coco and args.no_detect:
        ap.error("--also-coco and --no-detect contradict each other")
    if args.calib and (args.model or args.also_coco):
        ap.error("--calib runs no detector; drop --model / --also-coco")
    if args.width is None:
        args.width = 1280 if args.source == "usb" else 1296
    if args.height is None:
        args.height = 960 if args.source == "usb" else 972

    Handler.detect_on = args.calib or not args.no_detect
    Handler.calib = args.calib
    Handler.board = (args.cols, args.rows)

    # The rover's USB camera is mounted upright: no flip on that path.
    threading.Thread(target=camera_loop,
                     args=(args.width, args.height, not args.no_flip,
                           args.source, args.device),
                     daemon=True).start()

    if args.calib:
        threading.Thread(target=calib_loop, args=(args.cols, args.rows),
                         daemon=True).start()
    elif not args.no_detect:
        cores = [int(c) for c in args.infer_cores.split(",") if c.strip() != ""]
        threading.Thread(target=detect_loop,
                         args=(args.imgsz, cores, args.fps, args.model,
                               args.also_coco, args.color_min, args.zoom_crop),
                         daemon=True).start()
    if args.also_coco:
        ccores = [int(c) for c in args.coco_cores.split(",") if c.strip() != ""]
        threading.Thread(target=coco_loop,
                         args=(args.imgsz, ccores, args.fps),
                         daemon=True).start()

    srv = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    print("viewer on port {} ({} mode, {} camera)".format(
        args.port, "calib" if args.calib else "detect", args.source), flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        _stop.set()
        srv.server_close()


if __name__ == "__main__":
    main()
