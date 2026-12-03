"""How far the rover really turned, measured by the camera instead of the gyro.

Takes a photo, the rover turns, takes another; the same room features are
matched in both, and their angle across the lens (through Adam's fisheye
calibration, read only) moves by exactly the turn. Rover tool; the boat
gets an absolute heading from its compass and GNSS.

Runs with the vision venv, which has OpenCV, while nothing else holds the
camera (Waveshare app.py and Adam's viewer both do):

    PY=/srv/ark/vision/.venv/bin/python
    $PY arknav/camera_heading.py snap before.jpg
    $PY arknav/camera_heading.py snap after.jpg
    $PY arknav/camera_heading.py compare before.jpg after.jpg

Works while the two photos still share part of the view: turns up to about
60 degrees, or a small error left after a round trip.
"""

import glob
import json
import sys

import cv2
import numpy as np

INTRINSICS = "/srv/ark/vision/calib/intrinsics.json"
WIDTH, HEIGHT = 1280, 960        # the mode the calibration was made in


def camera_device():
    found = sorted(glob.glob("/dev/v4l/by-id/*Xitech*index0")) or sorted(glob.glob("/dev/v4l/by-id/*index0"))
    return found[0] if found else 0


def snap(path):
    cap = cv2.VideoCapture(camera_device(), cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    frame = None
    for _ in range(10):              # let exposure settle; keep the last frame
        ok, f = cap.read()
        if ok:
            frame = f
    cap.release()
    if frame is None:
        raise SystemExit("no frame from the camera; is app.py or the viewer holding it?")
    if frame.shape[1] != WIDTH or frame.shape[0] != HEIGHT:
        raise SystemExit(f"camera gave {frame.shape[1]}x{frame.shape[0]}, calibration is {WIDTH}x{HEIGHT}")
    cv2.imwrite(path, frame)
    print(f"saved  {path}")


def load_lens():
    with open(INTRINSICS) as f:
        cal = json.load(f)
    if cal.get("model") != "fisheye" or (cal["width"], cal["height"]) != (WIDTH, HEIGHT):
        raise SystemExit(f"{INTRINSICS} is not a {WIDTH}x{HEIGHT} fisheye calibration")
    K = np.array([[cal["fx"], 0, cal["cx"]], [0, cal["fy"], cal["cy"]], [0, 0, 1]], dtype=float)
    D = np.array(cal["dist"][:4], dtype=float).reshape(4, 1)
    return K, D


def azimuths(points, K, D):
    """Degrees across the lens for each pixel, positive to the right."""
    pts = np.array(points, dtype=float).reshape(-1, 1, 2)
    norm = cv2.fisheye.undistortPoints(pts, K, D).reshape(-1, 2)
    return np.degrees(np.arctan(norm[:, 0]))


def compare(path_a, path_b):
    a = cv2.imread(path_a, cv2.IMREAD_GRAYSCALE)
    b = cv2.imread(path_b, cv2.IMREAD_GRAYSCALE)
    orb = cv2.ORB_create(3000)
    ka, da = orb.detectAndCompute(a, None)
    kb, db = orb.detectAndCompute(b, None)
    if da is None or db is None:
        raise SystemExit("no features found in one of the photos")
    pairs = cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(da, db, k=2)
    good = [m for m, n in (p for p in pairs if len(p) == 2) if m.distance < 0.75 * n.distance]
    if len(good) < 20:
        raise SystemExit(f"only {len(good)} matching features; the turn was too big or the view too plain")
    K, D = load_lens()
    az_a = azimuths([ka[m.queryIdx].pt for m in good], K, D)
    az_b = azimuths([kb[m.trainIdx].pt for m in good], K, D)
    # Turning left moves the room to the right across the lens.
    shift = az_b - az_a
    med = float(np.median(shift))
    keep = np.abs(shift - med) < 3.0
    turned = float(np.median(shift[keep]))
    spread = float(np.std(shift[keep]))
    print(f"camera says the rover turned {turned:+.1f} degrees (left positive)")
    print(f"from {int(keep.sum())} of {len(good)} matched features, spread {spread:.1f} degrees")
    return turned


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "snap":
        snap(sys.argv[2])
    elif len(sys.argv) == 4 and sys.argv[1] == "compare":
        compare(sys.argv[2], sys.argv[3])
    else:
        raise SystemExit(__doc__)
