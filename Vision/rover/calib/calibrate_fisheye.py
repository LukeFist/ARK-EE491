#!/usr/bin/env python3
"""
ARK Vision - camera calibration. Supports both lens models.

range_estimate.py is only as good as the intrinsics you feed it. Guessed
intrinsics are not "slightly off" on a wide lens - they are wrong enough at the
frame edges to put the capsule tens of metres from where it actually is. This
script produces the real numbers.

TWO LENS MODELS, pick the right one:

  --model pinhole   standard radial/tangential. Correct for lenses up to about
                    110 deg, which includes the OV5647 M12 FOV90 bench camera.
  --model fisheye   equidistant fisheye. For the rover's 160 deg lens.

Fitting the wrong model is not a rounding error. cv2.fisheye on a 90 deg lens
converges to nonsense, and the pinhole model cannot represent 160 deg at all.

Two modes:

    capture   - grab checkerboard frames off the live camera
    solve     - fit the model to captured frames, write intrinsics.json

Typical bench run with the OV5647:

    ./.venv/bin/python calib/calibrate_fisheye.py capture --n 25
    ./.venv/bin/python calib/calibrate_fisheye.py solve --model pinhole

Rover (USB camera) - easier through the viewer, which shows corners and
coverage live and saves into calib/frames/:

    ./.venv/bin/python src/viewer.py --source usb --calib
    ./.venv/bin/python calib/calibrate_fisheye.py solve --model fisheye

Board: print an ordinary chessboard. Default assumes 9x6 *inner corners*
(a 10x7 square board). What matters is that it is FLAT and printed at 100%
(squares really square): a bowed sheet shows up as residual error that follows
the board, not the image. The square size does NOT change the lens result -
scaling the board only scales the solved board poses, never K or D - so
--square only affects the reported board distances.

Shoot at the same resolution the viewer runs (1280x960 on the rover: every
16:9 mode on that camera crops the field of view).

Coverage matters more than count: get the board out to the corners and edges,
and tilt it. 20-30 well spread frames beat 100 shot head on.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

CALIB = Path(__file__).resolve().parent
FRAMES = CALIB / "frames"
OUT = CALIB / "intrinsics.json"

# OpenCV 5 moved the fisheye calibration flags from cv2.fisheye.* to cv2.*.
_FE = cv2.fisheye if hasattr(cv2.fisheye, "CALIB_RECOMPUTE_EXTRINSIC") else cv2
FE_RECOMPUTE_EXTRINSIC = _FE.CALIB_RECOMPUTE_EXTRINSIC
FE_FIX_SKEW = _FE.CALIB_FIX_SKEW


def fisheye_theta(r_px, f, d):
    """Off-axis angle for a radius in pixels, OpenCV fisheye (Kannala-Brandt):
    r/f = th*(1 + k1 th^2 + k2 th^4 + k3 th^6 + k4 th^8). Newton iteration."""
    k = list(np.asarray(d).ravel()[:4])
    td, th = r_px / f, r_px / f
    for _ in range(50):
        g = th * (1 + k[0]*th**2 + k[1]*th**4 + k[2]*th**6 + k[3]*th**8) - td
        dg = 1 + 3*k[0]*th**2 + 5*k[1]*th**4 + 7*k[2]*th**6 + 9*k[3]*th**8
        th -= g / dg
    return th


def board_points(cols, rows, square_m):
    objp = np.zeros((1, cols * rows, 3), dtype=np.float64)
    objp[0, :, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    return objp * square_m


def find_corners(gray, cols, rows):
    flags = (cv2.CALIB_CB_ADAPTIVE_THRESH
             | cv2.CALIB_CB_NORMALIZE_IMAGE
             | cv2.CALIB_CB_FAST_CHECK)
    ok, corners = cv2.findChessboardCorners(gray, (cols, rows), flags)
    if not ok:
        return None
    term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-6)
    return cv2.cornerSubPix(gray, corners, (3, 3), (-1, -1), term)


def open_camera(args):
    """CSI via picamera2, or USB via OpenCV. The rover ships USB; the OV5647
    bench camera is CSI and cannot be read through cv2.VideoCapture at all."""
    if args.source == "csi":
        from picamera2 import Picamera2
        cam = Picamera2()
        cam.configure(cam.create_video_configuration(
            main={"format": "RGB888", "size": (args.width, args.height)}))
        cam.start()
        return ("csi", cam)

    cap = cv2.VideoCapture(args.device)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    if not cap.isOpened():
        sys.exit("could not open USB camera {}".format(args.device))
    return ("usb", cap)


def read_frame(handle):
    kind, cam = handle
    if kind == "csi":
        return True, cam.capture_array()
    return cam.read()


def close_camera(handle):
    kind, cam = handle
    if kind == "csi":
        cam.stop()
        cam.close()
    else:
        cam.release()


def cmd_capture(args):
    FRAMES.mkdir(parents=True, exist_ok=True)
    handle = open_camera(args)

    got = 0
    since = 0
    print("capturing to {} - move the board around the WHOLE frame, "
          "including the corners, and tilt it. ctrl-c to stop.".format(FRAMES))
    try:
        while got < args.n:
            ok, frame = read_frame(handle)
            if not ok:
                continue
            since += 1
            if since < args.every:
                continue
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if find_corners(gray, args.cols, args.rows) is None:
                continue
            since = 0
            got += 1
            p = FRAMES / "calib_{:03d}.png".format(got)
            cv2.imwrite(str(p), frame)
            print("  [{}/{}] {}".format(got, args.n, p.name))
    except KeyboardInterrupt:
        print("\nstopped early")
    finally:
        close_camera(handle)

    print("\n{} usable frames. Now run:  {} solve --model {}".format(
        got, sys.argv[0], args.model))


def cmd_solve(args):
    paths = sorted(FRAMES.glob("*.png")) + sorted(FRAMES.glob("*.jpg"))
    if len(paths) < 8:
        sys.exit("need >=8 frames, found {} in {}".format(len(paths), FRAMES))

    objp = board_points(args.cols, args.rows, args.square)
    objpoints, imgpoints, names = [], [], []
    shape = None

    for p in paths:
        img = cv2.imread(str(p))
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        shape = gray.shape[::-1]
        c = find_corners(gray, args.cols, args.rows)
        if c is None:
            print("  skip (no board): {}".format(p.name))
            continue
        objpoints.append(objp)
        # OpenCV 5 returns corners as (N,2); cv2.fisheye.calibrate needs
        # (1,N,2) double (CV_64FC2). The pinhole branch reshapes its own copy.
        imgpoints.append(c.reshape(1, -1, 2).astype(np.float64))
        names.append(p.name)

    n = len(objpoints)
    if n < 8:
        sys.exit("only {} frames had a detectable board - capture more".format(n))
    print("solving [{}] on {} frames at {}x{}...".format(
        args.model, n, shape[0], shape[1]))

    term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-10)

    def fit(idx):
        """Solve on frames idx; return rms, K, D and each frame's own RMS."""
        if args.model == "fisheye":
            flags = FE_RECOMPUTE_EXTRINSIC | FE_FIX_SKEW
            rms, K, D, rv, tv = cv2.fisheye.calibrate(
                [objpoints[i] for i in idx], [imgpoints[i] for i in idx], shape,
                np.zeros((3, 3)), np.zeros((4, 1)), flags=flags, criteria=term)
            proj = lambda j: cv2.fisheye.projectPoints(
                objpoints[idx[j]], rv[j], tv[j], K, D)[0]
        else:
            obj = [objpoints[i].reshape(-1, 3).astype(np.float32) for i in idx]
            img_pts = [imgpoints[i].reshape(-1, 1, 2).astype(np.float32) for i in idx]
            rms, K, D, rv, tv = cv2.calibrateCamera(
                obj, img_pts, shape, None, None, criteria=term)
            proj = lambda j: cv2.projectPoints(obj[j], rv[j], tv[j], K, D)[0]
        per = [float(np.sqrt(np.mean(np.sum(
            (proj(j).reshape(-1, 2) - imgpoints[i].reshape(-1, 2)) ** 2, axis=1))))
            for j, i in enumerate(idx)]
        return rms, K, D, per

    # Two passes: one blurred or mis-detected frame can move the focal length
    # by percent (it moved fx 2.5% on 2026-10-06), and range scales with f.
    idx = list(range(n))
    rms, K, D, per = fit(idx)
    cut = max(3.0 * float(np.median(per)), 1.0)
    dropped = [names[i] for i, e in zip(idx, per) if e > cut]
    if dropped:
        print("pass 1: RMS {:.3f} px; dropping {} frame(s) over {:.2f} px: {}".format(
            rms, len(dropped), cut, ", ".join(dropped)))
        idx = [i for i, e in zip(idx, per) if e <= cut]
        rms, K, D, per = fit(idx)
    n = len(idx)

    if args.model == "fisheye":
        # true angles through the distortion model, from the optical centre
        # out to each image edge (a pinhole formula would badly understate it)
        fx_, fy_, cx_, cy_ = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        fov_x = np.degrees(fisheye_theta(cx_, fx_, D)
                           + fisheye_theta(shape[0] - cx_, fx_, D))
        fov_y = np.degrees(fisheye_theta(cy_, fy_, D)
                           + fisheye_theta(shape[1] - cy_, fy_, D))
        fov_note = "true FOV through the fisheye model, centre to each edge"
    else:
        fov_x = 2 * np.degrees(np.arctan(shape[0] / (2 * K[0, 0])))
        fov_y = 2 * np.degrees(np.arctan(shape[1] / (2 * K[1, 1])))
        fov_note = "pinhole FOV from fx/fy, ignoring distortion"

    out_path = Path(args.out) if args.out else OUT
    data = {
        "model": args.model,
        "width": int(shape[0]),
        "height": int(shape[1]),
        "fx": float(K[0, 0]), "fy": float(K[1, 1]),
        "cx": float(K[0, 2]), "cy": float(K[1, 2]),
        "dist": [float(x) for x in np.asarray(D).ravel()],
        "rms_reproj_px": float(rms),
        "n_frames": n,
        "frames_used": [names[i] for i in idx],
        "frames_dropped": dropped,
        "per_frame_rms_px_median": round(float(np.median(per)), 4),
        "board": {"cols": args.cols, "rows": args.rows, "square_m": args.square},
        "fov_x_deg": float(fov_x), "fov_y_deg": float(fov_y),
        "note": fov_note,
    }
    out_path.write_text(json.dumps(data, indent=2))

    print("\n  model                  : {}".format(args.model))
    print("  RMS reprojection error : {:.4f} px".format(rms))
    print("  fx, fy                 : {:.2f}, {:.2f}".format(K[0, 0], K[1, 1]))
    print("  cx, cy                 : {:.2f}, {:.2f}".format(K[0, 2], K[1, 2]))
    print("  distortion             : {}".format(
        [round(float(x), 5) for x in np.asarray(D).ravel()]))
    print("  FOV                    : {:.1f} x {:.1f} deg  ({})".format(
        fov_x, fov_y, fov_note))
    print("\nwrote {}".format(out_path))

    if rms > 1.0:
        print("\nWARNING: RMS > 1.0 px. Recapture with better coverage - "
              "board out to the frame corners, and tilted - and check the "
              "board is truly flat (a bowed print alone gave 1.47 px on "
              "2026-10-06).")
    else:
        print("\nRMS looks healthy (<1.0 px).")


def main():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--cols", type=int, default=9, help="inner corners across")
    common.add_argument("--rows", type=int, default=6, help="inner corners down")
    common.add_argument("--square", type=float, default=0.025,
                        help="printed square size in METRES - measure it")
    common.add_argument("--model", choices=["pinhole", "fisheye"],
                        default="pinhole",
                        help="pinhole for <=110 deg (OV5647 M12 FOV90); "
                             "fisheye for the rover lens (125 deg H measured)")

    c = sub.add_parser("capture", parents=[common])
    c.add_argument("--source", choices=["csi", "usb"], default="csi",
                   help="csi = picamera2 (OV5647 bench cam); usb = OpenCV (rover)")
    c.add_argument("--device", type=int, default=0, help="USB index, --source usb")
    c.add_argument("--width", type=int, default=None,
                   help="default 1296 (csi) / 1280 (usb); must match the viewer")
    c.add_argument("--height", type=int, default=None,
                   help="default 972 (csi) / 960 (usb). 720 crops the rover view")
    c.add_argument("--n", type=int, default=25)
    c.add_argument("--every", type=int, default=10,
                   help="min frames between saves, so shots are not near duplicates")
    c.set_defaults(func=cmd_capture)

    s = sub.add_parser("solve", parents=[common])
    s.add_argument("--out", default=None,
                   help="write here instead of calib/intrinsics.json")
    s.set_defaults(func=cmd_solve)

    args = ap.parse_args()
    if args.cmd == "capture":
        if args.width is None:
            args.width = 1280 if args.source == "usb" else 1296
        if args.height is None:
            args.height = 960 if args.source == "usb" else 972
    args.func(args)


if __name__ == "__main__":
    main()
