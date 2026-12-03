"""Lens models shared by the renderer and the range estimator.

A lens here is one function pair: angle off the optical axis (theta) to image
radius in pixels, and back. Everything downstream works in angles, so the
detector never needs retraining when the camera changes. Only this mapping
does, and a checkerboard calibration produces it.

Three kinds, all of which Blender Cycles renders natively:

  pinhole  r = f tan(theta)                 Blender PERSP camera
  equidist r = f theta                      Blender FISHEYE_EQUIDISTANT
  mix      r = f ((1-a) tan(theta) + a theta)
           a barrel distorted M12 lens between the two. Blender renders it
           through FISHEYE_LENS_POLYNOMIAL, which wants theta as a polynomial
           in sensor millimetres, so we fit one (fit_poly).

Pure Python plus numpy, because Blender's interpreter imports it too.
"""

import math

import numpy as np

SENSOR_WIDTH_MM = 36.0   # Blender's sensor width; only the ratio to pixels matters


def theta_to_r(theta, kind, f, a=0.0):
    theta = np.asarray(theta, dtype=np.float64)
    if kind == "pinhole":
        return f * np.tan(theta)
    if kind == "equidist":
        return f * theta
    if kind == "mix":
        return f * ((1.0 - a) * np.tan(theta) + a * theta)
    raise ValueError(kind)


def r_to_theta(r, kind, f, a=0.0):
    """Inverse of theta_to_r. Closed form where there is one, Newton otherwise."""
    r = np.asarray(r, dtype=np.float64)
    if kind == "pinhole":
        return np.arctan(r / f)
    if kind == "equidist":
        return r / f
    if kind == "mix":
        t = np.arctan(r / f) * (1.0 - a) + (r / f) * a   # decent first guess
        for _ in range(30):
            g = f * ((1.0 - a) * np.tan(t) + a * t) - r
            dg = f * ((1.0 - a) / np.cos(t) ** 2 + a)
            t = t - g / dg
        return t
    raise ValueError(kind)


def focal_for_hfov(kind, width_px, hfov_deg, a=0.0):
    """Focal length in pixels that puts the left and right edges at +-hfov/2."""
    te = math.radians(hfov_deg) / 2.0
    unit = float(theta_to_r(te, kind, 1.0, a))
    return (width_px / 2.0) / unit


def fit_poly(f, a, width_px, height_px):
    """Fit Blender's polynomial fisheye (theta in radians from r in sensor mm).

    Returns [k0, k1, k2, k3, k4] and the worst radial error in pixels over the
    frame. The renderer then uses exactly this polynomial, and so does the
    ground truth, so the fit error never becomes label error. It only shows
    how far the rendered lens sits from the nominal 'mix' curve.
    """
    px_per_mm = width_px / SENSOR_WIDTH_MM
    r_corner = math.hypot(width_px / 2.0, height_px / 2.0) * 1.03
    r_px = np.linspace(0.0, r_corner, 400)
    th = r_to_theta(r_px, "mix", f, a)
    r_mm = r_px / px_per_mm
    A = np.stack([r_mm, r_mm ** 2, r_mm ** 3, r_mm ** 4], axis=1)
    k, *_ = np.linalg.lstsq(A, th, rcond=None)
    coeffs = [0.0] + [float(x) for x in k]
    th_fit = poly_theta(r_px, coeffs, width_px)
    # radial error in pixels, through the local slope dr/dtheta
    slope = np.gradient(r_px, th)
    err_px = float(np.max(np.abs((th_fit - th) * slope)))
    return coeffs, err_px


def poly_theta(r_px, coeffs, width_px):
    px_per_mm = width_px / SENSOR_WIDTH_MM
    r = np.asarray(r_px, dtype=np.float64) / px_per_mm
    k0, k1, k2, k3, k4 = coeffs
    return k0 + k1 * r + k2 * r ** 2 + k3 * r ** 3 + k4 * r ** 4


def poly_r(theta, coeffs, width_px, r_max_px):
    """Invert poly_theta by bisection (it is monotonic over the frame)."""
    theta = np.atleast_1d(np.asarray(theta, dtype=np.float64))
    lo = np.zeros_like(theta)
    hi = np.full_like(theta, r_max_px * 1.5)
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        big = poly_theta(mid, coeffs, width_px) > theta
        hi = np.where(big, mid, hi)
        lo = np.where(big, lo, mid)
    return 0.5 * (lo + hi)


class Lens:
    """A calibrated camera: pixel <-> unit ray in the camera frame.

    Camera frame is OpenCV's: x right, y down, z forward.
    """

    def __init__(self, kind, width, height, f=None, a=0.0, coeffs=None,
                 cx=None, cy=None):
        self.kind = kind
        self.width = int(width)
        self.height = int(height)
        self.f = f
        self.a = a
        self.coeffs = coeffs
        self.cx = width / 2.0 if cx is None else cx
        self.cy = height / 2.0 if cy is None else cy
        self.r_max = math.hypot(width, height)

    @classmethod
    def from_meta(cls, m):
        return cls(m["kind"], m["width"], m["height"], f=m.get("f"),
                   a=m.get("a", 0.0), coeffs=m.get("coeffs"))

    def to_meta(self):
        return {"kind": self.kind, "width": self.width, "height": self.height,
                "f": self.f, "a": self.a, "coeffs": self.coeffs}

    def _theta(self, r):
        if self.kind == "poly":
            return poly_theta(r, self.coeffs, self.width)
        return r_to_theta(r, self.kind, self.f, self.a)

    def _r(self, theta):
        if self.kind == "poly":
            return poly_r(theta, self.coeffs, self.width, self.r_max)
        return theta_to_r(theta, self.kind, self.f, self.a)

    def pixel_to_ray(self, uv):
        """(N,2) pixel coords (pixel centres at +0.5) to (N,3) unit rays."""
        uv = np.atleast_2d(np.asarray(uv, dtype=np.float64))
        dx = uv[:, 0] - self.cx
        dy = uv[:, 1] - self.cy
        r = np.hypot(dx, dy)
        th = self._theta(r)
        s = np.where(r > 1e-12, np.sin(th) / np.maximum(r, 1e-12), 0.0)
        return np.stack([dx * s, dy * s, np.cos(th)], axis=1)

    def ray_to_pixel(self, xyz):
        """(N,3) camera frame points to (N,2) pixels. NaN when behind the lens."""
        p = np.atleast_2d(np.asarray(xyz, dtype=np.float64))
        n = np.linalg.norm(p, axis=1)
        th = np.arccos(np.clip(p[:, 2] / np.maximum(n, 1e-12), -1.0, 1.0))
        rho = np.hypot(p[:, 0], p[:, 1])
        r = self._r(th)
        s = np.where(rho > 1e-12, r / np.maximum(rho, 1e-12), 0.0)
        u = self.cx + p[:, 0] * s
        v = self.cy + p[:, 1] * s
        bad = th >= (math.pi / 2 if self.kind == "pinhole" else math.pi * 0.95)
        u = np.where(bad, np.nan, u)
        v = np.where(bad, np.nan, v)
        return np.stack([u, v], axis=1)


class OpenCVLens:
    """A lens from calib/calibrate_fisheye.py on the Pi (its intrinsics.json).

    Same interface as Lens, so the estimator does not care which it gets.
    "pinhole" is OpenCV's radial and tangential model (right for the OV5647
    M12 90 deg); "fisheye" is OpenCV's equidistant model (the 160 deg class).
    """

    def __init__(self, calib):
        import cv2  # noqa: F401  (only needed for real cameras)
        self.kind = calib["model"]
        self.width = int(calib["width"])
        self.height = int(calib["height"])
        self.K = np.array([[calib["fx"], 0, calib["cx"]],
                           [0, calib["fy"], calib["cy"]],
                           [0, 0, 1]], dtype=np.float64)
        self.D = np.asarray(calib["dist"], dtype=np.float64).reshape(-1, 1)

    @classmethod
    def from_json(cls, path):
        import json
        with open(path) as f:
            return cls(json.load(f))

    def scaled(self, width, height):
        """The same lens at another capture size (same field of view)."""
        sx, sy = width / self.width, height / self.height
        c = {"model": self.kind, "width": width, "height": height,
             "fx": self.K[0, 0] * sx, "fy": self.K[1, 1] * sy,
             "cx": self.K[0, 2] * sx, "cy": self.K[1, 2] * sy,
             "dist": self.D.ravel().tolist()}
        return OpenCVLens(c)

    def pixel_to_ray(self, uv):
        import cv2
        pts = np.atleast_2d(np.asarray(uv, dtype=np.float64)).reshape(-1, 1, 2)
        if self.kind == "fisheye":
            n = cv2.fisheye.undistortPoints(pts, self.K, self.D[:4]).reshape(-1, 2)
        else:
            n = cv2.undistortPoints(pts, self.K, self.D).reshape(-1, 2)
        r = np.concatenate([n, np.ones((len(n), 1))], axis=1)
        return r / np.linalg.norm(r, axis=1, keepdims=True)

    def ray_to_pixel(self, xyz):
        import cv2
        p = np.atleast_2d(np.asarray(xyz, dtype=np.float64)).reshape(-1, 1, 3)
        z = np.zeros(3)
        if self.kind == "fisheye":
            out, _ = cv2.fisheye.projectPoints(p, z, z, self.K, self.D[:4])
        else:
            out, _ = cv2.projectPoints(p, z, z, self.K, self.D)
        return out.reshape(-1, 2)
