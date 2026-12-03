"""Range and bearing to the capsule from one detection box.

The detector only ever answers "where in the image". Everything after that is
geometry in angle space, through the calibrated lens, so a camera swap means
recalibrating the lens, never retraining.

Two independent range estimates:

  size    The capsule is round seen from above, so the left and right edges of
          its silhouette are the two tangent lines to its widest circle (the
          22 cm rim). Seen from a point at horizontal distance rho, those
          tangents sit at azimuths +-asin(R / rho) around the axis, exactly,
          at any camera height. So rho = R / sin(half the azimuth spread), and
          the bearing is the middle of the spread. Pitch barely matters.

  ground  The bottom of the box is where the heat shield's nose meets the
          floor. Knowing the lens height above the floor, the depression
          angle to that point gives its distance. With the lens only 10 to 20
          cm up, the angle is small, so this one is very sensitive to pitch
          (0.5 deg of pitch error at 3 m is about 25% range error). It is a
          cross check, and the fallback when the size estimate is unusable
          (box cut off by the frame edge).

The fused range weights each by its expected variance.

Frames: the camera frame is OpenCV's (x right, y down, z forward). The level
frame is X right, Y forward along the rover heading, Z up.
"""

import math

import numpy as np

from . import capsule as C


def mount_rotation(pitch_deg=0.0, roll_deg=0.0):
    """Level frame from OpenCV camera frame, for a camera pitched (+ up) and
    rolled (+ clockwise as the camera sees it). Matches sim/render.py."""
    def rx(a):
        c, s = math.cos(a), math.sin(a)
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])

    def ry(a):
        c, s = math.cos(a), math.sin(a)
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

    blender_from_cv = np.diag([1.0, -1.0, -1.0])
    world_from_blender = (ry(math.radians(roll_deg)) @ rx(math.radians(pitch_deg))
                          @ rx(math.radians(90.0)))
    return world_from_blender @ blender_from_cv


class Estimator:
    def __init__(self, lens, height_m, pitch_deg=0.0, roll_deg=0.0,
                 radius_m=C.R, nose_r_m=C.R_NOSE,
                 px_sigma=1.0, pitch_sigma_deg=0.5):
        self.lens = lens
        self.h = height_m
        self.R = mount_rotation(pitch_deg, roll_deg)
        self.radius = radius_m
        self.nose_r = nose_r_m
        self.px_sigma = px_sigma
        self.pitch_sigma = math.radians(pitch_sigma_deg)

    def _level_rays(self, uv):
        rays = self.lens.pixel_to_ray(np.asarray(uv, dtype=np.float64))
        return rays @ self.R.T

    def estimate(self, bbox):
        x1, y1, x2, y2 = [float(v) for v in bbox]
        W, H = self.lens.width, self.lens.height
        ym = 0.5 * (y1 + y2)
        xm = 0.5 * (x1 + x2)
        d = self._level_rays([(x1, ym), (x2, ym), (xm, y2), (xm + 1.0, ym)])
        az = np.arctan2(d[:, 0], d[:, 1])
        az_l, az_r = az[0], az[1]
        bearing = 0.5 * (az_l + az_r)
        out = {"bearing_deg": math.degrees(bearing)}

        cut = x1 <= 1 or x2 >= W - 1 or y1 <= 1 or y2 >= H - 1
        out["truncated"] = bool(cut)

        # size: tangent geometry on the widest circle
        half = 0.5 * (az_r - az_l)
        rad_per_px = abs(az[3] - 0.5 * (az_l + az_r))   # local azimuth per pixel
        if half > 1e-6 and not (x1 <= 1 or x2 >= W - 1):
            s = math.sin(min(half, math.pi / 2 - 1e-6))
            rho_s = self.radius / s
            # d rho / d half = -R cos/sin^2; half moves by about px_sigma/sqrt2 px
            sig_half = self.px_sigma * rad_per_px / math.sqrt(2.0)
            sig_s = self.radius * math.cos(half) / s ** 2 * sig_half
            out["range_size_m"] = rho_s
            out["sigma_size_m"] = sig_s
        # ground: depression to the nose contact point
        dz = d[2]
        horiz = math.hypot(dz[0], dz[1])
        dep = math.atan2(-dz[2], horiz)
        if dep > 1e-4:
            rho_g = self.h / math.tan(dep) + self.nose_r
            sig_dep = math.hypot(self.pitch_sigma, self.px_sigma * rad_per_px)
            sig_g = self.h / math.sin(dep) ** 2 * sig_dep
            out["range_ground_m"] = rho_g
            out["sigma_ground_m"] = sig_g

        ests = [(out["range_size_m"], out["sigma_size_m"])] if "range_size_m" in out else []
        if "range_ground_m" in out:
            ests.append((out["range_ground_m"], out["sigma_ground_m"]))
        if ests:
            w = np.array([1.0 / max(s, 1e-6) ** 2 for _, s in ests])
            r = np.array([v for v, _ in ests])
            out["range_m"] = float((w * r).sum() / w.sum())
            out["sigma_m"] = float(1.0 / math.sqrt(w.sum()))
        return out
