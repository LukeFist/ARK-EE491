"""Learned range head: box angles in, range with an interval and a bearing out.

The geometric estimates in estimate.py are exact for an upright capsule, but a
capsule on its side makes the size estimate read 12 to 30% long or short, and
the ground estimate falls apart with half a degree of pitch error. Which cue
to trust depends on things the box itself shows (how tall it is against how
wide, whether it touches the frame edge, how far below the horizon it sits).
This head learns that weighting from simulated frames where the truth is
known exactly.

Its inputs are angles and the lens height, never pixels, so like the rest of
the estimator it survives a camera swap. It is a small MLP whose weights live
in an .npz file, run in plain numpy so the Pi needs nothing new installed.
Outputs: log range at the 10th, 50th and 90th percentile, and a bearing
correction in degrees relative to the middle of the box.
"""

import math

import numpy as np

FEATURES = ["log_rho_size", "log_rho_ground", "spread_deg", "el_top_deg",
            "el_bot_deg", "aspect", "height_m", "cut_left", "cut_right",
            "cut_top", "cut_bottom", "has_ground"]


def features(est_out, est, bbox):
    """One feature row from Estimator.estimate() output and the estimator."""
    x1, y1, x2, y2 = [float(v) for v in bbox]
    W, H = est.lens.width, est.lens.height
    xm = 0.5 * (x1 + x2)
    ym = 0.5 * (y1 + y2)
    d = est._level_rays([(x1, ym), (x2, ym), (xm, y1), (xm, y2)])
    az = np.arctan2(d[:, 0], d[:, 1])
    el = np.arctan2(d[:, 2], np.hypot(d[:, 0], d[:, 1]))
    spread = max(float(az[1] - az[0]), 1e-5)
    rs = est.radius / math.sin(min(spread / 2, 1.5))
    rg = est_out.get("range_ground_m")
    return np.array([
        math.log(rs),
        math.log(min(rg, 200.0)) if rg else math.log(rs),
        math.degrees(spread),
        math.degrees(el[2]),
        math.degrees(el[3]),
        float(el[2] - el[3]) / spread,
        est.h,
        float(x1 <= 1), float(x2 >= W - 1), float(y1 <= 1), float(y2 >= H - 1),
        float(rg is not None),
    ], dtype=np.float64)


class RangeHead:
    def __init__(self, path):
        z = np.load(path)
        self.mu, self.sd = z["mu"], z["sd"]
        self.layers = []
        k = 0
        while "W%d" % k in z:
            self.layers.append((z["W%d" % k], z["b%d" % k]))
            k += 1

    def predict(self, feats):
        x = (np.atleast_2d(feats) - self.mu) / self.sd
        for i, (W, b) in enumerate(self.layers):
            x = x @ W + b
            if i < len(self.layers) - 1:
                x = np.maximum(x, 0.0) + 0.01 * np.minimum(x, 0.0)   # leaky relu
        return x    # columns: log rho p10, p50, p90, bearing correction deg

    def apply(self, est_out, est, bbox):
        """Add range_head_m, its 10 to 90% interval and a corrected bearing."""
        f = features(est_out, est, bbox)
        p10, p50, p90, db = self.predict(f)[0]
        lo, mid, hi = sorted([p10, p50, p90])
        out = dict(est_out)
        out["range_head_m"] = float(math.exp(mid))
        out["range_head_p10_m"] = float(math.exp(lo))
        out["range_head_p90_m"] = float(math.exp(hi))
        out["bearing_head_deg"] = est_out["bearing_deg"] + float(db)
        return out
