"""How tightly the GPS fixes cluster while the vessel sits still: precision, not accuracy.

Reads a helm CSV (helm --l4 logs every fix), keeps the last N seconds, keeps
each new fix once, and reports: the centre (mean) of the fixes, the two
fixes farthest apart and half that distance, and the median and 95% distance
from the centre. Writes a map of every fix. Accuracy would need a point whose
true position is known; this only says how much the fix wanders.

    python3 -m arknav.gps_spread helm_20261105-210811.csv --seconds 60 --png spread.png
"""

import argparse
import csv
import itertools
import math
import statistics

from arknav.frames import latlon_to_local

M_TO_FT = 3.28084


def load_fixes(path, seconds=None):
    rows = [r for r in csv.DictReader(open(path)) if r.get("gps_lat")]
    if not rows:
        return []
    t_end = float(rows[-1]["t"])
    fixes, last = [], None
    for r in rows:
        t = float(r["t"])
        if seconds is not None and t < t_end - seconds:
            continue
        key = (r["gps_lat"], r["gps_lon"])
        if key == last:
            continue                      # the same fix seen on another tick
        last = key
        acc = float(r["gps_accuracy"]) if r.get("gps_accuracy") else None
        fixes.append((t, float(r["gps_lat"]), float(r["gps_lon"]), acc))
    return fixes


def spread(fixes):
    lat0 = statistics.mean(f[1] for f in fixes)
    lon0 = statistics.mean(f[2] for f in fixes)
    pts = [latlon_to_local(f[1], f[2], lat0, lon0) for f in fixes]
    d = sorted(math.hypot(x, y) for x, y in pts)
    far = max(itertools.combinations(range(len(pts)), 2),
              key=lambda ij: math.dist(pts[ij[0]], pts[ij[1]]), default=None)
    far_m = math.dist(pts[far[0]], pts[far[1]]) if far else 0.0
    accs = [f[3] for f in fixes if f[3] is not None]
    return {"n": len(fixes), "seconds": fixes[-1][0] - fixes[0][0], "centre": (lat0, lon0),
            "pts": pts, "far": far, "far_m": far_m, "half_far_m": far_m / 2,
            "median_m": statistics.median(d), "p95_m": d[min(len(d) - 1, int(0.95 * len(d)))],
            "reported_accuracy_m": statistics.median(accs) if accs else None}


def report(s):
    ft = lambda m: f"{m:.1f} m ({m * M_TO_FT:.0f} ft)"
    lines = [f"{s['n']} fixes over {s['seconds']:.0f} s",
             f"centre {s['centre'][0]:.6f}, {s['centre'][1]:.6f}",
             f"farthest two apart {ft(s['far_m'])}, half of that {ft(s['half_far_m'])}",
             f"half the fixes within {ft(s['median_m'])} of the centre, 95% within {ft(s['p95_m'])}"]
    if s["reported_accuracy_m"] is not None:
        lines.append(f"GPS's own accuracy figure (median) {ft(s['reported_accuracy_m'])}")
    return "\n".join(lines)


def plot(s, path, title=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    xs = [p[0] for p in s["pts"]]
    ys = [p[1] for p in s["pts"]]
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.plot(xs, ys, color="#bbbbbb", lw=0.6, zorder=1)
    ax.scatter(xs, ys, c=range(len(xs)), cmap="viridis", s=18, zorder=2, label="fix (dark first, yellow last)")
    ax.scatter([0], [0], marker="+", s=200, color="black", zorder=3, label="centre (mean)")
    if s["far"]:
        i, j = s["far"]
        ax.plot([xs[i], xs[j]], [ys[i], ys[j]], color="#d62728", lw=1.5, zorder=3,
                label=f"farthest two, {s['far_m']:.1f} m apart")
    for r, style, lab in ((s["half_far_m"], "--", "half of that"), (s["p95_m"], ":", "95% of fixes")):
        ax.add_patch(plt.Circle((0, 0), r, fill=False, ls=style, color="#d62728", label=f"{lab}, {r:.1f} m"))
    ax.set_aspect("equal")
    lim = max(s["far_m"], 1.0) * 0.75
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_xlabel("metres east of the centre")
    ax.set_ylabel("metres north of the centre")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)
    ax.set_title(title or f"{s['n']} GPS fixes over {s['seconds']:.0f} s, rover still")
    fig.tight_layout()
    fig.savefig(path, dpi=130)


def main():
    ap = argparse.ArgumentParser(description="How much the GPS fix wanders while still.")
    ap.add_argument("csv", help="helm CSV written with --l4")
    ap.add_argument("--seconds", type=float, help="only the last this many seconds")
    ap.add_argument("--png", help="write a map of every fix here")
    args = ap.parse_args()
    fixes = load_fixes(args.csv, args.seconds)
    if len(fixes) < 2:
        raise SystemExit("fewer than two fixes in that window")
    s = spread(fixes)
    print(report(s))
    if args.png:
        plot(s, args.png)
        print("map", args.png)


if __name__ == "__main__":
    main()
