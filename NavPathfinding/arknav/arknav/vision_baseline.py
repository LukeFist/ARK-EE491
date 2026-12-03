"""What a Vision reading means: listen to L1 for a while and summarise it.

Put the capsule somewhere known (or nowhere), run this for 20 s, and it prints
how often a frame had a capsule, the confidence spread, and the range and
bearing Vision reported against the truth you give. Every run appends one row
to vision_baseline.csv, so the confidence threshold can be set from the rows,
and every frame to vision_frames.jsonl, so the track rule can be replayed on them.

    python3 -m arknav.vision_baseline "3 m ahead" --range 3 --bearing 0
    python3 -m arknav.vision_baseline "no capsule, cluttered room"
    python3 -m arknav.vision_baseline "5 m, 30 right" --range 5 --bearing 30 --seconds 30

It binds the L1 port itself, so the helm must not be running with --vision on
the same port. To run both, have the viewer send to two ports
(`--udp 127.0.0.1:5005,127.0.0.1:5007`) and give this one `--port 5007`.
"""

import argparse
import csv
import json
import math
import statistics
import time
from pathlib import Path

from arknav.guidance import wrap180
from arknav.vision import L1_PORT, VisionLink

COLUMNS = ["when", "label", "true_range_m", "true_bearing_deg", "seconds", "frames", "fps",
           "frames_with_capsule", "hit_rate", "edge", "zoom", "conf_min", "conf_p10",
           "conf_median", "conf_max", "range_median", "range_p10", "range_p90", "range_err_pct",
           "bearing_median", "bearing_p10", "bearing_p90", "bearing_err_deg", "latency_median_s"]


def pct(xs, q):
    xs = sorted(xs)
    if not xs:
        return None
    i = (len(xs) - 1) * q
    lo, hi = math.floor(i), math.ceil(i)
    return xs[lo] + (xs[hi] - xs[lo]) * (i - lo)


def summarise(messages, seconds, true_range=None, true_bearing=None):
    """messages: [(received wall, t_wall, frame_id, [Detection])] as VisionLink collects them."""
    frames = len(messages)
    caps = []                     # the best capsule detection of each frame that had one
    latency = []
    for got, t_wall, _, dets in messages:
        latency.append(got - t_wall)
        c = [d for d in dets if d.cls == "capsule"]
        if c:
            caps.append(max(c, key=lambda d: d.confidence))
    conf = [d.confidence for d in caps]
    rng = [d.range_m for d in caps if d.range_m is not None]
    brg = [d.bearing_rel_deg for d in caps]
    out = {
        "seconds": seconds, "frames": frames, "fps": frames / seconds if seconds else None,
        "frames_with_capsule": len(caps), "hit_rate": len(caps) / frames if frames else None,
        "edge": sum(d.range_m is None for d in caps), "zoom": sum(d.zoom for d in caps),
        "conf_min": min(conf) if conf else None, "conf_p10": pct(conf, 0.1),
        "conf_median": pct(conf, 0.5), "conf_max": max(conf) if conf else None,
        "range_median": pct(rng, 0.5), "range_p10": pct(rng, 0.1), "range_p90": pct(rng, 0.9),
        "bearing_median": pct(brg, 0.5), "bearing_p10": pct(brg, 0.1), "bearing_p90": pct(brg, 0.9),
        "latency_median_s": statistics.median(latency) if latency else None,
        "range_err_pct": None, "bearing_err_deg": None,
    }
    if true_range and out["range_median"] is not None:
        out["range_err_pct"] = 100.0 * (out["range_median"] - true_range) / true_range
    if true_bearing is not None and out["bearing_median"] is not None:
        out["bearing_err_deg"] = wrap180(out["bearing_median"] - true_bearing)
    return out


def show(label, s):
    f = lambda v, d=2: "none" if v is None else f"{v:.{d}f}"
    print(f"{label}: {s['frames']} frames in {s['seconds']:.0f} s ({f(s['fps'], 1)} fps), "
          f"capsule in {s['frames_with_capsule']} ({f(None if s['hit_rate'] is None else 100 * s['hit_rate'], 0)}%), "
          f"{s['edge']} at the edge, {s['zoom']} by zoom")
    if s["frames_with_capsule"]:
        print(f"  confidence  min {f(s['conf_min'])}  p10 {f(s['conf_p10'])}  median {f(s['conf_median'])}"
              f"  max {f(s['conf_max'])}")
        print(f"  range       median {f(s['range_median'])} m  p10 to p90 {f(s['range_p10'])} to "
              f"{f(s['range_p90'])} m" + ("" if s["range_err_pct"] is None else
                                          f"  error {s['range_err_pct']:+.1f}%"))
        print(f"  bearing     median {f(s['bearing_median'], 1)}  p10 to p90 {f(s['bearing_p10'], 1)} to "
              f"{f(s['bearing_p90'], 1)} deg (+ starboard)" + ("" if s["bearing_err_deg"] is None else
                                                              f"  error {s['bearing_err_deg']:+.1f} deg"))
    print(f"  latency     median {f(s['latency_median_s'], 3)} s, frame capture to arrival")


def main():
    ap = argparse.ArgumentParser(description="Summarise Vision's L1 detections against a known capsule position.")
    ap.add_argument("label", help="what the scene is, e.g. '3 m ahead' or 'no capsule'")
    ap.add_argument("--range", type=float, metavar="M", help="true distance to the capsule, metres")
    ap.add_argument("--bearing", type=float, metavar="DEG", help="true bearing from the bow, + starboard")
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--port", type=int, default=L1_PORT)
    ap.add_argument("--out", default="vision_baseline.csv")
    ap.add_argument("--frames", default="vision_frames.jsonl", help="every frame, one JSON line each")
    args = ap.parse_args()

    link = VisionLink(args.port)
    messages = []
    print(f"listening on UDP {args.port} for {args.seconds:.0f} s ...", flush=True)
    end = time.monotonic() + args.seconds
    wall_minus_mono = time.time() - time.monotonic()
    while time.monotonic() < end:
        time.sleep(0.2)
        for got, t_wall, fid, dets in link.pop():
            messages.append((got + wall_minus_mono, t_wall, fid, dets))
    link.close()
    if not messages:
        print(f"nothing arrived on UDP {args.port}: is the viewer running with --udp?")
        raise SystemExit(1)
    s = summarise(messages, args.seconds, args.range, args.bearing)
    show(args.label, s)
    path = Path(args.out)
    new = not path.exists()
    with path.open("a", newline="") as fh:
        w = csv.writer(fh)
        if new:
            w.writerow(COLUMNS)
        row = dict(s, when=time.strftime("%Y-%m-%d %H:%M:%S"), label=args.label,
                   true_range_m=args.range, true_bearing_deg=args.bearing)
        w.writerow(["" if row[c] is None else round(row[c], 4) if isinstance(row[c], float) else row[c]
                    for c in COLUMNS])
    run = time.strftime("%Y%m%d-%H%M%S")
    with Path(args.frames).open("a") as fh:
        for got, t_wall, fid, dets in messages:
            fh.write(json.dumps({"run": run, "label": args.label, "true_range_m": args.range,
                                 "true_bearing_deg": args.bearing, "got": round(got, 3),
                                 "t_wall": t_wall, "frame_id": fid,
                                 "detections": [vars(d) for d in dets]}) + "\n")
    print(f"appended to {path} and {args.frames}")


if __name__ == "__main__":
    main()
