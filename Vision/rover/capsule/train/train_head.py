#!/usr/bin/env python3
"""Train the learned range head (capsule_range/head.py) on simulated frames.

Every training box is perturbed the way the real system will be wrong: box
edges jitter like a detector's, and the mount pitch, roll and lens height the
estimator is told are off from the truth. So the head learns how far to trust
each cue under realistic calibration error, not under perfect knowledge.

With --boxes MODEL.pt it uses the trained detector's own boxes instead of the
mask boxes, which also teaches it the detector's habits.

    ./.venv/bin/python train/train_head.py
    ./.venv/bin/python train/train_head.py --boxes runs/v1/weights/best.pt
"""

import argparse
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
import torch

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "eval"))

from capsule_range.estimate import Estimator          # noqa: E402
from capsule_range.head import FEATURES, RangeHead, features  # noqa: E402
from capsule_range.lens import Lens                    # noqa: E402
from evaluate import BINS, load_frames                 # noqa: E402

QUANTS = (0.1, 0.5, 0.9)
PITCH_SIG, ROLL_SIG, H_SIG = 0.7, 0.5, 0.01


def samples(ms, reps, rng, det=None, frames=None):
    X, Y, info = [], [], []
    for m in ms:
        cap, lab = m["capsule"], m.get("label")
        if not cap["present"] or lab is None or lab["tiny"]:
            continue
        lens = Lens.from_meta(m["lens"])
        cam = m["camera"]
        if det is not None:
            box, _ = det(frames / "images" / m["image"], m)
            if box is None:
                continue
            boxes = [box]
        else:
            boxes = [lab["bbox"]]
        for k in range(reps):
            b = np.array(boxes[0], dtype=float)
            if det is None:
                size = max(b[2] - b[0], b[3] - b[1])
                b = b + rng.normal(0, 0.5 + 0.03 * size, 4)
                b[2] = max(b[2], b[0] + 1)
                b[3] = max(b[3], b[1] + 1)
                b = np.clip(b, 0, [lens.width, lens.height, lens.width, lens.height])
            est = Estimator(lens, cam["height_m"] + rng.normal(0, H_SIG),
                            cam["pitch_deg"] + rng.normal(0, PITCH_SIG),
                            cam["roll_deg"] + rng.normal(0, ROLL_SIG))
            out = est.estimate(b)
            X.append(features(out, est, b))
            Y.append([math.log(cap["range_m"]), cap["bearing_deg"] - out["bearing_deg"]])
            info.append({"range": cap["range_m"], "pose": cap["pose"], "out": out})
    return np.array(X), np.array(Y), info


def pinball(pred, y, q):
    e = y - pred
    return torch.mean(torch.maximum(q * e, (q - 1) * e))


def fit(X, Y, Xv, Yv, epochs, seed=0):
    torch.manual_seed(seed)
    mu, sd = X.mean(0), X.std(0) + 1e-6
    net = torch.nn.Sequential(
        torch.nn.Linear(X.shape[1], 96), torch.nn.LeakyReLU(0.01),
        torch.nn.Linear(96, 96), torch.nn.LeakyReLU(0.01),
        torch.nn.Linear(96, 4))
    opt = torch.optim.AdamW(net.parameters(), lr=2e-3, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, epochs)
    xt = torch.tensor((X - mu) / sd, dtype=torch.float32)
    yt = torch.tensor(Y, dtype=torch.float32)
    xv = torch.tensor((Xv - mu) / sd, dtype=torch.float32)
    yv = torch.tensor(Yv, dtype=torch.float32)

    def loss(p, y):
        l = sum(pinball(p[:, i], y[:, 0], q) for i, q in enumerate(QUANTS))
        return l + 0.02 * torch.nn.functional.huber_loss(p[:, 3], y[:, 1], delta=2.0)

    best, best_state = 1e9, None
    for ep in range(epochs):
        net.train()
        perm = torch.randperm(len(xt))
        for i in range(0, len(xt), 512):
            idx = perm[i:i + 512]
            opt.zero_grad()
            l = loss(net(xt[idx]), yt[idx])
            l.backward()
            opt.step()
        sched.step()
        net.eval()
        with torch.no_grad():
            lv = float(loss(net(xv), yv))
        if lv < best:
            best, best_state = lv, {k: v.clone() for k, v in net.state_dict().items()}
    net.load_state_dict(best_state)
    arrays = {"mu": mu, "sd": sd}
    lin = [m for m in net if isinstance(m, torch.nn.Linear)]
    for k, m in enumerate(lin):
        arrays["W%d" % k] = m.weight.detach().numpy().T.astype(np.float64)
        arrays["b%d" % k] = m.bias.detach().numpy().astype(np.float64)
    return arrays


def report(head, X, Y, info, title):
    P = head.predict(X)
    true = np.exp(Y[:, 0])
    rows = defaultdict(list)
    for i, inf in enumerate(info):
        a = inf["range"]
        b = next((f"{lo:g}-{hi:g} m" for lo, hi in zip(BINS[:-1], BINS[1:]) if a < hi), "far")
        o = inf["out"]
        e_head = 100 * abs(math.exp(P[i, 1]) - a) / a
        e_size = 100 * abs(o["range_size_m"] - a) / a if "range_size_m" in o else np.nan
        e_fused = 100 * abs(o["range_m"] - a) / a if "range_m" in o else np.nan
        inside = math.exp(min(P[i, 0], P[i, 2])) <= a <= math.exp(max(P[i, 0], P[i, 2]))
        be_geo = abs(Y[i, 1])
        be_head = abs(Y[i, 1] - P[i, 3])
        for key in (b, inf["pose"], "all"):
            rows[key].append((e_head, e_size, e_fused, inside, be_geo, be_head))
    print("\n" + title)
    print("{:>13} {:>5} {:>18} {:>18} {:>18} {:>8} {:>17}".format(
        "", "n", "head p50/p90 %", "size p50/p90 %", "fused p50/p90 %", "in 10-90", "bearing p90 geo/head"))
    order = [f"{lo:g}-{hi:g} m" for lo, hi in zip(BINS[:-1], BINS[1:])] + \
            ["upright", "inverted", "on_cone_side", "on_rim", "all"]
    for k in order:
        if k not in rows:
            continue
        r = np.array(rows[k], dtype=float)
        p = lambda c, q: np.nanpercentile(r[:, c], q)
        print("{:>13} {:>5} {:>8.1f} / {:>6.1f}  {:>8.1f} / {:>6.1f}  {:>8.1f} / {:>6.1f}  {:>7.0f}%  {:>7.2f} / {:>6.2f}".format(
            k, len(r), p(0, 50), p(0, 90), p(1, 50), p(1, 90), p(2, 50), p(2, 90),
            100 * r[:, 3].mean(), p(4, 90), p(5, 90)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", default="data/frames")
    ap.add_argument("--boxes", default="truth")
    ap.add_argument("--reps", type=int, default=8)
    ap.add_argument("--epochs", type=int, default=150)
    ap.add_argument("--out", default="models/range_head.npz")
    args = ap.parse_args()
    frames = REPO / args.frames
    rng = np.random.default_rng(1)
    det = None
    if args.boxes != "truth":
        from evaluate import detector
        det = detector(args.boxes, 512, 0.25)

    tr = load_frames(frames, "train")
    va = load_frames(frames, "val")
    te = load_frames(frames, "test")
    X, Y, _ = samples(tr, args.reps if det is None else 1, rng, det, frames)
    Xv, Yv, iv = samples(va, 1, np.random.default_rng(2), det, frames)
    Xt, Yt, it = samples(te, 1, np.random.default_rng(3), det, frames)
    print("train {} rows, val {}, test {}; features {}".format(len(X), len(Xv), len(Xt), FEATURES))
    arrays = fit(X, Y, Xv, Yv, args.epochs)
    out = REPO / args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez(out, **arrays)
    head = RangeHead(out)
    report(head, Xt, Yt, it, "TEST frames, with pitch error {} deg, roll {} deg, height {} m, box jitter".format(
        PITCH_SIG, ROLL_SIG, H_SIG))
    print("\nwrote", out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
