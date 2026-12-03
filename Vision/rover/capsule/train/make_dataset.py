#!/usr/bin/env python3
"""Build the YOLO dataset from finished frames.

Splits are fixed by frame index (5% test, 5% val, rest train) so the test set
never leaks into training however many frames get added later.

Each training frame is used twice:
  whole   the full frame, which YOLO shrinks to 512 exactly like the Pi does
  crop    a 512 x 512 window at full resolution around the capsule (or an
          empty one), so small far away capsules are seen at the scale a
          tiled or zoomed pass would see them

A capsule under 3 px wide or tall is too small to call either way, so frames
where it is present but that small are left out of training rather than
taught as empty.

    ./.venv/bin/python train/make_dataset.py
"""

import argparse
import json
import os
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "eval"))
from evaluate import split_of  # noqa: E402

CROP = 512


def yolo_line(box, W, H):
    x1, y1, x2, y2 = box
    return "0 {:.6f} {:.6f} {:.6f} {:.6f}\n".format(
        (x1 + x2) / 2 / W, (y1 + y2) / 2 / H, (x2 - x1) / W, (y2 - y1) / H)


def window(rng, a, b, size):
    """Random crop origin that keeps [a, b) inside the crop."""
    lo = max(0, b - CROP + 4)
    hi = min(size - CROP, a - 4)
    if lo > hi:
        return int(np.clip(a, 0, size - CROP))
    return int(rng.integers(lo, hi + 1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", default="data/frames")
    ap.add_argument("--out", default="data/yolo")
    ap.add_argument("--no-crops", action="store_true")
    args = ap.parse_args()
    frames = REPO / args.frames
    out = REPO / args.out
    if out.exists():
        shutil.rmtree(out)
    for sp in ("train", "val"):
        (out / "images" / sp).mkdir(parents=True)
        (out / "labels" / sp).mkdir(parents=True)
    rng = np.random.default_rng(5)
    counts = {"train": 0, "val": 0, "crops": 0, "skipped_tiny": 0, "empty": 0}

    for p in sorted((frames / "meta").glob("*.json")):
        m = json.loads(p.read_text())
        sp = split_of(m["index"])
        if sp == "test":
            continue
        lab = m.get("label")
        present = m["capsule"]["present"]
        if present and lab is not None and lab["tiny"]:
            counts["skipped_tiny"] += 1
            continue
        src = frames / "images" / m["image"]
        W, H = m["lens"]["width"], m["lens"]["height"]
        stem = "{:06d}".format(m["index"])
        os.symlink(src, out / "images" / sp / (stem + ".jpg"))
        txt = yolo_line(lab["bbox"], W, H) if lab else ""
        (out / "labels" / sp / (stem + ".txt")).write_text(txt)
        counts[sp] += 1
        counts["empty"] += txt == ""

        if sp != "train" or args.no_crops or W <= CROP or H <= CROP:
            continue
        if lab:
            x1, y1, x2, y2 = lab["bbox"]
            if (x2 - x1) > CROP * 0.8 or (y2 - y1) > CROP * 0.8:
                continue
            cx0 = window(rng, x1, x2, W)
            cy0 = window(rng, y1, y2, H)
        elif rng.random() < 0.5:
            cx0 = int(rng.integers(0, W - CROP + 1))
            cy0 = int(rng.integers(max(0, H // 2 - CROP // 2), H - CROP + 1))
        else:
            continue
        img = cv2.imread(str(src))
        crop = img[cy0:cy0 + CROP, cx0:cx0 + CROP]
        name = stem + "_c"
        cv2.imwrite(str(out / "images" / "train" / (name + ".jpg")), crop,
                    [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        line = ""
        if lab:
            bx = [max(x1 - cx0, 0), max(y1 - cy0, 0), min(x2 - cx0, CROP), min(y2 - cy0, CROP)]
            if bx[2] - bx[0] >= 3 and bx[3] - bx[1] >= 3:
                line = yolo_line(bx, CROP, CROP)
        (out / "labels" / "train" / (name + ".txt")).write_text(line)
        counts["crops"] += 1

    (out / "capsule.yaml").write_text(
        "path: {}\ntrain: images/train\nval: images/val\nnames:\n  0: capsule\n".format(out))
    print(json.dumps(counts))
    return 0


if __name__ == "__main__":
    sys.exit(main())
