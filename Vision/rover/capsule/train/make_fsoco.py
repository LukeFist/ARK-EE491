#!/usr/bin/env python3
"""Add FSOCO traffic cones to the YOLO dataset as class 1, "obstacle".

FSOCO (fsoco.github.io/fsoco-dataset, GPL-3.0) is 11,572 Formula Student
track photos in Supervisely format, with 220,862 cone boxes in five classes
(blue, yellow, small orange, large orange, unknown). All five become one
"obstacle" class: the model should learn the cone shape, not the colour,
because the rover camera has a strong blue and teal cast.

Every FSOCO image has a 140 px black border with the team logo in it. It is
cut off first, so the model never learns the logo.

Many FSOCO frames are very wide (2592 x 640). Shrunk whole to 512 their cones
would be a few pixels, so each picked frame gives one 4:3 window (the rover
camera's shape) placed at random over its cones, saved at most 1024 wide.

Images with orange cones are picked first (the demo cone is orange), then the
rest at random, and the val split holds out whole teams so it measures cones
from cameras the model never saw.

Close crops (--close-train / --close-val): FSOCO cones are small, median 2.8%
of the image height, so capsule_v2 found no cone at 0.5 m on the rover, where
it fills about half the frame (2026-11-10). These windows are sized around one
big cone so it fills 20 to 80% of the window height. The window is never
under 240 px tall, so nothing gets blown up from a few pixels.

    ./.venv/bin/python train/make_fsoco.py --zip data/fsoco/fsoco_bounding_boxes_train.zip
    ./.venv/bin/python train/make_fsoco.py --train 0 --val 0 --close-train 3000 --close-val 300
"""

import argparse
import io
import json
import sys
import zipfile
from pathlib import Path

import cv2
import numpy as np

REPO = Path(__file__).resolve().parents[1]
BORDER = 140
MAX_W = 1024
MIN_VIS = 0.5          # keep a clipped box only if half of it is still in the window
VAL_TEAMS = ("eufs", "ugent", "wfm")
CLOSE_FRAC = (0.2, 0.8)  # close crops: cone height / window height
CLOSE_MIN_H = 240        # px, smallest close window before resizing


def write_sample(out, sp, stem, img, boxes, x0, y0, cw, ch):
    """Save img[y0:y0+ch, x0:x0+cw] and its labels. Returns the box count."""
    crop = img[y0:y0 + ch, x0:x0 + cw]
    s = min(1.0, MAX_W / cw)
    if s < 1.0:
        crop = cv2.resize(crop, (int(cw * s), int(ch * s)), interpolation=cv2.INTER_AREA)
    lines = []
    for x1, y1, x2, y2 in boxes:
        a = max(x2 - x1, 1) * max(y2 - y1, 1)
        u1, v1 = max(x1 - x0, 0), max(y1 - y0, 0)
        u2, v2 = min(x2 - x0, cw), min(y2 - y0, ch)
        if u2 <= u1 or v2 <= v1 or (u2 - u1) * (v2 - v1) < MIN_VIS * a:
            continue
        lines.append("1 {:.6f} {:.6f} {:.6f} {:.6f}\n".format(
            (u1 + u2) / 2 / cw, (v1 + v2) / 2 / ch, (u2 - u1) / cw, (v2 - v1) / ch))
    cv2.imwrite(str(out / "images" / sp / (stem + ".jpg")), crop,
                [int(cv2.IMWRITE_JPEG_QUALITY), 92])
    (out / "labels" / sp / (stem + ".txt")).write_text("".join(lines))
    return len(lines)


def close_window(rng, bx, W, H):
    """A 4:3 window around one cone so it fills CLOSE_FRAC of the window
    height, or None if the cone is too small for a CLOSE_MIN_H window."""
    bw, bh = bx[2] - bx[0], bx[3] - bx[1]
    f_max = min(CLOSE_FRAC[1], bh / CLOSE_MIN_H)
    if f_max < CLOSE_FRAC[0]:
        return None
    ch = bh / rng.uniform(CLOSE_FRAC[0], f_max)
    ch = int(min(ch, H, W * 3 / 4))
    cw = int(round(ch * 4 / 3))
    if cw < bw:
        return None
    # anywhere that keeps the whole cone inside, then kept inside the image
    x0 = int(np.clip(rng.uniform(bx[2] - cw, bx[0]), 0, W - cw))
    y0 = int(np.clip(rng.uniform(bx[3] - ch, bx[1]), 0, H - ch))
    return x0, y0, cw, ch


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--zip", default="data/fsoco/fsoco_bounding_boxes_train.zip")
    ap.add_argument("--out", default="data/yolo2")
    ap.add_argument("--train", type=int, default=5000)
    ap.add_argument("--val", type=int, default=500)
    ap.add_argument("--close-train", type=int, default=0)
    ap.add_argument("--close-val", type=int, default=0)
    args = ap.parse_args()
    out = REPO / args.out
    rng = np.random.default_rng(7)
    zf = zipfile.ZipFile(REPO / args.zip)

    anns = sorted(n for n in zf.namelist() if "/ann/" in n and n.endswith(".json"))
    pool = {"train": ([], []), "val": ([], [])}       # (with orange, without)
    for n in anns:
        d = json.loads(zf.read(n))
        boxes, orange = [], False
        for o in d["objects"]:
            if o["geometryType"] != "rectangle":
                continue
            (x1, y1), (x2, y2) = o["points"]["exterior"]
            boxes.append((min(x1, x2) - BORDER, min(y1, y2) - BORDER,
                          max(x1, x2) - BORDER, max(y1, y2) - BORDER))
            orange |= "orange" in o["classTitle"]
        if not boxes:
            continue
        team = n.split("/")[0]
        sp = "val" if team in VAL_TEAMS else "train"
        item = (n.replace("/ann/", "/img/")[:-5], d["size"]["width"] - 2 * BORDER,
                d["size"]["height"] - 2 * BORDER, boxes)
        pool[sp][0 if orange else 1].append(item)

    counts = {}
    for sp, want in (("train", args.train), ("val", args.val)):
        with_or, without = pool[sp]
        rng.shuffle(with_or)
        rng.shuffle(without)
        picked = (with_or + without)[:want]
        (out / "images" / sp).mkdir(parents=True, exist_ok=True)
        (out / "labels" / sp).mkdir(parents=True, exist_ok=True)
        n_img = n_box = 0
        for i, (img_name, W, H, boxes) in enumerate(picked):
            raw = np.frombuffer(zf.read(img_name), np.uint8)
            img = cv2.imdecode(raw, cv2.IMREAD_COLOR)
            if img is None:
                continue
            img = img[BORDER:BORDER + H, BORDER:BORDER + W]
            H, W = img.shape[:2]
            cw = min(W, int(round(H * 4 / 3)))
            ch = min(H, int(round(cw * 3 / 4)))
            # window over a random cone, kept inside the image
            bx = boxes[rng.integers(len(boxes))]
            cx = (bx[0] + bx[2]) / 2 + rng.uniform(-0.3, 0.3) * cw
            cy = (bx[1] + bx[3]) / 2 + rng.uniform(-0.3, 0.3) * ch
            x0 = int(np.clip(cx - cw / 2, 0, W - cw))
            y0 = int(np.clip(cy - ch / 2, 0, H - ch))
            n_box += write_sample(out, sp, "fsoco_{}_{:05d}".format(sp, i),
                                  img, boxes, x0, y0, cw, ch)
            n_img += 1
        counts[sp] = {"images": n_img, "obstacle_boxes": n_box,
                      "with_orange_available": len(with_or), "total_available": len(with_or) + len(without)}

    # Close crops: one per image, around its biggest cone, orange images first.
    # Their own rng, so the far crops above stay the same whatever is asked here.
    crng = np.random.default_rng(11)
    for sp, want in (("train", args.close_train), ("val", args.close_val)):
        if want <= 0:
            continue
        with_or, without = pool[sp]
        cand = [list(p) for p in (with_or, without)]
        for c in cand:
            crng.shuffle(c)
        n_img = n_box = 0
        for img_name, W, H, boxes in cand[0] + cand[1]:
            if n_img >= want:
                break
            bx = max(boxes, key=lambda b: b[3] - b[1])
            win = close_window(crng, bx, W, H)
            if win is None:
                continue
            img = cv2.imdecode(np.frombuffer(zf.read(img_name), np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            img = img[BORDER:BORDER + H, BORDER:BORDER + W]
            if img.shape[:2] != (H, W):
                continue
            n_box += write_sample(out, sp, "fsoco_close_{}_{:05d}".format(sp, n_img),
                                  img, boxes, *win)
            n_img += 1
        counts["close_" + sp] = {"images": n_img, "obstacle_boxes": n_box}

    (out / "capsule_obstacle.yaml").write_text(
        "path: {}\ntrain: images/train\nval: images/val\nnames:\n  0: capsule\n  1: obstacle\n".format(out))
    print(json.dumps(counts))
    return 0


if __name__ == "__main__":
    sys.exit(main())
