#!/usr/bin/env python3
"""Turn rendered EXRs into what the rover's camera would have saved.

A render is too clean: perfect exposure, no noise, no Bayer pattern, no JPEG.
The detector must never learn that "clean" means "synthetic", so every frame
goes through a randomised camera: haze, white balance error, auto exposure,
Bayer mosaic with shot and read noise, demosaic, lens blur, vignetting,
colour fringing, rover shake, ISP sharpening, tone curve, JPEG.

Labels come from the object index pass, so they are exact to the pixel.

    ./.venv/bin/python sim/finish.py data/raw/b000 --out data/frames
    ./.venv/bin/python sim/finish.py data/raw/b000 --out data/frames --delete-exr

Writes out/images/NNNNNN.jpg and out/meta/NNNNNN.json (the render parameters
plus the label and the camera settings used).
"""

import argparse
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np
import OpenEXR

IDX_CAPSULE, IDX_ROVER = 1, 3
TINY_PX = 3          # a box narrower or shorter than this is not labelled


def read_exr(path):
    f = OpenEXR.File(str(path))
    ch = {}
    for part in f.parts:
        ch.update(part.channels)
    rgb = ch["ViewLayer.Combined"].pixels[..., :3].astype(np.float32)
    depth = ch["ViewLayer.Depth.Z"].pixels.astype(np.float32)
    index = np.rint(ch["ViewLayer.Object Index.X"].pixels).astype(np.int16)
    return np.nan_to_num(np.maximum(rgb, 0.0)), depth, index


def label_from_mask(mask):
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return None
    H, W = mask.shape
    x1, x2 = int(xs.min()), int(xs.max()) + 1
    y1, y2 = int(ys.min()), int(ys.max()) + 1
    return {"bbox": [x1, y1, x2, y2], "visible_px": int(len(xs)),
            "truncated": bool(x1 <= 0 or y1 <= 0 or x2 >= W or y2 >= H),
            "tiny": bool((x2 - x1) < TINY_PX or (y2 - y1) < TINY_PX)}


def camera(rgb, depth, rng, outdoor):
    """Linear scene radiance to an 8 bit sRGB frame. Returns (img, settings)."""
    H, W, _ = rgb.shape
    s = {}
    img = rgb.copy()

    # haze, outdoors only, and never on the sky itself
    if outdoor and rng.random() < 0.3:
        beta = float(math.exp(rng.uniform(math.log(0.002), math.log(0.03))))
        finite = depth < 1e4
        sky = img[~finite]
        air = sky.mean(0) if len(sky) > 100 else img.reshape(-1, 3).mean(0)
        t = np.exp(-beta * np.where(finite, depth, 0.0))[..., None]
        img = np.where(finite[..., None], img * t + air * (1 - t), img)
        s["haze_beta"] = beta

    wb = np.exp(rng.normal(0, 0.06, 3)).astype(np.float32)
    img = img * wb
    s["wb"] = wb.round(3).tolist()

    # auto exposure: centre weighted log average to mid grey, plus AE error
    y = 0.2126 * img[..., 0] + 0.7152 * img[..., 1] + 0.0722 * img[..., 2]
    yy, xx = np.mgrid[0:H, 0:W]
    wgt = np.exp(-(((xx - W / 2) / (0.45 * W)) ** 2 + ((yy - H / 2) / (0.45 * H)) ** 2))
    logavg = float(np.exp((wgt * np.log(y + 1e-4)).sum() / wgt.sum()))
    ev = float(np.clip(rng.normal(0, 0.6), -2.0, 2.0))
    k = 0.18 / max(logavg, 1e-6) * 2.0 ** ev
    img = img * k
    s["ev_error"] = ev

    # Bayer mosaic (OV5647 is GBRG), noise on the raw values, then demosaic
    raw = np.empty((H, W), np.float32)
    raw[0::2, 0::2] = img[0::2, 0::2, 1]   # G
    raw[0::2, 1::2] = img[0::2, 1::2, 2]   # B
    raw[1::2, 0::2] = img[1::2, 0::2, 0]   # R
    raw[1::2, 1::2] = img[1::2, 1::2, 1]   # G
    dark = logavg * k < 0.12 or rng.random() < 0.2
    q = float(math.exp(rng.uniform(math.log(2e-4), math.log(6e-3 if dark else 1.5e-3))))
    read = float(math.exp(rng.uniform(math.log(5e-4), math.log(4e-3))))
    raw = raw + rng.normal(0, 1, raw.shape).astype(np.float32) * np.sqrt(np.clip(raw, 0, None) * q + read ** 2)
    raw16 = (np.clip(raw, 0, 1) * 65535).astype(np.uint16)
    # OpenCV names Bayer layouts one pixel off the usual convention: its "GR"
    # code is what decodes this GBRG mosaic (checked, "GB" swaps red and blue)
    code = cv2.COLOR_BayerGR2RGB_EA if rng.random() < 0.5 else cv2.COLOR_BayerGR2RGB
    img = cv2.cvtColor(raw16, code).astype(np.float32) / 65535.0
    s["shot_q"], s["read"] = q, read

    # lens: blur, vignetting, lateral colour
    sig = float(rng.uniform(0.0, 1.3))
    if sig > 0.25:
        img = cv2.GaussianBlur(img, (0, 0), sig)
    vig = float(rng.uniform(0.0, 0.45))
    r2 = ((xx - W / 2) ** 2 + (yy - H / 2) ** 2) / ((W / 2) ** 2 + (H / 2) ** 2)
    img = img * (1.0 - vig * r2)[..., None].astype(np.float32)
    ca = float(rng.uniform(0.0, 0.0015))
    if ca > 2e-4:
        for c, sc in ((0, 1 + ca), (2, 1 - ca)):
            M = np.float32([[sc, 0, (1 - sc) * W / 2], [0, sc, (1 - sc) * H / 2]])
            img[..., c] = cv2.warpAffine(img[..., c], M, (W, H), flags=cv2.INTER_LINEAR,
                                         borderMode=cv2.BORDER_REFLECT)
    s["blur_sigma"], s["vignette"], s["lateral_ca"] = sig, vig, ca

    # rover shake
    if rng.random() < 0.2:
        n = int(rng.integers(3, 11))
        ang = float(rng.uniform(0, math.pi))
        kern = np.zeros((n, n), np.float32)
        c = (n - 1) / 2
        for t in np.linspace(-c, c, 4 * n):
            kern[int(round(c + t * math.sin(ang))), int(round(c + t * math.cos(ang)))] = 1
        img = cv2.filter2D(img, -1, kern / kern.sum())
        s["shake_px"] = n

    # ISP: tone curve, sharpening, 8 bit
    img = np.clip(img, 0, 1)
    img = np.where(img <= 0.0031308, 12.92 * img, 1.055 * np.power(img, 1 / 2.4) - 0.055)
    con = float(rng.uniform(0.0, 0.25))
    img = img + con * (img - 0.5) * (1 - np.abs(2 * img - 1))
    amt = float(rng.uniform(0.0, 0.9))
    if amt > 0.05:
        img = img + amt * (img - cv2.GaussianBlur(img, (0, 0), 1.2))
    img8 = (np.clip(img, 0, 1) * 255 + 0.5).astype(np.uint8)

    # occasionally captured smaller and scaled back up
    if rng.random() < 0.08:
        img8 = cv2.resize(cv2.resize(img8, (W // 2, H // 2), interpolation=cv2.INTER_AREA),
                          (W, H), interpolation=cv2.INTER_LINEAR)
        s["half_res"] = True
    s["jpeg_q"] = int(rng.integers(60, 96))
    s["contrast"], s["sharpen"] = con, amt
    return img8, s


def finish_one(job):
    js, out, delete = job
    exr = js.with_suffix(".exr")
    meta = json.loads(js.read_text())
    i = meta["index"]
    img_path = out / "images" / "{:06d}.jpg".format(i)
    meta_path = out / "meta" / "{:06d}.json".format(i)
    if meta_path.exists() and img_path.exists():
        return i, "skip"
    if not exr.exists():
        return i, "no exr"
    rgb, depth, index = read_exr(exr)
    rng = np.random.default_rng([meta["seed"], i, 7])
    outdoor = not (meta.get("room") or meta["world"].get("group") == "indoor")
    img8, cs = camera(rgb, depth, rng, outdoor)
    lab = label_from_mask(index == IDX_CAPSULE) if meta["capsule"]["present"] else None
    meta["label"] = lab
    meta["camsim"] = cs
    meta["image"] = img_path.name
    ok, buf = cv2.imencode(".jpg", cv2.cvtColor(img8, cv2.COLOR_RGB2BGR),
                           [int(cv2.IMWRITE_JPEG_QUALITY), cs["jpeg_q"]])
    img_path.write_bytes(buf.tobytes())
    meta_path.write_text(json.dumps(meta))
    if delete:
        exr.unlink()
    return i, "ok"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("raw", nargs="+", help="render folders holding NNNNNN.exr/json")
    ap.add_argument("--out", default="data/frames")
    ap.add_argument("--delete-exr", action="store_true")
    ap.add_argument("--workers", type=int, default=8)
    args = ap.parse_args()
    out = Path(args.out)
    (out / "images").mkdir(parents=True, exist_ok=True)
    (out / "meta").mkdir(parents=True, exist_ok=True)
    jobs = []
    for d in args.raw:
        jobs += [(p, out, args.delete_exr) for p in sorted(Path(d).glob("*.json"))]
    done = 0
    with Pool(args.workers) as pool:
        for i, status in pool.imap_unordered(finish_one, jobs, chunksize=4):
            done += status == "ok"
    print("finished {} of {} frames into {}".format(done, len(jobs), out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
