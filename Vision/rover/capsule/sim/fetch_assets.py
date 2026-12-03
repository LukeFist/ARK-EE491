#!/usr/bin/env python3
"""Download the backgrounds and ground surfaces the renderer draws from.

Everything comes from Poly Haven (CC0, no attribution required), picked by
category so the mix covers where the rover will actually drive: campus
outdoors, parks, lab and hallway interiors, overcast and low sun, over floors,
concrete, asphalt, dirt, grass and gravel.

    ./.venv/bin/python sim/fetch_assets.py              # about 725 MB
    ./.venv/bin/python sim/fetch_assets.py --dry-run    # list, no download

Writes assets/manifest.json, which sim/render.py reads. Safe to rerun: files
already on disk with the right size are skipped.
"""

import argparse
import json
import random
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
ASSETS = REPO / "assets"
API = "https://api.polyhaven.com"
UA = {"User-Agent": "capsule-range/0.1 (UKY ARK senior design)"}

# (label, required categories, how many). Picked by popularity, then a
# seeded shuffle inside the top of each list, so reruns pick the same set.
HDRI_GROUPS = [
    ("urban", ["outdoor", "urban"], 16),
    ("nature", ["outdoor", "nature"], 8),
    ("indoor", ["indoor"], 0),        # hand picked below: labs, shops, halls
    ("overcast", ["overcast"], 6),
    ("low_sun", ["sunrise-sunset"], 6),
]
TEXTURE_GROUPS = [
    ("floor_indoor", ["floor", "indoor"], 8),
    ("concrete", ["concrete"], 6),
    ("asphalt", ["asphalt"], 5),
    ("terrain", ["terrain"], 6),
    ("gravel", ["gravel"], 3),
    ("cobblestone", ["cobblestone"], 2),
    ("tiles", ["tiles"], 3),
    ("wood_floor", ["floor", "wood"], 3),
]
TEXTURE_TAGS = []
# Hand picked where categories cannot separate them: interiors that look like
# a lab, shop or corridor rather than a photo studio, and real grass or leaf
# litter rather than thatch or aerial maps.
HDRI_IDS = [("indoor", i) for i in [
    "autoshop_01", "artist_workshop", "empty_warehouse_01", "machine_shop_02",
    "large_corridor", "skylit_garage", "aerodynamics_workshop",
    "small_empty_room_3", "peppermint_powerplant", "empty_play_room",
    "lebombo", "rostock_laage_airport", "lythwood_room", "adams_place_bridge"]]
TEXTURE_IDS = [("grass", i) for i in [
    "brown_mud_leaves_01", "forrest_ground_01", "leafy_grass", "grass_path_2",
    "sparse_grass", "grass_path_3", "withered_grass", "grass_ground",
    "grassy_cobblestone"]]
SKIP_TEXTURE_CATS = {"aerial", "wall", "roofing"}
TEX_MAPS = {"diff": "Diffuse", "nor_gl": "nor_gl", "rough": "Rough"}


def retry(fn, tries=5):
    """Campus Wi-Fi drops the odd TLS connection; try again before failing."""
    for k in range(tries):
        try:
            return fn()
        except (OSError, urllib.error.URLError) as exc:
            if k == tries - 1:
                raise
            print("  retry after {}".format(exc), flush=True)
            time.sleep(2 * (k + 1))


def get_json(url):
    out = subprocess.run(["curl", "-sSL", "--fail", "--retry", "8", "--retry-all-errors",
                          "--retry-delay", "2", "-m", "120", "-A", UA["User-Agent"], url],
                         check=True, capture_output=True).stdout
    return json.loads(out)


def download(url, dest, size=None):
    """curl, not urllib: urllib kept timing out mid file on the CDN, curl
    retries and resumes a partial file."""
    if dest.exists() and (size is None or dest.stat().st_size == size):
        return False
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_suffix(dest.suffix + ".part")
    subprocess.run(["curl", "-sSL", "--fail", "--retry", "8", "--retry-all-errors",
                    "--retry-delay", "2", "-C", "-", "-A", UA["User-Agent"],
                    "-o", str(tmp), url], check=True)
    tmp.rename(dest)
    return True


def pick(assets, need_cats, n, taken, rng, tag=None):
    pool = []
    for aid, a in assets.items():
        if aid in taken:
            continue
        cats = set(a.get("categories", []))
        if not all(c in cats for c in need_cats):
            continue
        if tag and tag not in a.get("tags", []) and tag not in aid:
            continue
        if "night" in cats or "studio" in cats or cats & SKIP_TEXTURE_CATS:
            continue
        pool.append((a.get("download_count", 0), aid))
    pool.sort(reverse=True)
    top = [aid for _, aid in pool[: max(n * 3, n)]]
    rng.shuffle(top)
    chosen = top[:n]
    taken.update(chosen)
    return chosen


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--res", default="2k")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    rng = random.Random(22)

    hdris = get_json(API + "/assets?t=hdris")
    textures = get_json(API + "/assets?t=textures")

    plan = {"hdris": [], "textures": []}
    taken = set()
    for label, cats, n in HDRI_GROUPS:
        for aid in pick(hdris, cats, n, taken, rng):
            plan["hdris"].append({"id": aid, "group": label,
                                  "categories": hdris[aid].get("categories", [])})
    for label, aid in HDRI_IDS:
        if aid in hdris and aid not in taken:
            taken.add(aid)
            plan["hdris"].append({"id": aid, "group": label,
                                  "categories": hdris[aid].get("categories", [])})
    taken = {aid for label, aid in TEXTURE_IDS}
    for label, aid in TEXTURE_IDS:
        if aid in textures:
            plan["textures"].append({"id": aid, "group": label})
    for label, cats, n in TEXTURE_GROUPS:
        for aid in pick(textures, cats, n, taken, rng):
            plan["textures"].append({"id": aid, "group": label})
    for label, tag, n in TEXTURE_TAGS:
        for aid in pick(textures, [], n, taken, rng, tag=tag):
            plan["textures"].append({"id": aid, "group": label})

    total = 0
    for h in plan["hdris"]:
        files = get_json(API + "/files/" + h["id"])
        f = files["hdri"][args.res]["hdr"]
        h["file"] = "hdris/{}_{}.hdr".format(h["id"], args.res)
        h["_url"], h["_size"] = f["url"], f["size"]
        total += f["size"]
    for t in plan["textures"]:
        files = get_json(API + "/files/" + t["id"])
        info = textures[t["id"]]
        t["dimensions_mm"] = info.get("dimensions")
        t["maps"] = {}
        for key, name in TEX_MAPS.items():
            if name not in files or args.res not in files[name]:
                continue
            f = files[name][args.res]["jpg"]
            rel = "textures/{}/{}_{}.jpg".format(t["id"], key, args.res)
            t["maps"][key] = rel
            t.setdefault("_dl", []).append((f["url"], rel, f["size"]))
            total += f["size"]

    print("{} HDRIs, {} ground textures, {:.0f} MB".format(
        len(plan["hdris"]), len(plan["textures"]), total / 1e6))
    for h in plan["hdris"]:
        print("  hdri    {:<10} {}".format(h["group"], h["id"]))
    for t in plan["textures"]:
        print("  texture {:<12} {:<34} {}".format(
            t["group"], t["id"], t.get("dimensions_mm")))
    if args.dry_run:
        return 0

    for h in plan["hdris"]:
        if download(h.pop("_url"), ASSETS / h["file"], h.pop("_size")):
            print("  got", h["file"], flush=True)
    for t in plan["textures"]:
        for url, rel, size in t.pop("_dl", []):
            if download(url, ASSETS / rel, size):
                print("  got", rel, flush=True)
    plan["textures"] = [t for t in plan["textures"] if "diff" in t["maps"]]
    (ASSETS / "manifest.json").write_text(json.dumps(plan, indent=1))
    print("wrote", ASSETS / "manifest.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
