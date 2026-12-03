#!/usr/bin/env python3
"""Render and finish frames in chunks until --total exist.

Each chunk is a fresh Blender process, so newly downloaded assets get picked
up and a crash costs at most one chunk. Finishing a chunk (camera simulation,
labels) runs while the next chunk renders. Rerunning resumes: chunks whose
frames are all finished are skipped.

    ./.venv/bin/python sim/produce.py --total 12000
    tail -f data/produce.log
"""

import argparse
import shutil
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
PY = str(REPO / ".venv" / "bin" / "python")


def log(msg, fh):
    line = "{} {}".format(time.strftime("%H:%M:%S"), msg)
    print(line, flush=True)
    fh.write(line + "\n")
    fh.flush()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--total", type=int, default=12000)
    ap.add_argument("--first", type=int, default=0)
    ap.add_argument("--chunk", type=int, default=200)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="data/frames")
    ap.add_argument("--samples", type=int, default=24)
    args = ap.parse_args()

    out = REPO / args.out
    (out / "meta").mkdir(parents=True, exist_ok=True)
    raw_root = REPO / "data" / "raw"
    fh = open(REPO / "data" / "produce.log", "a")
    finishing = None

    for start in range(args.first, args.first + args.total, args.chunk):
        count = min(args.chunk, args.first + args.total - start)
        have = sum((out / "meta" / "{:06d}.json".format(i)).exists()
                   for i in range(start, start + count))
        raw = raw_root / "s{}_{:06d}".format(args.seed, start)
        if have == count:
            shutil.rmtree(raw, ignore_errors=True)    # left over from a stop
            continue
        t0 = time.time()
        r = subprocess.run(
            ["blender", "-b", "--factory-startup", "-P", str(REPO / "sim" / "render.py"),
             "--", "--out", str(raw), "--start", str(start), "--count", str(count),
             "--seed", str(args.seed), "--samples", str(args.samples)],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        n = len(list(raw.glob("*.json")))
        if r.returncode != 0 or n + have < count:
            tail = "\n".join(r.stdout.splitlines()[-15:])
            log("chunk {} rendered {}/{} exit {}\n{}".format(start, n, count, r.returncode, tail), fh)
        else:
            log("chunk {} rendered {} in {:.0f}s ({:.1f}s/frame)".format(
                start, n, time.time() - t0, (time.time() - t0) / max(n, 1)), fh)
        if finishing is not None:
            finishing[0].wait()
            shutil.rmtree(finishing[1], ignore_errors=True)
        finishing = (subprocess.Popen(
            [PY, str(REPO / "sim" / "finish.py"), str(raw), "--out", str(out),
             "--delete-exr", "--workers", "6"],
            stdout=fh, stderr=subprocess.STDOUT), raw)

    if finishing is not None:
        finishing[0].wait()
        shutil.rmtree(finishing[1], ignore_errors=True)
    done = len(list((out / "meta").glob("*.json")))
    log("done: {} finished frames in {}".format(done, out), fh)
    return 0


if __name__ == "__main__":
    sys.exit(main())
