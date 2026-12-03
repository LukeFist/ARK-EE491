#!/usr/bin/env python3
"""Progress of a detector training run, read from its log and results.csv.

    python3 train/progress.py v1             one summary (what ./status.sh prints)
    python3 train/progress.py v1 --watch     every epoch so far, then a live line
                                             a minute until training ends (./watch.sh)
"""

import argparse
import csv
import re
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
BAR = re.compile(r"\s*(?:\x1b\[K)?\s*(\d+)/(\d+)\s.*?(\d+)%.*?\s([\d:.]+s?)<([\d:.]+s?)\s*$")


def seconds(s):
    n = 0.0
    for part in s.split(":"):
        n = n * 60 + float(part.rstrip("s"))
    return n


def hm(s):
    return "{} h {} min".format(int(s // 3600), int(s % 3600 // 60))


class Run:
    def __init__(self, name):
        self.name = name
        self.log = REPO / "data" / f"train_{name}.log"
        self.results = REPO / "runs" / name / "results.csv"
        self.args = REPO / "runs" / name / "args.yaml"

    def exists(self):
        return self.log.exists() or self.results.parent.exists()

    def running(self):
        pat = f"capsule-range/train/train.py.* --name {self.name}( |$)"
        return subprocess.run(["pgrep", "-f", pat], capture_output=True).returncode == 0

    def text(self):
        return self.log.read_text(errors="replace") if self.log.exists() else ""

    def finished(self):
        return "epochs completed in" in self.text()

    def rows(self):
        if not self.results.exists():
            return []
        with self.results.open() as f:
            return [{k.strip(): v for k, v in r.items()} for r in csv.DictReader(f)]

    def epochs(self):
        if not self.args.exists():
            return None
        m = re.search(r"^epochs: (\d+)", self.args.read_text(), re.M)
        return int(m.group(1)) if m else None

    def bar(self):
        """The newest training progress bar line, e.g. '3/30 ... 40% ... 5:18<7:57'."""
        for line in reversed(self.text().replace("\r", "\n").splitlines()[-400:]):
            m = BAR.match(line)
            if m:
                return m
        return None


def scores(r):
    return "mAP50 {:.3f}, mAP50-95 {:.3f}, precision {:.3f}, recall {:.3f}".format(
        float(r["metrics/mAP50(B)"]), float(r["metrics/mAP50-95(B)"]),
        float(r["metrics/precision(B)"]), float(r["metrics/recall(B)"]))


def epoch_seconds(rows):
    """Each finished epoch's length. results.csv times restart at zero on a
    resume, so the epoch after a resume counts from zero too."""
    out, prev = [], 0.0
    for r in rows:
        t = float(r["time"])
        out.append(t - prev if t > prev else t)
        prev = t
    return out


def progress(bar, epochs, rows):
    """'epoch 2 is 43% through; about 10 h 20 min to go', or None.
    Time left comes from the average finished epoch, which is steadier than
    the progress bar's own estimate; the bar is used until one epoch is done."""
    if not bar or not epochs:
        return None
    ep, pct = int(bar.group(1)), int(bar.group(3))
    took = epoch_seconds(rows)
    if took:
        per = sum(took) / len(took)
        left = (1 - pct / 100) * per + (epochs - ep) * per
    else:
        left = seconds(bar.group(5)) + (epochs - ep) * (seconds(bar.group(4)) + seconds(bar.group(5)))
    return f"epoch {ep} is {pct}% through; about {hm(left)} to go"


def summary(run):
    running, finished, rows, epochs = run.running(), run.finished(), run.rows(), run.epochs()
    state = "finished" if finished else "running" if running else "stopped"
    print(f"detector training {run.name}: {len(rows)} of {epochs or '?'} epochs done ({state})")
    line = progress(run.bar(), epochs, rows) if running and not finished else None
    if line:
        print(line)
    if rows:
        print(f"after epoch {rows[-1]['epoch']}: {scores(rows[-1])}")
    if not running and not finished and rows:
        print("./train.sh resumes from the last finished epoch")
    if finished:
        print(f"weights: runs/{run.name}/weights/best.pt")


def epoch_line(r, took, epochs):
    return f"epoch {r['epoch']} of {epochs or '?'} done in {int(took // 60)} min: {scores(r)}"


def watch(run, every):
    epochs = run.epochs()
    rows = run.rows()
    print(f"detector training {run.name}: {len(rows)} of {epochs or '?'} epochs done")
    for r, took in zip(rows, epoch_seconds(rows)):
        print(epoch_line(r, took, epochs))
    shown, last = len(rows), None
    while True:
        rows, epochs = run.rows(), run.epochs() or epochs
        took = epoch_seconds(rows)
        for i in range(shown, len(rows)):
            print(time.strftime("%H:%M ") + epoch_line(rows[i], took[i], epochs))
        shown = len(rows)
        if run.finished():
            print(time.strftime("%H:%M ") + f"finished; weights: runs/{run.name}/weights/best.pt")
            return 0
        if not run.running():
            print(time.strftime("%H:%M ") + f"stopped after {shown} of {epochs or '?'} epochs; "
                  "./train.sh resumes from the last finished epoch")
            return 0
        line = progress(run.bar(), epochs, rows)
        if line and line != last:
            print(time.strftime("%H:%M ") + line)
            last = line
        sys.stdout.flush()
        time.sleep(every)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("name", nargs="?", default="v1")
    ap.add_argument("--watch", action="store_true")
    ap.add_argument("--every", type=float, default=60, help="seconds between live lines")
    args = ap.parse_args()
    run = Run(args.name)
    if not run.exists():
        return 0
    if args.watch:
        try:
            return watch(run, args.every)
        except KeyboardInterrupt:
            return 0
    summary(run)
    return 0


if __name__ == "__main__":
    sys.exit(main())
