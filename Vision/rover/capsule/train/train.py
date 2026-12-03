#!/usr/bin/env python3
"""Fine tune YOLO26n into a one class capsule detector.

Starts from the COCO weights the Pi already runs, at the Pi's input size of
512. Vertical flips are off (the floor is always down); horizontal flips,
colour, scale and mosaic augmentation stay on.

    ./.venv/bin/python train/train.py --epochs 60 --name v1
    ./.venv/bin/python train/train.py --name v1 --resume     # after ./stop.sh
"""

import argparse
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default="data/yolo/capsule.yaml")
    ap.add_argument("--weights", default="models/yolo26n.pt")
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--imgsz", type=int, default=512)
    ap.add_argument("--batch", type=int, default=32)
    ap.add_argument("--device", default="mps")
    ap.add_argument("--name", default="v1")
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--resume", action="store_true",
                    help="continue runs/NAME from its last saved epoch")
    args = ap.parse_args()

    from ultralytics import YOLO
    if args.resume:
        YOLO(str(REPO / "runs" / args.name / "weights" / "last.pt")).train(resume=True)
        return 0
    model = YOLO(str(REPO / args.weights))
    model.train(
        data=str(REPO / args.data), imgsz=args.imgsz, epochs=args.epochs,
        batch=args.batch, device=args.device, workers=args.workers,
        project=str(REPO / "runs"), name=args.name, exist_ok=True,
        flipud=0.0, fliplr=0.5, degrees=3.0,
        hsv_h=0.02, hsv_s=0.6, hsv_v=0.45, scale=0.5, translate=0.1,
        mosaic=1.0, close_mosaic=10, patience=25, plots=True, seed=0,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
