# ARK Machine Vision on the rover

**Note added 3 Dec 2026.** This guide was written on 6 Oct 2026 for the rover's `/srv/ark/vision` folder. Since then the detector became `capsule_v3_640_ncnn_model` (capsule and cone), and detections go to Navigation as JSON over UDP 5005. The folder map describes the rover. This repository holds `src/viewer.py`, `calib/` and `capsule/`.

This is the vision subsystem for ARK (Team 22, Autonomous Retrieval of KRUPS), running on the
RaspRover's own Raspberry Pi 5 (4 GB). It shows a live camera feed, detects the capsule, and reports
the capsule's **distance (m) and bearing (deg)**. Owner: Adam Nichols. Last updated 2026-10-06.

**Before running or changing anything,** read this whole file. Don't edit code,
models, calibration files or system settings without the owner's explicit OK. Make a backup copy
(`file.bak-YYYYMMDD`) before editing anything. Verify by measuring; don't assume.

## Quick start

```bash
cd /srv/ark/vision
# 1. Free the camera (Waveshare's app.py holds it; it ignores SIGTERM)
pkill -9 -f "^/home/ws/ugv_rpi/ugv-env/bin/python /home/ws/ugv_rpi/app.py"
# 2. Run the vision program (detector + live distance)
setsid ./.venv/bin/python src/viewer.py --source usb \
    --model capsule/capsule_v1_640_ncnn_model --imgsz 640 --infer-cores 0,1,2 \
    >/tmp/viewer.log 2>&1 </dev/null &
# 3. Open http://rover:8000  (Tailscale) or http://<rover LAN IP>:8000
```

To stop it, kill **by PID** (`pgrep -f "^./.venv/bin/python src/viewer.py"`, then `kill <pid>`).
Never run `pkill -f "src/viewer.py"` from an ssh command line that also contains that text, because it
kills your own ssh shell. `app.py` comes back at reboot (from `ws`'s crontab).

## What runs

One program, `src/viewer.py`, does everything:

1. **Capture**: the USB camera at 1280x960 MJPG through OpenCV V4L2.
2. **Detect**: YOLO26n in NCNN. `capsule_v1` has one class, `capsule`.
3. **Distance and bearing** for every `capsule` box (the `RangeEstimator` class).
4. **Live page** on port 8000: MJPEG video with boxes, labels and a HUD, plus a Capture button.

Measured cost at 640 px on cores 0,1,2: about **7.5 fps without the zoom, about 3.9 fps with it (the default), about 125 ms per
inference, about 2.1 of 4 cores, about 475 MB RAM**. The Pi idles at about 57 °C with the fan on its lowest step, and it doesn't throttle.

### HTTP endpoints

| Path | What |
|---|---|
| `/` | live page (fits one screen; spacebar or the button captures) |
| `/stream` | MJPEG, with boxes and labels drawn in |
| `/stats` | Python dict text (**not JSON yet**): fps, detect_ms, cores, dets, imgsz, range_m, bearing_deg |
| `/save?d=<metres>` | save the clean frame the detector ran on, plus a log row (returns JSON) |
| `/capture?d=` | old browser download (kept for older scripts) |

### viewer.py options that matter

| Option | Meaning |
|---|---|
| `--source usb` | rover camera (the default is `csi` = old Pi camera via picamera2; don't use it here) |
| `--device auto` | default: open the camera by its stable name `/dev/v4l/by-id/*-video-index0` |
| `--model <ncnn dir>` | detector; `capsule/capsule_v1_640_ncnn_model` is the chosen one |
| `--imgsz 640` | must match the model export (512 or 640) |
| `--infer-cores 0,1,2` | CPU pinning for the detector |
| `--zoom-crop 384` | default. Blue guided zoom (below). `0` turns it off and restores about 7.5 fps |
| `--color-min 25` | default. Colour check: a `capsule` box counts only if its top half has mean (blue minus red) ≥ 25. `0` turns it off. Rejections show as `color_rejects` in `/stats` |
| `--calib` | chessboard calibration mode (no detector; shows corners and a coverage grid) |
| `--no-detect` | plain camera feed |
| `--also-coco` | capsule + COCO in one process. **Below spec** (about 5 fps; threads serialise on the GIL). Not recommended |

## Camera facts (measured 2026-10-06)

- Xitech USB camera `0abd:8050`, 5 MP, MJPG. **Use 4:3 modes only.** 1280x960 shows the full view at
  **20 fps** (the advertised 30 fps isn't real). The 16:9 modes (1280x720, 1920x1080) crop the top and
  bottom (only 74 % of the view). 2592x1944 runs at only 10 fps.
- **True field of view: 125° horizontal, 92° vertical** (from the calibration). The "160°" on the
  box is likely the diagonal.
- The first ~1 s of frames is green while white balance settles; `viewer.py` throws those away.
- The image is upright, so no flip is needed.
- **The USB camera can drop off and come back under a different `/dev/videoN`** (seen twice on 2026-10-06).
  `viewer.py` has a watchdog for this: if there's no frame for 2 s it shows "CAMERA LOST - reconnecting",
  refuses saves, and reopens the camera by its by-id name. `/tmp/viewer.log` logs `camera: LOST` and
  `RECONNECTED` lines. The cause is unknown (power is fine), so check the cable.
- **Only one process can use the camera at a time.**

## Colour check (false positive filter, added 2026-10-06)

`capsule_v1` learned only from synthetic renders, so it also fires on round dark things. A black chair
wheel got 35 to 55 % confidence. Each `capsule` box is now checked with `capsule_blueness()`, the mean (B minus R)
over the box's **top half** (the capsule's blue shell). It's measured on the clean frame.

- All 40 real detections (0.25 to 7.8 m, down to 15 px wide) scored **52 to 113**. The wheel scored **8 to 9**. The cutoff is **25**.
- Hue or saturation thresholds failed: far, small boxes wash out to low saturation, but blue still beats red.
- Live on 2026-10-06 it rejected the wheel about 5 times a second, with no effect on fps.
- Caveat: at sea, blue water behind a false box could raise its score. This filter only removes boxes, it never adds them.
- The real fix is retraining with real photos, including negatives (no capsule).

## Blue guided zoom (far capsule finder, added 2026-10-06)

A far capsule in a busy scene can be missed by the full frame pass. For example, about 28 px wide at about 4.6 m in a
cluttered lab got **no detection even at conf 0.10**. Each frame, `blue_candidates()` finds clearly blue patches
(B minus R ≥ 40, B ≥ 70, at half resolution) and ranks them by area, by **white directly underneath** (the heat shield) and by
**closeness to the horizon row** (y about 0.52 of the height for a level camera; this pushes down window glare and ceiling lights).
The detector then runs once more on a **384 px square centred on the chosen patch**, at conf 0.15. The colour check still
applies. Boxes found this way are labelled `capsule (zoom)`.

- **Crop alignment matters a lot.** A 3 to 4 px shift took confidence from 0.8 to 0 on some frames. So the crop is always centred
  on a blue patch centre, never on a detected box centre. Once a zoom finds the capsule it stays on the nearest patch
  each frame. Otherwise it uses patch #1, with a look at #2 or #3 every 4th frame.
- 384 px (1.7x zoom) worked best: 0.80 conf, against 0.36 at 256 px and nothing at 128 px. Too much zoom loses context.
- Result live: found in 18 of 20 samples at 4.4 to 4.8 m, bearing −2.9°. The full frame pass found it in 0.
- **Zoom pacing (2026-10-13):**
  - When the full pass already has a capsule, the zoom is skipped, at about 7.5 fps.
  - While searching, the zoom runs every other frame, at about 4.5 to 5 fps.
  - While tracking a far capsule the zoom found, it runs every frame, at about 3.9 fps.
  - Checked live: the real capsule was found by the full pass at 0.82 m and 90%, at 7.7 fps.
  - `/stats` shows `zoom_hits`, `zoom_ms` and `zoom_runs`.
- **Stage timing (2026-10-13):** `/stats` has `stage_ms` (wait_frame, detect, checks, zoom, draw_boxes, hud, total;
  smoothed ms per frame) and `stream_clients`. Measured while tracking a far capsule on 3 cores:
  - the two detector runs are about 97% of the frame: detect 116 to 123 ms and zoom 124 to 128 ms;
  - everything else is about 8 ms;
  - one open page adds about 5 ms per inference (3.9 fps instead of 4.0). Each open page encodes its own JPEG per frame.

## Shape check (false positive filter, added 2026-10-13)

A blue shirt fooled the zoom: blue enough to pass the colour check, and the detector called it a capsule at 72%.
Two rules in `accept()` in `viewer.py` (constants `MIN_ASPECT`, `ZOOM_MAX_W` near `capsule_blueness`) now stop it:

- **A capsule box must be wider than tall:** width at least 1.15 times height. All 40 real capsule photos from
  2026-10-06 had a width to height ratio of 1.24 to 1.64, and the shirt was 0.84 to 1.0. Boxes touching the frame
  edge are exempt, because a cut off box has the wrong shape (the one 0.25 m photo at 349 by 361 px is an edge box).
- **A zoom hit must be at most 100 px wide** (about 1.3 m or farther). The zoom is only for far capsules, and near
  ones are found by the full pass at 0.94 to 0.97.

Checked live: the shirt is rejected about 4 times a second, with 0 detections, and the speed is unchanged at about
3.9 fps. Rerunning the rules on the 40 real photos keeps 40 of 40. Rejections show as `shape_rejects` in `/stats`.

## Distance and bearing (how it works)

The lens calibration turns the box's left and right edges (at mid-height) into two azimuth angles.
Those are the sight lines that just touch the capsule's rim (radius R = 0.11 m), so:

```
half    = (az_right - az_left) / 2
range   = scale * R / sin(half - bias)     # scale = 0.9895, bias = -0.000946 rad
bearing = (az_left + az_right) / 2         # degrees, + = right of straight ahead
```

- The constants are in `calib/range_fit.json`, fitted to 36 tape-measured photos (0.25 to 7.8 m).
  The fit says the capsule acts 217.7 mm wide, and YOLO boxes run about 0.6 px narrow per edge.
- **Accuracy: median 2.9 % error (leave one out), 0.25 to 7.8 m.** The worst errors are under 0.75 m
  (the capsule's 3D shape) and far out (few pixels).
- A box touching the frame edge gives "edge" instead of a distance.
- Range is limited by resolution: the capsule is about 26 px wide at 5 m, 13 px at 10 m, 4 px at 30 m.
  One pixel of error is about 4 %, 8 %, 21 %. 30 m on the capsule isn't realistic. Moving from 512 to 640 px input
  raised far detection confidence (4 to 7.8 m median 0.46 to 0.67) with no change in range error.
- The lens model is `calib/intrinsics.json`: OpenCV **fisheye** (Kannala-Brandt), 1280x960,
  fx 584.66, fy 588.20, cx 618.80, cy 499.22, 35 frames, RMS 1.47 px. The RMS is high because the
  printed chessboard was not flat. A reshoot with a flat board should get it under 0.5 px. **If you
  recalibrate, refit `range_fit.json` too.** It was fitted through this calibration.
- The code that reads the lens file is `capsule/capsule_range/lens.py` (`OpenCVLens`), and
  `viewer.py` imports it.

## Folder map (`/srv/ark/vision/`, owned by `ws`)

| Path | Contents |
|---|---|
| `src/viewer.py` | the program (backups `viewer.py.bak-20261006`, `.bak-20261006b`, `.bak-20261006c` before the colour check, `.bak-20261006d` before the zoom, `.bak-20261013` before the shape check, `.bak-20261013b` before zoom pacing, `.bak-20261013c` before stage timing) |
| `src/*.py` | older benchmarks from the bench Pi (CSI camera); not used on the rover |
| `calib/calibrate_fisheye.py` | `solve --model fisheye` fits `calib/frames/*.png` → `intrinsics.json` (drops outlier frames; `--out` to test without overwriting) |
| `calib/frames/` | the 36 chessboard PNGs (9x6 inner corners, 25 mm squares) |
| `calib/intrinsics.json`, `calib/range_fit.json` | lens and distance constants in use |
| `capsule/capsule_v1_{512,640}_ncnn_model/` | capsule detector (trained on 16,000 synthetic renders) |
| `capsule/capsule_range/`, `capsule/pi/` | lens and estimator helpers, older live and snap scripts (not used by viewer.py) |
| `models/yolo26n_*_ncnn_model/` | pretrained COCO detector (80 classes), for obstacles |

In the GitHub repo, `capsule/` holds the model in use (`capsule_v3_640_ncnn_model`), `capsule_range/`, and the training scripts in `sim/` and `train/`. The other models, the photos and the calibration frames are kept on the rover.
| `data/real/<date>/viewer/` | photos saved with `/save` plus `log.csv` (true_m, box, est_range_m, est_err_pct) |
| `evidence/` | test records T-VIS-01 to 03 for the CDR |
| `.venv/` | Python 3.11 env; rebuild from `requirements-py311.lock` |

## Calibrating the lens again

1. Glue a 9x6 inner-corner chessboard **flat** to rigid board, printed at 100 %.
2. Move the old frames aside, then run `./.venv/bin/python src/viewer.py --source usb --calib` and capture about 30 shots. Fill the
   whole coverage grid, especially the corners and edges, and tilt the board. It only saves frames the solver accepts.
3. Run `./.venv/bin/python calib/calibrate_fisheye.py solve --model fisheye --out /tmp/test.json`, compare, then install.
4. Refit `range_fit.json` from tagged distance photos (`/save?d=<m>` in normal mode). Keep `log.csv` rows.

## Gotchas already hit (don't repeat them)

- **Rebuilding the venv:** ark-pi's `numpy==2.5.3` needs Python ≥3.12, so the rover uses 2.4.6. Install CPU torch from
  `https://download.pytorch.org/whl/cpu`; the default PyPI torch pulls in GBs of CUDA. `scipy` is **not** installed.
- **OpenCV 5:** the fisheye flags live at `cv2.CALIB_*`, not `cv2.fisheye.CALIB_*`. Chessboard corners come
  back as `(N,2)`, so reshape to `(1,N,2)` float64 for `cv2.fisheye.calibrate`.
- **NCNN on this Pi is about 30 % slower than on the 8 GB bench Pi** with identical software (cause unknown).
- **Two NCNN models in one Python process take turns** (GIL). Use separate processes for real parallelism.
- **Timezone is Europe/London (BST)**, not local time (America/New_York). Logs are 5 h ahead.
- Only the owner creates accounts or sudo rules.

## Not done yet

- Send detections (class, distance, bearing, confidence) to CLDP and Navigation as JSON over UDP (VIS.4).
- `/stats` as real JSON. A raw video stream without drawn boxes for the HMI.
- Flat-board recalibration. Outdoor range tests past 8 m. Obstacle detection to 30 m with the COCO model.
- Run as a systemd service (it doesn't survive a reboot today).
- Put this folder in git.
