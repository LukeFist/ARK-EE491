#!/bin/sh
# Demo day, rover side: CLDP, Vision and the helm, started together with the
# flags the demo needs. The laptop's demo_up.sh runs this over ssh.
#
#   sh ~/arknav/deploy/demo_rover.sh start [HMI_HOST]    (reuses it if all is already up for that HMI)
#   sh ~/arknav/deploy/demo_rover.sh restart [HMI_HOST]  (always starts afresh)
#   sh ~/arknav/deploy/demo_rover.sh stop
#   sh ~/arknav/deploy/demo_rover.sh status
#
# HMI_HOST is the laptop running Ben's HMI (its Tailscale name or 100.x
# address). Default: the machine this ssh session came from.
#
# Settings, all optional:
#   LAT, LON    centre of the mock AIS traffic (default: the mock's own)
#   RADIUS      mock traffic radius, nautical miles (default 2)
#   IMU         pixhawk (default) or board: where the helm's heading comes from
#   CLDP_DIR    Luke's ARK-491 checkout with its .venv (default /home/luke/ARK-491)
#   VISION_DIR  Adam's vision folder (default /srv/ark/vision)
#   MODEL       detector (default capsule/capsule_v3_640_ncnn_model: capsule and cones)
#   INDOOR      1 for a run with no sky: no GPS, no CLDP, no mock AIS. The helm
#               navigates on wheel odometry and the board gyro (the ROVER floor
#               presets), and the gyro bias is measured first (10 s, rover still).
#
# Logs and process ids go in ~/demo_run. Processes are stopped by their saved
# PID, never by pkill -f (that matches the ssh command line and kills it).

set -u
RUN=$HOME/demo_run
ARKNAV=${ARKNAV:-$HOME/arknav}
CLDP_DIR=${CLDP_DIR:-/home/luke/ARK-491}
VISION_DIR=${VISION_DIR:-/srv/ark/vision}
MODEL=${MODEL:-capsule/capsule_v3_640_ncnn_model}
IMU=${IMU:-pixhawk}
RADIUS=${RADIUS:-2}
HELM=http://127.0.0.1:8833
INDOOR=${INDOOR:-0}
ALL="helm viewer cldp mock"
if [ "$INDOOR" = 1 ]; then
    IMU=board
    PROCS="helm viewer"
    MODE=indoor
else
    PROCS=$ALL
    MODE=outdoor
fi

mkdir -p "$RUN"

say() { echo "demo: $*"; }

alive() { [ -f "$RUN/$1.pid" ] && kill -0 "$(cat "$RUN/$1.pid")" 2>/dev/null; }

stop_one() {
    alive "$1" || { rm -f "$RUN/$1.pid"; return; }
    pid=$(cat "$RUN/$1.pid")
    # The helm stops the wheels on SIGINT; the rest on SIGTERM.
    if [ "$1" = helm ]; then kill -INT "$pid" 2>/dev/null; else kill "$pid" 2>/dev/null; fi
    i=0
    while kill -0 "$pid" 2>/dev/null && [ $i -lt 20 ]; do sleep 0.1; i=$((i + 1)); done
    kill -9 "$pid" 2>/dev/null
    rm -f "$RUN/$1.pid"
    say "stopped $1 ($pid)"
}

free_device() {
    # Whoever else holds the device (Waveshare app.py, another helm, viewer or
    # CLDP, Ben's camera stream) is killed by PID. app.py ignores SIGTERM.
    [ -e "$1" ] || return
    pids=$(sudo -n fuser "$1" 2>/dev/null)
    for p in $pids; do
        say "freeing $1 from $(ps -o user=,args= -p "$p" | cut -c1-80) ($p)"
        sudo -n kill -9 "$p" 2>/dev/null
    done
}

launch() {
    name=$1; dir=$2; shift 2
    (cd "$dir" && setsid "$@" >"$RUN/$name.log" 2>&1 </dev/null & echo $! >"$RUN/$name.pid")
    sleep 0.3
    alive "$name" || { say "$name did not start; last lines of $RUN/$name.log:"; tail -5 "$RUN/$name.log"; return 1; }
    say "started $name ($(cat "$RUN/$name.pid"))"
}

summary() {
    curl -s -m 2 "$HELM/api/state" | python3 -c '
import json, sys
try:
    s = json.load(sys.stdin)
except ValueError:
    print("demo: helm not answering on 8833"); sys.exit(1)
g, v = s.get("gnss") or {}, s.get("vision") or {}
fix = "yes" if s.get("lat") is not None else "no"
acc = g.get("accuracy_m")
hdg = "none" if s.get("heading_true") is None else "%.0f deg true" % s["heading_true"]
print("demo: helm up, mode %s%s" % (s["mode"], ", STOPPED: %s" % s["latch_reason"] if s["latched"] else ""))
if s.get("gnss") is None:
    print("demo: position from odometry (indoor), heading %s (0 = the way the rover faced at start)" % hdg)
else:
    print("demo: GPS fix %s%s, heading %s" % (fix, "" if acc is None else " (%s m)" % acc, hdg))
print("demo: Vision %s, AIS vessels %d, mission %s" % (v.get("status"), len((s.get("ais") or {}).get("targets") or []),
      (s.get("mission") or {}).get("phase")))
'
}

start() {
    hmi=${1:-$(echo "${SSH_CLIENT:-}" | cut -d" " -f1)}
    [ -n "$hmi" ] || { say "no HMI host given and no ssh client to default to"; exit 2; }
    up=1
    for p in $PROCS; do alive "$p" || up=0; done
    if [ "${FRESH:-0}" = 0 ] && [ $up = 1 ] && [ "$(cat "$RUN/hmi" 2>/dev/null)" = "$hmi" ] \
        && [ "$(cat "$RUN/mode" 2>/dev/null)" = "$MODE" ] \
        && curl -s -m 1 "$HELM/api/state" >/dev/null 2>&1; then
        say "already running ($MODE) for the HMI at $hmi; reusing it (restart to start afresh)"
        summary
        return
    fi
    for p in $ALL; do stop_one "$p"; done
    echo "$hmi" >"$RUN/hmi"
    echo "$MODE" >"$RUN/mode"
    if [ "$INDOOR" = 1 ]; then start_indoor; return; fi
    if systemctl is-active --quiet cldp 2>/dev/null; then
        say "stopping cldp.service (it holds the Pixhawk)"; sudo -n systemctl stop cldp
    fi
    pixhawk=$(ls /dev/serial/by-id/*Holybro*if00 /dev/serial/by-id/*ArduPilot*if00 2>/dev/null | head -n 1)
    [ -n "$pixhawk" ] || { say "no Pixhawk under /dev/serial/by-id"; exit 1; }
    free_device /dev/ttyAMA0
    free_device "$pixhawk"
    for cam in /dev/v4l/by-id/*-video-index0; do [ -e "$cam" ] && free_device "$(readlink -f "$cam")"; done

    py=$CLDP_DIR/.venv/bin/python
    [ -x "$py" ] || py=python3
    set -- --ais-only --no-transponder --phone-vessel --radius "$RADIUS" --phone-port 8443 --interval 60
    [ -n "${LAT:-}" ] && set -- "$@" --lat "$LAT" --lon "$LON"
    [ -n "${COUNT:-}" ] && set -- "$@" --count "$COUNT"
    launch mock "$CLDP_DIR" "$py" -u -m mock "$@" || exit 1
    sleep 2
    launch cldp "$CLDP_DIR" "$py" -u run_cldp.py --pixhawk "$pixhawk" --pixhawk-rate 10 \
        --ais socket://127.0.0.1:5002 --own-ais --own-ais-every 10 \
        --host 127.0.0.1 --host 127.0.0.1:10111 --host "$hmi" --source-port 10112 --wait || exit 1
    launch viewer "$VISION_DIR" ./.venv/bin/python src/viewer.py --source usb --model "$MODEL" \
        --imgsz 640 --infer-cores 0,1,2 --udp 127.0.0.1:5005 || exit 1
    if [ "$IMU" = pixhawk ]; then imu="--imu pixhawk"; else imu="--imu board"; fi
    # shellcheck disable=SC2086
    launch helm "$RUN" env PYTHONPATH="$ARKNAV" python3 -u -m arknav.helm --link /dev/ttyAMA0 \
        --gyro "$ARKNAV/rover_calib.json" $imu --l4 --gps --vision --cldp "$CLDP_DIR/CLDP" \
        --host 0.0.0.0 --api-only || exit 1

    i=0
    until curl -s -m 1 "$HELM/api/state" >/dev/null 2>&1; do
        i=$((i + 1)); [ $i -ge 20 ] && { say "helm not answering after 20 s"; tail -5 "$RUN/helm.log"; exit 1; }
        sleep 1
    done
    say "GPS and AIS also go to the HMI at $hmi"
    # GPS can take a while outdoors; give it up to 30 s before reporting.
    i=0
    until curl -s -m 1 "$HELM/api/state" | grep -q '"lat": [-0-9]'; do
        i=$((i + 1)); [ $i -ge 30 ] && break
        sleep 1
    done
    summary
}

start_indoor() {
    # No sky: no GPS, so no CLDP and no mock AIS. The Pixhawk is left alone.
    free_device /dev/ttyAMA0
    for cam in /dev/v4l/by-id/*-video-index0; do [ -e "$cam" ] && free_device "$(readlink -f "$cam")"; done
    sleep 1

    # The board gyro drifts unless its bias is measured after each power up.
    # A spread of 0 means the board IMU has frozen (seen at about 11.2 V on 5 Nov).
    say "measuring the gyro bias: keep the rover still for 10 s"
    (cd "$ARKNAV" && PYTHONPATH="$ARKNAV" python3 -u -m arknav.rover_calibrate bias --link /dev/ttyAMA0) \
        >"$RUN/bias.log" 2>&1
    sed 's/^/demo: bias: /' "$RUN/bias.log" | grep -v '^demo: bias: keep the rover'
    spread=$(sed -n 's/.*spread \([0-9.]*\).*/\1/p' "$RUN/bias.log" | tail -n 1)
    [ -n "$spread" ] || { say "bias step failed; nothing started"; exit 1; }
    if [ "$(echo "$spread" | awk '{print ($1 > 0)}')" != 1 ]; then
        say "gyro spread is $spread: the board IMU is frozen. Power cycle the rover (check the battery) and run again."
        exit 1
    fi
    # One or two cut lines are normal right after the port changes hands; a
    # second program reading it garbles far more.
    bad=$(sed -n 's/.*unparsed lines \([0-9]*\).*/\1/p' "$RUN/bias.log" | tail -n 1)
    if [ "${bad:-0}" -gt 2 ]; then
        say "$bad unparsed lines: something else is reading /dev/ttyAMA0; the bias is not trusted. Nothing started."
        exit 1
    fi

    launch viewer "$VISION_DIR" ./.venv/bin/python src/viewer.py --source usb --model "$MODEL" \
        --imgsz 640 --infer-cores 0,1,2 --udp 127.0.0.1:5005 || exit 1
    launch helm "$RUN" env PYTHONPATH="$ARKNAV" python3 -u -m arknav.helm --link /dev/ttyAMA0 \
        --gyro "$ARKNAV/rover_calib.json" --imu board --vision --zero-at-start \
        --host 0.0.0.0 --api-only || exit 1

    i=0
    until curl -s -m 1 "$HELM/api/state" >/dev/null 2>&1; do
        i=$((i + 1)); [ $i -ge 20 ] && { say "helm not answering after 20 s"; tail -5 "$RUN/helm.log"; exit 1; }
        sleep 1
    done
    # Give the viewer time to load its model before reporting Vision.
    i=0
    until curl -s -m 1 "$HELM/api/state" | grep -q '"status": "alive"'; do
        i=$((i + 1)); [ $i -ge 30 ] && break
        sleep 1
    done
    summary
}

status() {
    saved=$(cat "$RUN/mode" 2>/dev/null || echo unknown)
    say "mode $saved"
    if [ "$saved" = indoor ]; then PROCS="helm viewer"; else PROCS=$ALL; fi
    for p in $PROCS; do
        if alive "$p"; then say "$p running ($(cat "$RUN/$p.pid"))"; else say "$p NOT running"; fi
    done
    summary
}

case "${1:-}" in
    start) shift; start "$@" ;;
    restart) shift; FRESH=1 start "$@" ;;
    stop) for p in $ALL; do stop_one "$p"; done ;;
    status) status ;;
    *) echo "usage: $0 start [HMI_HOST] | restart [HMI_HOST] | stop | status"; exit 2 ;;
esac
