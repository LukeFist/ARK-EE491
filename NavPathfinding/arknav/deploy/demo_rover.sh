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
#   COUNT       number of mock vessels (default: the mock's own; 0 leaves the phone as the only target)
#   IMU         pixhawk (default) or board: where the helm's heading comes from
#   CLDP_DIR    Luke's ARK-491 checkout with its .venv (default /home/luke/ARK-491)
#   VISION_DIR  Adam's vision folder (default /srv/ark/vision)
#   MODEL       detector (default capsule/capsule_v3_640_ncnn_model: capsule and cones)
#   INDOOR      1 for a run with no sky: no GPS, no CLDP, no mock AIS. The helm
#               navigates on wheel odometry and the board gyro (the ROVER floor
#               presets), and the gyro bias is measured first (10 s, rover still).
#   HEARTBEAT_S seconds without a heartbeat from the HMI before the helm stops the
#               rover (helm --heartbeat-s, default 2.0; the helm's own default is 1.0).
#               At cruise the rover covers about 1 ft a second, so 2.0 means up to
#               2 ft travelled after the link dies. HEARTBEAT_S=1.0 puts back 17 Nov.
#               HEARTBEAT_S=off: no heartbeat limit, a lost link never stops the rover
#               (needs a helm whose --help shows SECONDS|off; otherwise the helm keeps
#               its own limit and this says so).
#   VISION_SILENT_S  seconds without a message from Vision before the helm counts it as
#               down, which ends the capsule approach with a stop that needs a person
#               (helm --vision-silent-s, default 3.0; the helm's own default is 1.0).
#   DODGE       smooth (default) or legacy: how the helm goes round obstacles
#               (helm --dodge; legacy is the 17 Nov behaviour)
#   CAPSULE_MEMORY  on (default) or off: helm --capsule-memory. off is the behaviour
#               before 18 Nov: a capsule track lost for 5 s means a search, and a
#               capsule seen in transit is not looked for at the drop point.
#   CAPSULE_CORRIDOR  on (default) or off: helm --capsule-corridor. on: in the
#               approach, an obstacle on the line to the capsule is taken to be the
#               capsule itself and is not gone round (a real cone there is not
#               either). off: every obstacle is gone round, as before 18 Nov.
#   AIS         demo (default), wide or off: the helm's AIS reaction (ARKNAV_AIS).
#               wide puts back the passing distances in use until 17 Nov; off
#               lists the AIS targets and changes no heading or speed.
#   VIDEO       light (default) or full. light starts deploy/restream.py beside
#               Adam's viewer: a smaller copy of the camera stream for the HMI.
#               full starts no copy, and the HMI reads the viewer on 8000 as on 17 Nov.
#   VIDEO_W     light stream width in pixels (default 480; height keeps the aspect)
#   VIDEO_Q     light stream JPEG quality (default 40)
#   VIDEO_FPS   light stream frames a second, at most (default 5)
#   VIDEO_PORT  light stream port (default 8010): /stream and /health
#   VIDEO_SAVE  on (default) or off: deploy/restream.py --save ~/demo_run writes the
#               viewer's full quality frames, untouched, to camera_<time>.mjpeg with an
#               index camera_<time>.idx, 5 frames a second, on the rover's own disk (not
#               over the link). It does not start under 3 GB free and stops under 1.5 GB.
#               Needs VIDEO=light (the relay does the saving) and a restream.py whose
#               --help shows --save.
#
# Files the helm writes in ~/demo_run each start: helm_<time>.csv, vision_<time>.csv
# and run_<time>.jsonl (every state the helm reports and every request it gets, for a
# replay at home). demo_up.sh pull brings them to the laptop.
#
# The two helm flags are passed only when the helm on the rover has them
# (checked with --help); otherwise the helm keeps its own behaviour and this
# says so.
#
# The mock AIS runs as the owner of CLDP_DIR (luke) through sudo -n -u, since
# its phone page certificate is his file; if sudo refuses, it runs as this user.
# The mock and the light stream are optional: if either stops, the rest goes on.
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
HEARTBEAT_S=${HEARTBEAT_S:-2.0}
VISION_SILENT_S=${VISION_SILENT_S:-3.0}
VIDEO_SAVE=${VIDEO_SAVE:-on}
DODGE=${DODGE:-smooth}
CAPSULE_MEMORY=${CAPSULE_MEMORY:-on}
CAPSULE_CORRIDOR=${CAPSULE_CORRIDOR:-on}
AIS=${AIS:-demo}
VIDEO=${VIDEO:-light}
VIDEO_W=${VIDEO_W:-480}
VIDEO_Q=${VIDEO_Q:-40}
VIDEO_FPS=${VIDEO_FPS:-5}
VIDEO_PORT=${VIDEO_PORT:-8010}
ALL="helm viewer restream cldp mock"
# Without these the run cannot go on; the mock and the light stream are extras.
if [ "$INDOOR" = 1 ]; then
    IMU=board
    NEEDED="helm viewer"
    MODE=indoor
else
    NEEDED="helm viewer cldp"
    MODE=outdoor
fi
# A change to any of these means a fresh start rather than reusing what runs.
SETTINGS="heartbeat=$HEARTBEAT_S dodge=$DODGE imu=$IMU memory=$CAPSULE_MEMORY corridor=$CAPSULE_CORRIDOR ais=$AIS vision_silent=$VISION_SILENT_S"

mkdir -p "$RUN"

say() { echo "demo: $*"; }

# A process owned by another user (the mock runs as luke, under a root sudo)
# fails kill -0 with "not permitted" even while it runs, so ps is asked too.
running() { kill -0 "$1" 2>/dev/null || ps -p "$1" >/dev/null 2>&1; }

alive() { [ -f "$RUN/$1.pid" ] && running "$(cat "$RUN/$1.pid")"; }

# Every process below a PID (sudo's child, and its child under a sudo pty).
descendants() {
    for c in $(pgrep -P "$1" 2>/dev/null); do
        echo "$c"
        descendants "$c"
    done
}

# Signal PIDs as this user, or through sudo -n when they belong to another.
signal() {
    sig=$1; shift
    for p in "$@"; do
        kill "-$sig" "$p" 2>/dev/null || sudo -n kill "-$sig" "$p" 2>/dev/null
    done
}

stop_one() {
    alive "$1" || { rm -f "$RUN/$1.pid"; return; }
    pid=$(cat "$RUN/$1.pid")
    # The PID file holds what launch started: for the mock that is sudo, whose
    # child is the mock itself. Collect the children first, since they are
    # reparented once sudo exits.
    kids=$(descendants "$pid")
    # The helm stops the wheels on SIGINT; the rest on SIGTERM (sudo passes it on).
    if [ "$1" = helm ]; then signal INT "$pid"; else signal TERM "$pid"; fi
    i=0
    while running "$pid" && [ $i -lt 20 ]; do sleep 0.1; i=$((i + 1)); done
    for p in $pid $kids; do running "$p" && signal KILL "$p"; done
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

owner_of() { stat -c %U "$1" 2>/dev/null || stat -f %Su "$1" 2>/dev/null; }

start_mock() {
    # Luke's mock AIS, as the owner of his checkout: its phone page writes and
    # reads phone_gps_cert.pem, which only he can. The log is opened here, as
    # this user, so it stays in ~/demo_run.
    py=$CLDP_DIR/.venv/bin/python
    [ -x "$py" ] || py=python3
    set -- --ais-only --no-transponder --phone-vessel --radius "$RADIUS" --phone-port 8443 --interval 60
    [ -n "${LAT:-}" ] && set -- "$@" --lat "$LAT" --lon "$LON"
    [ -n "${COUNT:-}" ] && set -- "$@" --count "$COUNT"
    me=$(id -un)
    owner=$(owner_of "$CLDP_DIR")
    if [ -n "$owner" ] && [ "$owner" != "$me" ]; then
        if sudo -n -u "$owner" true 2>/dev/null; then
            say "mock AIS runs as $owner (owner of $CLDP_DIR)"
            launch mock "$CLDP_DIR" sudo -n -u "$owner" "$py" -u -m mock "$@"
        else
            say "sudo -u $owner refused; mock AIS runs as $me"
            launch mock "$CLDP_DIR" "$py" -u -m mock "$@"
        fi
    else
        launch mock "$CLDP_DIR" "$py" -u -m mock "$@"
    fi
    sleep 2
    if ! alive mock; then
        say "mock AIS stopped; last lines of $RUN/mock.log:"
        tail -5 "$RUN/mock.log"
        say "carrying on without AIS"
        rm -f "$RUN/mock.pid"
    fi
    return 0
}

start_restream() {
    # The light camera stream for the HMI. Optional: if it does not come up,
    # demo_up.sh points the HMI at the viewer's own stream on 8000.
    want="w=$VIDEO_W q=$VIDEO_Q fps=$VIDEO_FPS port=$VIDEO_PORT save=$VIDEO_SAVE"
    if [ "$VIDEO" = full ]; then
        stop_one restream
        say "video: full stream from the viewer on 8000 (VIDEO=full)"
        return 0
    fi
    if alive restream && [ "$(cat "$RUN/restream.settings" 2>/dev/null)" = "$want" ]; then
        say "video: light stream already running on $VIDEO_PORT"
        return 0
    fi
    stop_one restream
    vpy=$VISION_DIR/.venv/bin/python
    [ -x "$vpy" ] || vpy=python3
    set --
    if [ "$VIDEO_SAVE" = on ]; then
        if "$vpy" "$ARKNAV/deploy/restream.py" --help 2>/dev/null | grep -q -- "--save"; then
            set -- --save "$RUN"
        else
            say "video: this restream.py has no --save; no camera recording on the rover"
        fi
    fi
    launch restream "$RUN" "$vpy" -u "$ARKNAV/deploy/restream.py" --port "$VIDEO_PORT" \
        --width "$VIDEO_W" --quality "$VIDEO_Q" --fps "$VIDEO_FPS" "$@" || {
        say "video: light stream did not start; the HMI gets the full stream on 8000"; return 0; }
    echo "$want" >"$RUN/restream.settings"
    i=0
    until curl -s -m 1 "http://127.0.0.1:$VIDEO_PORT/health" >/dev/null 2>&1; do
        i=$((i + 1))
        if [ $i -ge 10 ] || ! alive restream; then
            say "video: light stream not answering; last lines of $RUN/restream.log:"
            tail -5 "$RUN/restream.log"
            stop_one restream
            say "video: the HMI gets the full stream on 8000"
            return 0
        fi
        sleep 0.5
    done
    say "video: light stream on $VIDEO_PORT, $VIDEO_W wide, quality $VIDEO_Q, at most $VIDEO_FPS frames a second"
    [ $# -gt 0 ] && curl -s -m 2 "http://127.0.0.1:$VIDEO_PORT/health" | python3 -c '
import json, sys
try:
    s = (json.load(sys.stdin) or {}).get("save") or {}
except ValueError:
    s = {}
if s.get("file"):
    print("demo: video: camera recording to %s, %s GB free" % (s["file"], s.get("free_gb")))
else:
    print("demo: video: NO camera recording: %s" % (s.get("error") or "not started"))
'
    return 0
}

helm_extra() {
    # Sets EXTRA to --heartbeat-s, --dodge, --capsule-memory and --capsule-corridor, each only if this helm has it,
    # and HELM_ENV to the AIS setting (demo is the helm's own default, so nothing is set for it).
    help=$(cd "$ARKNAV" && PYTHONPATH="$ARKNAV" python3 -m arknav.helm --help 2>/dev/null)
    EXTRA=""
    HELM_ENV="ARKNAV_AIS="
    case "$AIS" in
        off|wide) HELM_ENV="ARKNAV_AIS=$AIS" ;;
        demo) ;;
        *) say "AIS=$AIS is not demo, wide or off; using demo" ;;
    esac
    if echo "$help" | grep -q -- "--capsule-memory"; then
        EXTRA="--capsule-memory $CAPSULE_MEMORY"
    else
        say "this helm has no --capsule-memory; it keeps its own capsule behaviour"
    fi
    if echo "$help" | grep -q -- "--capsule-corridor"; then
        EXTRA="$EXTRA --capsule-corridor $CAPSULE_CORRIDOR"
    fi
    if [ "$HEARTBEAT_S" = off ] && ! echo "$help" | grep -q -- "SECONDS|off"; then
        say "this helm cannot switch the heartbeat limit off; it keeps its own heartbeat limit"
    elif echo "$help" | grep -q -- "--heartbeat-s"; then
        EXTRA="$EXTRA --heartbeat-s $HEARTBEAT_S"
    else
        say "this helm has no --heartbeat-s; it keeps its own heartbeat limit"
    fi
    if [ -n "${ORBIT_M:-}" ]; then
        if echo "$help" | grep -q -- "--orbit-radius-m"; then
            EXTRA="$EXTRA --orbit-radius-m $ORBIT_M"
            say "the circle round the drop point has a radius of $ORBIT_M m"
        else
            say "this helm has no --orbit-radius-m; the circle keeps its 10 m radius"
        fi
    fi
    if echo "$help" | grep -q -- "--vision-silent-s"; then
        EXTRA="$EXTRA --vision-silent-s $VISION_SILENT_S"
    else
        say "this helm has no --vision-silent-s; Vision counts as silent after its own 1.0 s"
    fi
    if echo "$help" | grep -q -- "--dodge"; then
        EXTRA="$EXTRA --dodge $DODGE"
    else
        say "this helm has no --dodge; it keeps its own way round obstacles"
    fi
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
hb = s.get("heartbeat") or {}
if hb.get("limit") == "off":
    print("demo: no heartbeat limit: a lost link does not stop the rover")
elif hb.get("timeout_s") is not None:
    print("demo: the helm stops the rover after %s s without a heartbeat" % hb["timeout_s"])
vs = v.get("silent_s")
if vs is not None:
    print("demo: Vision silent for %s s stops the capsule approach" % vs)
rec = s.get("recording") or {}
if rec.get("on"):
    print("demo: run recording %s" % rec.get("file"))
elif s.get("recording") is not None:
    print("demo: NO run recording: %s" % rec.get("error"))
'
}

phone_qr() {
    # Luke's phone page (mock --phone-vessel): the phone that opens it becomes the
    # AIS vessel PHONE. The mock prints its addresses; the first is the one on the
    # network the rover is using. Shown as a QR code with Luke's own qr module.
    alive mock || return 0
    url=$(sed -n 's|^ *\(https://[^ ]*\).*|\1|p' "$RUN/mock.log" | head -n 1)
    [ -n "$url" ] || return 0
    qpy=$CLDP_DIR/.venv/bin/python
    [ -x "$qpy" ] || qpy=python3
    say "phone as the AIS vessel PHONE: scan on a phone on the same network as the rover, accept the certificate, allow location"
    (cd "$CLDP_DIR" && "$qpy" -c 'import sys; from mock.sensors import qr; qr.enable_ansi(); print(qr.to_ansi(qr.encode(sys.argv[1])))' "$url") 2>/dev/null
    say "$url"
}

start() {
    hmi=${1:-$(echo "${SSH_CLIENT:-}" | cut -d" " -f1)}
    [ -n "$hmi" ] || { say "no HMI host given and no ssh client to default to"; exit 2; }
    up=1
    for p in $NEEDED; do alive "$p" || up=0; done
    if [ "${FRESH:-0}" = 0 ] && [ $up = 1 ] && [ "$(cat "$RUN/hmi" 2>/dev/null)" = "$hmi" ] \
        && [ "$(cat "$RUN/mode" 2>/dev/null)" = "$MODE" ] \
        && [ "$(cat "$RUN/settings" 2>/dev/null)" = "$SETTINGS" ] \
        && curl -s -m 1 "$HELM/api/state" >/dev/null 2>&1; then
        say "already running ($MODE) for the HMI at $hmi; reusing it (restart to start afresh)"
        alive mock || [ "$MODE" = indoor ] || say "mock AIS is not running (restart to try it again)"
        start_restream
        summary
        phone_qr
        return
    fi
    for p in $ALL; do stop_one "$p"; done
    echo "$hmi" >"$RUN/hmi"
    echo "$MODE" >"$RUN/mode"
    echo "$SETTINGS" >"$RUN/settings"
    if [ "$INDOOR" = 1 ]; then start_indoor; return; fi
    if systemctl is-active --quiet cldp 2>/dev/null; then
        say "stopping cldp.service (it holds the Pixhawk)"; sudo -n systemctl stop cldp
    fi
    pixhawk=$(ls /dev/serial/by-id/*Holybro*if00 /dev/serial/by-id/*ArduPilot*if00 2>/dev/null | head -n 1)
    [ -n "$pixhawk" ] || { say "no Pixhawk under /dev/serial/by-id"; exit 1; }
    free_device /dev/ttyAMA0
    free_device "$pixhawk"
    for cam in /dev/v4l/by-id/*-video-index0; do [ -e "$cam" ] && free_device "$(readlink -f "$cam")"; done

    start_mock
    py=$CLDP_DIR/.venv/bin/python
    [ -x "$py" ] || py=python3
    launch cldp "$CLDP_DIR" "$py" -u run_cldp.py --pixhawk "$pixhawk" --pixhawk-rate 10 \
        --ais socket://127.0.0.1:5002 --own-ais --own-ais-every 10 \
        --host 127.0.0.1 --host 127.0.0.1:10111 --host "$hmi" --source-port 10112 --wait || exit 1
    launch viewer "$VISION_DIR" ./.venv/bin/python src/viewer.py --source usb --model "$MODEL" \
        --imgsz 640 --infer-cores 0,1,2 --udp 127.0.0.1:5005 || exit 1
    start_restream
    if [ "$IMU" = pixhawk ]; then imu="--imu pixhawk"; else imu="--imu board"; fi
    helm_extra
    # shellcheck disable=SC2086
    launch helm "$RUN" env PYTHONPATH="$ARKNAV" $HELM_ENV python3 -u -m arknav.helm --link /dev/ttyAMA0 \
        --gyro "$ARKNAV/rover_calib.json" $imu --l4 --gps --vision --cldp "$CLDP_DIR/CLDP" \
        --host 0.0.0.0 --api-only $EXTRA || exit 1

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
    phone_qr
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
    start_restream
    helm_extra
    # shellcheck disable=SC2086
    launch helm "$RUN" env PYTHONPATH="$ARKNAV" $HELM_ENV python3 -u -m arknav.helm --link /dev/ttyAMA0 \
        --gyro "$ARKNAV/rover_calib.json" --imu board --vision --zero-at-start \
        --host 0.0.0.0 --api-only $EXTRA || exit 1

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
    say "mode $saved, $(cat "$RUN/settings" 2>/dev/null || echo "settings unknown")"
    if [ "$saved" = indoor ]; then PROCS="helm viewer restream"; else PROCS=$ALL; fi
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
