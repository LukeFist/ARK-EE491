#!/bin/sh
# Demo day, laptop side: the one click. Starts everything on the rover, waits
# for the helm, then opens Ben's HMI. Closing the HMI leaves the rover side
# running; "demo_up.sh stop" stops it.
#
#   deploy/demo_up.sh            start the rover side, then the HMI
#   deploy/demo_up.sh restart    the same, but the rover side always starts afresh
#   deploy/demo_up.sh status     what is running on the rover
#   deploy/demo_up.sh stop       copy the run files home (pull), then stop the rover side
#                                (the helm stops the wheels first)
#   deploy/demo_up.sh pull       copy the rover's ~/demo_run run files (*.csv, *.jsonl, *.log,
#                                settings and mode files; not the camera) to
#                                $ARKNAV/field_logs/<today>/rover/
#   deploy/demo_up.sh pull camera  the same plus camera_*.mjpeg and camera_*.idx, the full
#                                quality camera recording: about 21 MB a minute of video
#                                (calculated), so prints the size on the rover first. For home
#                                Wi-Fi, not the phone hotspot.
#
# Settings, all optional:
#   ROVER_SSH   how to ssh to the rover (default: the "rover" alias)
#   ROVER_HOST  the rover's Tailscale name (default rover)
#   ARK491      a checkout of ARK-491 holding ARK_HMI (default ~/Code/ARK-491-ben, Ben's main)
#   HMI_PY      Python with PyQt5, opencv-python and numpy (default: ARK491/.venv-hmi, else
#               the first ~/Code/ARK-491*/.venv-hmi, else python3)
#   LAT, LON    centre of the mock AIS traffic: the demo spot
#   IMU         pixhawk (default) or board
#   WATCH       1 for the class demo (23 Nov 2026): the HMI's big button starts and stops watch
#               mode, where the rover sits still and drives to any capsule it sees, round cones.
#               Use with INDOOR=1.
#   INDOOR      1 for a run with no sky: odometry and the board gyro, no GPS, no AIS
#               (demo_rover.sh has the detail). The rover side always starts afresh,
#               so the map starts where the rover sits, and ARK_HMI/mission_config.json
#               is written with the drop point DROP_FT straight ahead of it (no home:
#               home is where the mission starts).
#   DROP_FT     drop point distance straight ahead of the rover, feet. Indoor: default 10.
#               Outdoor: when set, mission_config.json is written with the point that far
#               ahead of the rover's GPS position along its compass heading; when not
#               set, the saved drop point is kept and its distance from the rover is printed.
#   COUNT       number of mock AIS vessels (0 leaves the phone as the only target)
#   ARKNAV      this arknav checkout, copied to the rover's ~/arknav before each start (default ~/Code/arknav)
#   SYNC        0 to skip that copy
#   HEARTBEAT_S seconds without a heartbeat before the helm stops the rover (default 2.0 from
#               demo_rover.sh; the helm's own default is 1.0). At cruise the rover covers about
#               1 ft a second, so 2.0 means up to 2 ft travelled after the link dies.
#               HEARTBEAT_S=1.0 puts back the 17 Nov limit. HEARTBEAT_S=off: no heartbeat
#               limit, a lost link never stops the rover.
#   VISION_SILENT_S  seconds without a Vision message before the helm counts Vision as down,
#               which stops the capsule approach (default 3.0 from demo_rover.sh; the helm's
#               own default is 1.0)
#   DODGE       smooth (default) or legacy (the 17 Nov way round obstacles)
#   CAPSULE_MEMORY  on (default) or off (before 18 Nov: a capsule lost for 5 s means a search)
#   CAPSULE_CORRIDOR  on (default) or off (before 18 Nov: every obstacle is gone round in the approach)
#   AIS         demo (default), wide (the passing distances until 17 Nov) or off (AIS targets shown, no reaction)
#   VIDEO       light (default) or full. light: the HMI reads a smaller copy of the camera
#               stream (deploy/restream.py on the rover, port VIDEO_PORT), about 0.5 Mbit/s
#               against 5.6 on 17 Nov. full: the viewer's own stream on 8000, as on 17 Nov.
#               When the light stream does not answer, the HMI gets the full one.
#   VIDEO_W, VIDEO_Q, VIDEO_FPS, VIDEO_PORT  the light stream's width (480), JPEG quality (40),
#               frames a second (5) and port (8010)
#   VIDEO_SAVE  on (default) or off: the full quality camera recording on the rover's disk,
#               ~/demo_run/camera_<time>.mjpeg, 5 frames a second (needs VIDEO=light)
#   ARK_BATTERY_ATTN_V, ARK_BATTERY_FAULT_V  battery lines passed to the HMI: amber below
#               the first (default 10.5 V), red below the second (default 10.0 V)
#
# The HMI also gets ARK_RECORD_DIR=$ARKNAV/field_logs/<today> (made if missing).
#
# Before the HMI opens, deploy/linkcheck.sh measures the link to the helm for 5 s and
# prints one line (a second one when it is weak). It never stops the start. Run it on
# its own at any time: deploy/linkcheck.sh [SECONDS].

set -u
ROVER_SSH=${ROVER_SSH:-rover}
ROVER_HOST=${ROVER_HOST:-rover}
ARK491=${ARK491:-$HOME/Code/ARK-491-ben}
ARKNAV=${ARKNAV:-$HOME/Code/arknav}
if [ -z "${HMI_PY:-}" ]; then
    HMI_PY=$ARK491/.venv-hmi/bin/python
    if [ ! -x "$HMI_PY" ]; then
        for p in "$HOME"/Code/ARK-491*/.venv-hmi/bin/python; do [ -x "$p" ] && { HMI_PY=$p; break; }; done
    fi
    [ -x "$HMI_PY" ] || HMI_PY=python3
fi

VIDEO_PORT=${VIDEO_PORT:-8010}
HERE=$(cd "$(dirname "$0")" && pwd)

remote() { ssh -o ConnectTimeout=10 "$ROVER_SSH" "LAT='${LAT:-}' LON='${LON:-}' COUNT='${COUNT:-}' IMU='${IMU:-pixhawk}' INDOOR='${INDOOR:-0}' \
HEARTBEAT_S='${HEARTBEAT_S:-}' DODGE='${DODGE:-}' CAPSULE_MEMORY='${CAPSULE_MEMORY:-}' CAPSULE_CORRIDOR='${CAPSULE_CORRIDOR:-}' AIS='${AIS:-}' VIDEO='${VIDEO:-}' VIDEO_W='${VIDEO_W:-}' VIDEO_Q='${VIDEO_Q:-}' \
VIDEO_FPS='${VIDEO_FPS:-}' VIDEO_PORT='$VIDEO_PORT' VISION_SILENT_S='${VISION_SILENT_S:-}' ORBIT_M='${ORBIT_M:-}' VIDEO_SAVE='${VIDEO_SAVE:-}' \
sh ~/arknav/deploy/demo_rover.sh $*"; }

# Copy the rover's run files to field_logs/<today>/rover on this Mac. With "camera", the
# camera recording as well, after printing its size on the rover.
pull() {
    dest="$ARKNAV/field_logs/$(date +%F)/rover"
    mkdir -p "$dest" || { echo "demo: pull: cannot make $dest"; return 1; }
    if [ "${1:-}" = camera ]; then
        size=$(ssh -o ConnectTimeout=10 "$ROVER_SSH" 'cd ~/demo_run 2>/dev/null && ls camera_* >/dev/null 2>&1 && du -ch camera_* | tail -n 1 | cut -f1')
        [ -n "$size" ] || { echo "demo: pull: no camera files on the rover"; return 1; }
        echo "demo: pull: camera files on the rover: $size"
        set -- --include='camera_*.mjpeg' --include='camera_*.idx'
    else
        set --
    fi
    before=$(find "$dest" -type f | wc -l)
    rsync -a -e "ssh -o ConnectTimeout=10" --include='*.csv' --include='*.jsonl' --include='*.log' \
        --include='settings' --include='*.settings' --include='mode' --include='hmi' "$@" --exclude='*' \
        "$ROVER_SSH:demo_run/" "$dest/" || { echo "demo: pull: rsync from the rover failed"; return 1; }
    n=$(find "$dest" -type f | wc -l)
    echo "demo: pull: $(echo "$n" | tr -d ' ') files ($(du -sh "$dest" | cut -f1)) in $dest, $(( n - before )) new"
}

case "${1:-start}" in
    stop) pull || echo "demo: pull failed; stopping the rover side anyway"; remote stop; exit ;;
    pull) pull "${2:-}"; exit ;;
    status) remote status; exit ;;
    start) MODE=start ;;
    restart) MODE=restart ;;
    *) echo "usage: $0 [start|restart|status|stop|pull [camera]]"; exit 2 ;;
esac
[ "${INDOOR:-0}" = 1 ] && MODE=restart

"$HMI_PY" -c "import PyQt5, cv2, numpy" 2>/dev/null || {
    echo "demo: $HMI_PY is missing PyQt5, opencv-python or numpy (see ARK_HMI/requirements.txt); set HMI_PY"; exit 1; }
[ -f "$ARK491/ARK_HMI/main.py" ] || { echo "demo: no ARK_HMI in $ARK491; set ARK491"; exit 1; }
if git -C "$ARK491" rev-parse --verify -q origin/main >/dev/null; then
    behind=$(git -C "$ARK491" rev-list --count HEAD..origin/main 2>/dev/null)
    [ "${behind:-0}" -gt 0 ] && echo "demo: note: $ARK491 is $behind commits behind origin/main (Ben's HMI may be old)"
fi

if [ "${SYNC:-1}" != 0 ]; then
    echo "demo: copying $ARKNAV to the rover"
    rsync -a -e "ssh -o ConnectTimeout=10" --exclude __pycache__ "$ARKNAV/arknav/" "$ROVER_SSH:arknav/arknav/" \
        && rsync -a -e "ssh -o ConnectTimeout=10" "$ARKNAV/deploy/" "$ROVER_SSH:arknav/deploy/" \
        || { echo "demo: cannot reach the rover over ssh ($ROVER_SSH)"; exit 1; }
fi

remote "$MODE" || { echo "demo: the rover side did not come up; nothing else started"; exit 1; }

curl -s -m 3 "http://$ROVER_HOST:8833/api/state" >/dev/null || {
    echo "demo: the helm answers on the rover but not from here at http://$ROVER_HOST:8833"; exit 1; }

if [ "${INDOOR:-0}" = 1 ]; then
    # Ben's HMI reads its drop point from mission_config.json once at startup.
    curl -s -m 3 "http://$ROVER_HOST:8833/api/state" | python3 -c '
import json, math, sys
s = json.load(sys.stdin)
d = float(sys.argv[1]) * 0.3048
h = math.radians(s.get("heading_true") or 0.0)
lat, lon = s["lat"], s["lon"]
drop = {"lat": round(lat + d * math.cos(h) / 111120.0, 7),
        "lon": round(lon + d * math.sin(h) / (111120.0 * math.cos(math.radians(lat))), 7)}
json.dump({"drop_point": drop}, open(sys.argv[2], "w"))
' "${DROP_FT:-10}" "$ARK491/ARK_HMI/mission_config.json" || { echo "demo: could not write mission_config.json"; exit 1; }
    echo "demo: indoor: Go to Drop Spot is ${DROP_FT:-10} ft straight ahead of the rover as it sits now"
fi

if [ "${INDOOR:-0}" != 1 ]; then
    # Outdoor: the HMI's Start sends the drop point in mission_config.json. Say how
    # far that is from the rover, or write a new one DROP_FT ahead of it.
    curl -s -m 3 "http://$ROVER_HOST:8833/api/state" | python3 -c '
import json, math, sys
s = json.load(sys.stdin)
ft, path = sys.argv[1], sys.argv[2]
lat, lon, hdg = s.get("lat"), s.get("lon"), s.get("heading_true")
k = 111120.0
if ft:
    if lat is None or hdg is None:
        print("demo: no GPS fix or no compass heading yet, so no drop point was written; run again once the rover has both")
        sys.exit(1)
    d, h = float(ft) * 0.3048, math.radians(hdg)
    drop = {"lat": round(lat + d * math.cos(h) / k, 7),
            "lon": round(lon + d * math.sin(h) / (k * math.cos(math.radians(lat))), 7)}
    json.dump({"drop_point": drop}, open(path, "w"))
    print("demo: drop point written %s ft ahead of the rover, on heading %.0f deg true" % (ft, hdg))
else:
    try:
        drop = json.load(open(path))["drop_point"]
    except (OSError, ValueError, KeyError):
        print("demo: no drop point in %s; Start journey is disabled. Set DROP_FT." % path)
        sys.exit(0)
    if lat is None:
        print("demo: no GPS fix yet, so the distance to the saved drop point is unknown")
        sys.exit(0)
    north = (drop["lat"] - lat) * k
    east = (drop["lon"] - lon) * k * math.cos(math.radians(lat))
    print("demo: saved drop point is %.0f ft from the rover, bearing %.0f deg true"
          % (math.hypot(north, east) / 0.3048, math.degrees(math.atan2(east, north)) % 360))
' "${DROP_FT:-}" "$ARK491/ARK_HMI/mission_config.json" || exit 1
fi

# Video for the HMI: the light stream when it answers from here, else the
# viewer's own stream on 8000 (what the HMI used before 18 Nov).
full_url="http://$ROVER_HOST:8000/stream"
if [ "${VIDEO:-light}" = full ]; then
    video_url=$full_url
    echo "demo: video: full stream from the viewer, $video_url"
elif curl -s -m 3 "http://$ROVER_HOST:$VIDEO_PORT/health" | grep -q '"ok": true'; then
    video_url="http://$ROVER_HOST:$VIDEO_PORT/stream"
    echo "demo: video: light stream, $video_url"
else
    video_url=$full_url
    echo "demo: video: light stream not answering on $VIDEO_PORT; using the full stream, $video_url"
fi

ROVER_HOST=$ROVER_HOST HEARTBEAT_S=${HEARTBEAT_S:-2.0} VIDEO_PORT=$VIDEO_PORT sh "$HERE/linkcheck.sh" 5

echo "demo: opening the HMI"
# Outdoors with DROP_FT the HMI places the drop point that far ahead of the rover
# when Start is pressed (the GPS position moves while the rover sits still).
[ "${INDOOR:-0}" != 1 ] && [ -n "${DROP_FT:-}" ] && export ARK_DROP_FT="$DROP_FT"
ARK_RECORD_DIR="$ARKNAV/field_logs/$(date +%F)"
mkdir -p "$ARK_RECORD_DIR" || echo "demo: cannot make $ARK_RECORD_DIR"
export ARK_RECORD_DIR
export ARK_BATTERY_ATTN_V="${ARK_BATTERY_ATTN_V:-10.5}"
export ARK_BATTERY_FAULT_V="${ARK_BATTERY_FAULT_V:-10.0}"
[ "${WATCH:-0}" = 1 ] && export ARK_WATCH=1
cd "$ARK491/ARK_HMI" && ARK_HELM_URL="http://$ROVER_HOST:8833" ARK_VIDEO_URL="$video_url" exec "$HMI_PY" main.py
