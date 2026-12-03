#!/bin/sh
# Rover integration run: the Pixhawk/M9N as own ship, our own !AIVDO made
# from it, and mock AIS traffic (with the phone as one more vessel) on the
# one NMEA stream, to navigation on this Pi and to the HMI laptop.
#
#   deploy/rover_up.sh                          everything on this Pi
#   HMI=luke-laptop deploy/rover_up.sh          also send to the HMI laptop
#   AIS_URL=socket://luke-laptop:5002 deploy/rover_up.sh
#                                               traffic from a mock on the
#                                               laptop instead (if the phone
#                                               cannot reach this Pi)
#   GPS_URL=socket://127.0.0.1:5001 deploy/rover_up.sh
#                                               no Pixhawk: a mock GPS instead
#
# Settings, all optional:
#   PIXHAWK   serial port (default: the first Holybro/ArduPilot under
#             /dev/serial/by-id, else /dev/ttyACM0)
#   RATE      heading and turn rate asked of the Pixhawk, Hz (default 10)
#   LAT, LON  where the mock traffic is centred (default: the mock's own)
#   RADIUS    traffic radius, nautical miles (default 2)
#   COUNT     simulated vessels (default 12); 0 leaves the phone as the
#             only target
#   OWN_AIS_EVERY  seconds between our own position reports (default 10)
#   PHONE_PORT     the phone page's port (default 8443)
#   PANEL_PORT     UDP port the phone page hears our stream on, to show
#                  what the rover says about itself (default 10111)
#   PY        the Python to run (default .venv/bin/python, else python3)
#   RECORD    file to log every sentence to
#
# Ctrl-C stops both. Stop deploy/cldp.service first if it is running: only
# one program can have the Pixhawk open.

set -e
cd "$(dirname "$0")/.."
if [ -z "$PY" ]; then
    PY=.venv/bin/python
    [ -x "$PY" ] || PY=python3
fi

RATE=${RATE:-10}
RADIUS=${RADIUS:-2}
OWN_AIS_EVERY=${OWN_AIS_EVERY:-10}
PANEL_PORT=${PANEL_PORT:-10111}

if [ -z "$GPS_URL" ] && [ -z "$PIXHAWK" ]; then
    PIXHAWK=$(ls /dev/serial/by-id/*Holybro* /dev/serial/by-id/*ArduPilot* \
              2>/dev/null | head -n 1)
    PIXHAWK=${PIXHAWK:-/dev/ttyACM0}
fi

MOCK_PID=
cleanup() {
    [ -n "$MOCK_PID" ] && kill "$MOCK_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

if [ -z "$AIS_URL" ]; then
    set -- --ais-only --no-transponder --phone-vessel --radius "$RADIUS" \
        --phone-port "${PHONE_PORT:-8443}" --rover-port "$PANEL_PORT"
    [ -n "$COUNT" ] && set -- "$@" --count "$COUNT"
    [ -n "$LAT" ] && set -- "$@" --lat "$LAT" --lon "$LON"
    "$PY" -u -m mock "$@" --interval 60 &
    MOCK_PID=$!
    AIS_URL=socket://127.0.0.1:5002
    sleep 2
fi

if [ -n "$GPS_URL" ]; then
    set -- --gps "$GPS_URL"
else
    set -- --pixhawk "$PIXHAWK" --pixhawk-rate "$RATE"
fi
set -- "$@" --ais "$AIS_URL" --own-ais --own-ais-every "$OWN_AIS_EVERY" \
    --host 127.0.0.1 --host "127.0.0.1:$PANEL_PORT" --wait
[ -n "$HMI" ] && set -- "$@" --host "$HMI"
[ -n "$RECORD" ] && set -- "$@" --record "$RECORD"

echo "run_cldp.py $*"
"$PY" -u run_cldp.py "$@"
