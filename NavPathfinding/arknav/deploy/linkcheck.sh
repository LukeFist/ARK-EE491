#!/bin/sh
# Link check from this Mac to the rover, the way the HMI talks to it: a fresh
# HTTP request to the helm's /api/state four times a second (a new connection
# each time, as the HMI makes for every heartbeat), plus whether Tailscale
# reaches the rover directly or through a relay. Safe to run at any time,
# including while the camera stream is flowing; it changes nothing.
#
#   deploy/linkcheck.sh [SECONDS]      (default 5)
#
# Prints one line: average and worst round trip, how many requests failed (no
# answer within 2 s), and the Tailscale path. A second line appears only when
# the link is weak: worst over half the helm's heartbeat limit, any failure, or
# a relayed path. When the light video stream is up and someone is watching,
# a third line gives its bit rate.
#
# Settings, all optional:
#   ROVER_HOST   the rover's Tailscale name (default rover)
#   HEARTBEAT_S  heartbeat limit to judge against when the helm does not report
#                one (default 2.0); the helm's own figure from /api/state wins.
#                off, or a helm with no heartbeat limit (heartbeat.limit "off"):
#                judged against 2.0
#   VIDEO_PORT   the light video stream's port (default 8010)
#   HELM_PORT    the helm's port (default 8833)

set -u
ROVER_HOST=${ROVER_HOST:-rover}
SECS=${1:-5}
exec python3 - "$ROVER_HOST" "$SECS" "${HEARTBEAT_S:-2.0}" "${VIDEO_PORT:-8010}" "${HELM_PORT:-8833}" <<'EOF'
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
import urllib.request

host, secs, video_port, helm_port = sys.argv[1], float(sys.argv[2]), sys.argv[4], sys.argv[5]
JUDGE_OFF_S = 2.0   # the limit to judge the link against when there is no heartbeat limit
try:
    hb_default = float(sys.argv[3])
except ValueError:
    hb_default = JUDGE_OFF_S      # HEARTBEAT_S=off
RATE = 4.0          # requests a second
TIMEOUT = 2.0       # a request with no answer in this long counts as failed

# Tailscale path, found while the requests run.
ts_result = {"path": "Tailscale path unknown", "relayed": False}


def tailscale_path():
    exe = shutil.which("tailscale")
    if exe is None:
        app = "/Applications/Tailscale.app/Contents/MacOS/Tailscale"
        exe = app if os.access(app, os.X_OK) else None
    if exe is None:
        ts_result["path"] = "Tailscale not found on this Mac"
        return
    try:
        out = subprocess.run([exe, "ping", "-c", "3", "--timeout", "2s", host],
                             capture_output=True, text=True, timeout=secs + 4).stdout
    except (OSError, subprocess.TimeoutExpired):
        return
    pongs = [l for l in out.splitlines() if l.startswith("pong")]
    if not pongs:
        return
    last = pongs[-1]
    m = re.search(r"via DERP\(([^)]*)\)", last)
    if m:
        ts_result.update(path="Tailscale relayed (DERP %s)" % m.group(1), relayed=True)
    elif "relay" in last:
        ts_result.update(path="Tailscale relayed", relayed=True)
    elif " via " in last:
        ts_result.update(path="Tailscale direct", relayed=False)


th = threading.Thread(target=tailscale_path, daemon=True)
th.start()

url = "http://%s:%s/api/state" % (host, helm_port)
times, failures, hbs = [], [], []
n = max(1, int(round(secs * RATE)))


def probe():
    start = time.monotonic()
    try:
        with urllib.request.urlopen(url, timeout=TIMEOUT) as r:
            body = r.read()
        times.append(time.monotonic() - start)
        try:
            hb = json.loads(body).get("heartbeat") or {}
            hbs.append(JUDGE_OFF_S if hb.get("limit") == "off" else hb.get("timeout_s"))
        except ValueError:
            pass
    except Exception:
        failures.append(1)


# Each request on its own thread at a fixed rate, as the HMI sends heartbeats,
# so a dead link costs at most SECONDS plus 2 s.
probes = []
t0 = time.monotonic()
for i in range(n):
    delay = t0 + i / RATE - time.monotonic()
    if delay > 0:
        time.sleep(delay)
    p = threading.Thread(target=probe, daemon=True)
    p.start()
    probes.append(p)
for p in probes:
    p.join(timeout=max(0.0, t0 + secs + TIMEOUT + 0.5 - time.monotonic()))
failed = n - len(times)
hb = next((h for h in hbs if h), None)
th.join(timeout=max(0.0, t0 + secs + 3 - time.monotonic()))
hb = float(hb) if hb else hb_default

if times:
    avg, worst = 1000 * sum(times) / len(times), 1000 * max(times)
    rtt = "average %.0f ms, worst %.0f ms" % (avg, worst)
else:
    worst = None
    rtt = "no answers"
print("demo: link to %s over %.0f s: %s, %d of %d failed, %s"
      % (host, secs, rtt, failed, n, ts_result["path"]))

bad = []
if worst is not None and worst > 500 * hb:
    bad.append("worst %.0f ms is over %.0f ms (half the %.1f s heartbeat limit)" % (worst, 500 * hb, hb))
if failed:
    bad.append("%d of %d requests failed" % (failed, n))
if ts_result["relayed"]:
    bad.append(ts_result["path"] + ", not direct")
if bad:
    print("demo: LINK WEAK: " + "; ".join(bad))

try:
    with urllib.request.urlopen("http://%s:%s/health" % (host, video_port), timeout=1.5) as r:
        v = json.loads(r.read())
    if v.get("clients"):
        print("demo: light video now: %.2f Mbit/s to %d viewer%s, %.1f frames a second, camera feed %s"
              % (v.get("mbit_per_s_out", 0), v["clients"], "" if v["clients"] == 1 else "s",
                 v.get("fps_out", 0), "up" if v.get("source_up") else "DOWN"))
except Exception:
    pass
EOF
