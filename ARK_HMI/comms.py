"""
comms.py - Communication layer between the ARK HMI and the boat.

State source  : L4Link (CLDP/nav/link.py) — live NMEA over UDP 10110, polled
                via snapshot() at 10 Hz. Own ship + AIS targets (L5).
Nav feedback  : polls CLDP/output/nav_feedback.json at 2 Hz.
Video source  : receives JPEG UDP frames from Vision on UDP port 5006.
Outbound      : HTTP JSON to arknav's helm API (NavPathfinding/arknav/API.md),
                not CLDP — CLDP takes no commands (INTERFACES.md). Nothing
                listens on the old UDP :5560/:5561 paths any more.

Helm API, http://rover:8833 (override with ARK_HELM_URL):
    POST /api/heartbeat     {}                                — every 0.2-0.5s, arms/feeds the lost-link watchdog
    POST /api/helm          {"thrust": 0..1, "steer": -1..1}  — manual drive, continuous while driving
    POST /api/target        {"lat": .., "lon": ..}            — send a GPS waypoint
    POST /api/stop          {}                                — latched stop
    POST /api/resume        {}                                — clears a latch, back to auto or manual-zero
    POST /api/override_off  {}                                — hand control back to the autopilot
    GET  /api/state                                           — mode, latched, alerts, etc.

Thrust is sent as the HMI's own -1..1 value, unclamped on our side — the
helm itself clamps to 0..1 (no reverse yet). Sending the full range now means
nothing changes here if/when arknav adds reverse.

Watchdogs implemented here:
  - Comms loss  : L4Link link_age_s (time since the last NMEA sentence) > 2 s → CRITICAL alert
  - GPS fix     : link stale, or own.has_fix() false → WARNING alert; position shown as "Unknown" in the GUI
  - Route dev.  : nav_feedback cross_track_error_m > 50 m → WARNING alert (throttled)
"""

import json
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from datetime import datetime, timedelta, timezone
from pathlib import Path

from PyQt5.QtCore import QObject, QTimer, pyqtSignal
from PyQt5.QtNetwork import QHostAddress, QUdpSocket

from models import BoatState, GPSCoordinate, MapEntry, AlertLevel, SystemStatus

# ---------------------------------------------------------------------------
# Paths and addresses
# ---------------------------------------------------------------------------

_REPO_ROOT   = Path(__file__).resolve().parent.parent
NAV_FEEDBACK = _REPO_ROOT / "CLDP" / "output" / "nav_feedback.json"

# Drop point / home for the Mission buttons — set once, per test location,
# before launch. Never typed live in the GUI: that was the whole point of
# moving this to a file instead of a dialog box. Location-specific, so this
# file is gitignored; see mission_config.json.example for the format.
MISSION_CONFIG = Path(__file__).resolve().parent / "mission_config.json"

# L5 own-ship + AIS: live NMEA over UDP 10110 (CLDP/nav/link.py), not a file —
# CLDP no longer writes ui_latest.json, so the old mtime-polled JSON path is
# gone. INTERFACES.md L5.
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))
from CLDP.nav.link import L4Link

# Vision streams JPEG frames to this port (matches Vision/config.py STREAM_PORT).
# Used when Vision runs on a different machine from the HMI.
VIDEO_LISTEN_PORT = 5006

# Local-machine fallback: Vision also writes the latest JPEG here atomically.
# Used in the integrated run.py setup where both processes are on one laptop.
import os
SHARED_FRAME_PATH = Path(
    os.environ.get("ARK_SHARED_FRAME_PATH",
                   str(_REPO_ROOT / "shared" / "latest_vision_frame.jpg"))
)

# Network camera (Raspberry Pi over Tailscale) — MJPEG over HTTP, served by
# ARK_HMI/pi_camera_stream.py on the Pi. Override with ARK_VIDEO_URL, or set it
# to an empty string to disable and use only the Vision UDP / shared-file paths.
VIDEO_URL = os.environ.get("ARK_VIDEO_URL", "http://rover:8000/stream")
_VIDEO_MAX_FPS = 30

# HMI sends outbound commands to CLDP on this port.
# Still used by the inject_* debug helpers below, which have no arknav
# equivalent yet — those are CLDP-era test-only features, not retargeted.
CMD_HOST = "127.0.0.1"
CMD_PORT = 5560

# arknav's helm HTTP API — drive, target, stop/resume, override_off.
# See NavPathfinding/arknav/API.md for the full reference.
HELM_URL = os.environ.get("ARK_HELM_URL", "http://rover:8833")
_HELM_TIMEOUT_S     = 0.5   # per-request timeout — matches the API doc's own examples
_HEARTBEAT_PERIOD_S = 0.3   # within the API's required 0.2-0.5s band
_STATE_POLL_PERIOD_S = 0.15 # ~7 Hz, within the API's suggested 5-10 Hz

# helm.py only runs as a plain background job on the rover, not a service —
# it dies on any reboot or dropped SSH session. _ensure_helm_running()
# restarts it the same way launch_hmi does in ~/.bashrc, kept in sync with
# that script by hand since there's no shared place for both to read from.
_HELM_SSH_HOST = "ben@rover"
_HELM_START_CMD = (
    "mkdir -p ~/helm_run && cd ~/helm_run && "
    "PYTHONPATH=/home/mustafa/arknav nohup python3 -m arknav.helm "
    "--link /dev/ttyAMA0 --host 100.89.135.93 "
    "--gyro /home/mustafa/arknav/rover_calib.json --api-only "
    "< /dev/null > ~/helm.log 2>&1 & disown"
)
_HELM_RESTART_COOLDOWN_S = 15  # don't spam ssh if override is clicked repeatedly

# ---------------------------------------------------------------------------
# Watchdog thresholds
# ---------------------------------------------------------------------------

_COMMS_STALE_S     = 2.0    # seconds before COMMS LOSS alert fires
_COMMS_ALERT_GAP_S = 5.0    # minimum seconds between repeated COMMS LOSS alerts

# This tailnet's ACLs only let laptops open a connection to the rover, not
# the reverse — CLDP's broadcast is otherwise dropped as an unprompted
# inbound connection. CLDP now sends L5 from a fixed source port (10112,
# not 10110 — NAV already listens there on the rover) specifically so this
# laptop can open a matching path: send from the same socket listening on
# 10110 to rover:10112, and the reply flow rover:10112 -> laptop:10110 is
# then recognized as return traffic, not a new connection. Re-sent well
# under Luke's ~30s state-timeout estimate so the path never lapses.
_CLDP_HOST = "100.89.135.93"    # rover's Tailscale IP
_CLDP_SOURCE_PORT = 10112       # CLDP's --source-port
_CLDP_HELLO_PERIOD_S = 10.0
_NAV_FRESH_S       = 3.0    # nav_feedback.json age threshold for nav_connected
_CROSS_TRACK_WARN_M = 50.0  # metres off track before WARNING fires
_XTE_ALERT_GAP_S   = 10.0  # minimum seconds between repeated XTE alerts

# ---------------------------------------------------------------------------
# DataBridge
# ---------------------------------------------------------------------------

class DataBridge(QObject):
    """
    Bridges CLDP state and Vision video into the GUI, and sends operator
    commands back to the boat.

    Signals
    -------
    state_updated(BoatState)     — new telemetry from ui_latest.json or nav_feedback.json
    alert_triggered(str, str)    — (message, AlertLevel value)
    video_frame_ready(ndarray)   — decoded BGR frame from Vision UDP stream
    """

    state_updated     = pyqtSignal(object)   # BoatState
    alert_triggered   = pyqtSignal(str, str) # (message, AlertLevel value)
    video_frame_ready = pyqtSignal(object)   # numpy BGR frame

    def __init__(self):
        super().__init__()
        self.state = BoatState()
        self._last_comms_alert  = 0.0   # monotonic time of last COMMS LOSS alert
        self._last_xte_alert    = 0.0   # monotonic time of last cross-track alert
        self._was_gps_valid     = True  # for edge-triggered GPS alert
        # Reject shared-frame files written before this session started so a
        # stale frame from a previous run is never shown during Vision's startup.
        self._session_start_wall = time.time()

        # Edge-trigger state for nav_feedback alerts.
        self._prev_phase    = ""
        self._prev_obstacle = False
        self._prev_capsule  = False
        self._prev_manual   = False

        # Mission drop point / home — read once at startup from a local,
        # gitignored config file (never typed in the GUI). Either can be
        # None if not yet configured; the GUI disables the matching button
        # rather than sending a request with no coordinate.
        self.mission_drop_point, self.mission_home = self._load_mission_config()

        # UDP send socket for outbound commands to CLDP
        self._cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # Qt UDP socket for receiving Vision's JPEG stream (remote HMI mode).
        # Bound to AnyIPv4, not LocalHost, so packets arriving over a real
        # network interface (e.g. Tailscale) are actually received — a
        # LocalHost-only bind silently drops everything but loopback traffic.
        self._video_sock = QUdpSocket(self)
        bound = self._video_sock.bind(QHostAddress.AnyIPv4, VIDEO_LISTEN_PORT)
        if not bound:
            # Log to stdout so it survives main.py's stderr redirection.
            print(f"[HMI] Note: UDP port {VIDEO_LISTEN_PORT} unavailable — "
                  f"falling back to shared-file video only.")
        self._video_sock.readyRead.connect(self._on_video_data)

        # L5: live own-ship + AIS from CLDP over UDP 10110 — see CLDP/nav/link.py.
        # Only one listener per machine can bind the port; if something else
        # already has it (e.g. a leftover test listener), this stays None and
        # _poll_state() just no-ops, same failure shape as the helm being
        # unreachable rather than a crash.
        try:
            self._cldp_link = L4Link().start()
        except OSError as exc:
            self._cldp_link = None
            print(f"[HMI] Note: couldn't bind the CLDP NMEA listener ({exc}) — "
                  f"own-ship position and AIS will stay unknown.")
        self._last_cldp_hello = 0.0

        # State polling timer — 10 Hz, matches CLDP's own rate. When nav is
        # connected, nav_feedback owns position/mode/obstacle/capsule instead.
        self._state_timer = QTimer(self)
        self._state_timer.timeout.connect(self._poll_state)
        self._state_timer.start(100)

        # Nav feedback polling timer — 10 Hz (matches NavPathfinding's cycle rate).
        # nav_feedback.json is the single source of truth for the physics world
        # state: position, heading, mode, obstacle, capsule, AIS.
        self._nav_mtime = 0.0
        self._nav_timer = QTimer(self)
        self._nav_timer.timeout.connect(self._poll_nav_feedback)
        self._nav_timer.start(100)

        # Shared-frame polling timer — 10 Hz. Reads the latest JPEG written by
        # Vision on this same machine. Skips when the file hasn't changed.
        # Matches Vision's VISION_PROCESS_HZ — no point polling faster than Vision writes.
        self._shared_frame_mtime = 0.0
        self._frame_timer = QTimer(self)
        self._frame_timer.timeout.connect(self._poll_shared_frame)
        self._frame_timer.start(100)

        # Network camera reader — runs in its own thread so a slow/unreachable
        # host never blocks the GUI.
        self._net_stop = threading.Event()
        self._net_thread = None
        if VIDEO_URL:
            self._net_thread = threading.Thread(
                target=self._net_video_loop, name="net-video", daemon=True)
            self._net_thread.start()

        # Helm link — heartbeat (required by the API the moment any drive
        # command is sent) and a state poll for mode/latched/alerts. Both run
        # in background threads so a slow/unreachable rover never blocks the
        # GUI, same reasoning as the video reader.
        self._helm_stop = threading.Event()
        self._prev_latched      = False
        self._prev_latch_reason = None
        self._seen_alert_times  = set()   # dedupe /api/state's rolling alert list
        self._last_helm_restart_attempt = 0.0   # monotonic, debounces _ensure_helm_running
        self._heartbeat_thread = threading.Thread(
            target=self._heartbeat_loop, name="helm-heartbeat", daemon=True)
        self._heartbeat_thread.start()
        self._helm_state_thread = threading.Thread(
            target=self._helm_state_loop, name="helm-state", daemon=True)
        self._helm_state_thread.start()

    # ------------------------------------------------------------------
    # Network camera reader — MJPEG over HTTP (Pi over Tailscale)
    # ------------------------------------------------------------------

    def _net_video_loop(self):
        import cv2
        min_interval = 1.0 / _VIDEO_MAX_FPS
        connected = False
        while not self._net_stop.is_set():
            cap = cv2.VideoCapture(
                VIDEO_URL, cv2.CAP_FFMPEG,
                [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 2000,
                 cv2.CAP_PROP_READ_TIMEOUT_MSEC, 2000],
            )
            if not cap.isOpened():
                cap.release()
                self._net_stop.wait(3.0)
                continue

            last_emit = 0.0
            while not self._net_stop.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    break
                if not connected:
                    connected = True
                    self.alert_triggered.emit(
                        f"Camera stream connected ({VIDEO_URL})",
                        AlertLevel.INFO.value,
                    )
                now = time.monotonic()
                if now - last_emit >= min_interval:
                    last_emit = now
                    self.video_frame_ready.emit(frame)
            cap.release()

            if connected and not self._net_stop.is_set():
                connected = False
                self.alert_triggered.emit(
                    "Camera stream lost — reconnecting",
                    AlertLevel.WARNING.value,
                )
            self._net_stop.wait(1.0)

    def shutdown(self):
        # Join so the thread is out of ffmpeg before interpreter teardown —
        # a daemon thread still in native code aborts the process on exit.
        self._net_stop.set()
        if self._net_thread is not None:
            self._net_thread.join(timeout=2.5)
        self._helm_stop.set()
        self._heartbeat_thread.join(timeout=1.5)
        self._helm_state_thread.join(timeout=1.5)
        if self._cldp_link is not None:
            self._cldp_link.stop()   # releases UDP 10110 for the next launch

    # ------------------------------------------------------------------
    # Helm HTTP helper — used only from background threads, never the Qt
    # main thread, so a slow/unreachable rover can't freeze the GUI.
    # ------------------------------------------------------------------

    def _helm_request(self, path: str, body: dict | None = None):
        """POST (body given) or GET (body None) to the helm API. Returns the
        parsed JSON dict, or None on any network/HTTP/parse failure — every
        caller already treats a dropped request as fire-and-forget, matching
        the old UDP behaviour."""
        url = HELM_URL + path
        try:
            if body is not None:
                data = json.dumps(body).encode("utf-8")
                req = urllib.request.Request(
                    url, data=data, method="POST",
                    headers={"Content-Type": "application/json"},
                )
            else:
                req = urllib.request.Request(url, method="GET")
            with urllib.request.urlopen(req, timeout=_HELM_TIMEOUT_S) as resp:
                return json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            # 400/409 are documented, expected outcomes (e.g. /api/helm while
            # latched) — still parse the body so callers can see "error".
            try:
                return json.loads(exc.read().decode("utf-8"))
            except (ValueError, OSError):
                return None
        except (urllib.error.URLError, OSError, ValueError, TimeoutError):
            return None   # rover unreachable — fire-and-forget, same as the old UDP path

    def _heartbeat_loop(self):
        while not self._helm_stop.is_set():
            self._helm_request("/api/heartbeat", {})
            self._helm_stop.wait(_HEARTBEAT_PERIOD_S)

    def _helm_state_loop(self):
        while not self._helm_stop.is_set():
            state = self._helm_request("/api/state")
            if state is not None:
                self._handle_helm_state(state)
            self._helm_stop.wait(_STATE_POLL_PERIOD_S)

    def _handle_helm_state(self, state: dict):
        """Surface the helm's latch/alert state as HMI alerts, and record the
        real latch on self.state so the GUI's stop/resume control follows the
        server rather than a locally-guessed toggle — the helm can latch on
        its own (e.g. "heartbeat lost"), and the GUI must reflect that.
        Does not touch position/telemetry — those still come from
        CLDP/nav_feedback until that polling is switched over separately."""
        latched = bool(state.get("latched", False))
        reason  = state.get("latch_reason")
        if latched and (not self._prev_latched or reason != self._prev_latch_reason):
            self.alert_triggered.emit(
                f"Rover stopped — {reason or 'latched'}",
                AlertLevel.CRITICAL.value,
            )
            if reason == "heartbeat lost":
                # This specific latch is a mechanical side effect of the HMI
                # itself having been briefly closed or restarted — the gap
                # between the old heartbeat stopping and this one starting.
                # If we're seeing it via a successful /api/state poll, this
                # HMI instance is already back online and heartbeating, so
                # there's nothing left for a human to confirm — clear it
                # automatically. An operator-triggered stop (reason "stop")
                # is left alone; that one still needs an explicit resume.
                self.send_resume()
        elif self._prev_latched and not latched:
            self.alert_triggered.emit("Rover resumed", AlertLevel.INFO.value)
        self._prev_latched, self._prev_latch_reason = latched, reason

        self.state.helm_latched      = latched
        self.state.helm_latch_reason = reason
        self.state_updated.emit(self.state)

        for alert in state.get("alerts", []) or []:
            key = (alert.get("time_utc"), alert.get("code"))
            if key in self._seen_alert_times:
                continue
            self._seen_alert_times.add(key)
            level = {"critical": AlertLevel.CRITICAL.value,
                     "warn":     AlertLevel.WARNING.value}.get(
                         alert.get("level"), AlertLevel.INFO.value)
            self.alert_triggered.emit(alert.get("text", alert.get("code", "")), level)
        # Keep the dedupe set from growing forever across a long session.
        if len(self._seen_alert_times) > 200:
            self._seen_alert_times = set(list(self._seen_alert_times)[-100:])

    # ------------------------------------------------------------------
    # State polling — L5 own-ship + AIS from L4Link (live UDP 10110 NMEA)
    # ------------------------------------------------------------------

    def _poll_state(self):
        if self._cldp_link is None:
            return

        now_mono = time.monotonic()
        if now_mono - self._last_cldp_hello >= _CLDP_HELLO_PERIOD_S:
            self._last_cldp_hello = now_mono
            try:
                self._cldp_link._sock.sendto(b"", (_CLDP_HOST, _CLDP_SOURCE_PORT))
            except OSError:
                pass   # rover unreachable right now — fire and forget, same as elsewhere

        snap = self._cldp_link.snapshot()
        own  = snap["own"]
        link_age = snap["link_age_s"]   # None until the first sentence ever arrives

        # When nav_feedback is live, NavPathfinding owns position/mode/obstacle/capsule;
        # this path only contributes AIS targets then. Otherwise this is the only
        # own-ship source there is.
        nav_owns = self.state.nav_connected

        link_fresh = link_age is not None and link_age <= _COMMS_STALE_S
        gps_valid     = link_fresh and bool(own.get("has_fix"))
        heading_valid = link_fresh and own.get("heading_deg") is not None

        if not nav_owns:
            # Unknown fields come back as None (never 0) — only trust each
            # field when its own signal says so, so a lost link or no fix
            # doesn't freeze the GUI on the last good numbers. The GUI shows
            # "Unknown" on !gps_valid / !heading_valid. Heading comes from
            # the compass (HDT), independent of the GPS fix that speed and
            # course need — a rover sitting with no sky view can still have
            # a real heading, so it gets its own validity check.
            if gps_valid:
                self.state.position = GPSCoordinate(
                    latitude=own["lat"], longitude=own["lon"],
                )
                self.state.course = own.get("cog_deg") or 0.0
                self.state.speed  = own.get("sog_kn") or 0.0
            if heading_valid:
                self.state.heading = own["heading_deg"]

            self.state.status = (SystemStatus.CONNECTED if link_fresh
                                  else SystemStatus.DISCONNECTED)

            self.state.gps_valid     = gps_valid
            self.state.heading_valid = heading_valid
            if not gps_valid and self._was_gps_valid:
                self.alert_triggered.emit(
                    "GPS link lost — position unknown" if not link_fresh
                    else "GPS fix lost — position unknown",
                    AlertLevel.WARNING.value,
                )
            elif gps_valid and not self._was_gps_valid:
                self.alert_triggered.emit("GPS fix restored", AlertLevel.INFO.value)
            self._was_gps_valid = gps_valid

        # AIS targets — always merged in, regardless of nav_owns, same as before.
        ais_entries: list[MapEntry] = []
        for t in snap["targets"]:
            if t.get("lat") is None or t.get("lon") is None:
                continue   # no fix on this target yet
            age = t.get("age_s")
            ts = (datetime.now(timezone.utc) - timedelta(seconds=age)
                  if age is not None else None)
            ais_entries.append(MapEntry(
                source       = "ais",
                object_class = "vessel",
                latitude     = t["lat"],
                longitude    = t["lon"],
                heading      = t.get("heading_deg") or 0.0,
                speed_kts    = t.get("sog_kn") or 0.0,
                mmsi         = str(t.get("mmsi", "")),
                last_updated = ts,
            ))
        self.state.ais_status = "live" if ais_entries else "none"

        if nav_owns:
            nav_entries = [e for e in self.state.obstacle_map
                           if e.source in ("nav", "beacon")]
            self.state.obstacle_map = nav_entries + ais_entries
        else:
            self.state.obstacle_map = ais_entries

        self.state_updated.emit(self.state)

        # ── Comms-loss watchdog ───────────────────────────────────────────
        if not link_fresh:
            now_mono = time.monotonic()
            if now_mono - self._last_comms_alert >= _COMMS_ALERT_GAP_S:
                self._last_comms_alert = now_mono
                message = (f"COMMS LOSS — last CLDP data {link_age:.0f} s ago"
                           if link_age is not None else "COMMS LOSS — no CLDP data received yet")
                self.alert_triggered.emit(message, AlertLevel.CRITICAL.value)

    # ------------------------------------------------------------------
    # Nav feedback polling — reads nav_feedback.json written by NavPathfinding
    # ------------------------------------------------------------------

    def _poll_nav_feedback(self):
        try:
            mtime = NAV_FEEDBACK.stat().st_mtime
        except (FileNotFoundError, OSError):
            if self.state.nav_connected:
                self.state.nav_connected = False
                self.state_updated.emit(self.state)
            return
        if mtime == self._nav_mtime:
            return
        self._nav_mtime = mtime

        try:
            data = json.loads(NAV_FEEDBACK.read_text(encoding="utf-8"))
        except (json.JSONDecodeError, OSError):
            if self.state.nav_connected:
                self.state.nav_connected = False
                self.state_updated.emit(self.state)
            return

        # ── Freshness check ───────────────────────────────────────────────
        ts_str = data.get("timestamp")
        if ts_str:
            try:
                ts    = datetime.fromisoformat(ts_str.replace("Z", "+00:00"))
                age_s = (datetime.now(timezone.utc) - ts).total_seconds()
                self.state.nav_connected = age_s < _NAV_FRESH_S
            except (ValueError, TypeError):
                self.state.nav_connected = False
        else:
            self.state.nav_connected = False

        if not self.state.nav_connected:
            self.state_updated.emit(self.state)
            return

        # ── nav_feedback is the ground truth — set ALL world-state fields ─
        # Position + orientation
        own_lat = data.get("own_lat")
        own_lon = data.get("own_lon")
        if own_lat is not None and own_lon is not None:
            self.state.position  = GPSCoordinate(latitude=float(own_lat),
                                                 longitude=float(own_lon))
            self.state.gps_valid = True
        own_hdg = data.get("own_heading")
        if own_hdg is not None:
            self.state.heading = float(own_hdg)

        # Mode, status, override, obstacle
        mode = data.get("active_mode", "unknown")
        self.state.active_mode       = mode
        self.state.mission_phase     = data.get("mission_phase", mode)
        self.state.manual_override   = bool(data.get("manual_override", False))
        self.state.obstacle_detected = bool(data.get("obstacle_detected", False))
        self.state.cross_track_error_m = float(data.get("cross_track_error_m", 0.0))

        # Map mode string → SystemStatus
        if self.state.manual_override:
            self.state.status = SystemStatus.MANUAL_OVERRIDE
        elif self.state.obstacle_detected:
            self.state.status = SystemStatus.AUTONOMOUS
        else:
            self.state.status = SystemStatus.AUTONOMOUS

        # AIS COLREGs from nav cascade
        nav_ais = data.get("ais_status")
        if nav_ais is not None:
            self.state.ais_status = nav_ais

        # Capsule GPS (D key → capsule star on map; C key → None clears it)
        cap_lat = data.get("capsule_lat")
        cap_lon = data.get("capsule_lon")
        if cap_lat is not None and cap_lon is not None:
            self.state.target = GPSCoordinate(latitude=float(cap_lat),
                                              longitude=float(cap_lon))
        else:
            self.state.target = None

        # ── Obstacle MapEntry — keeps the red X on the tactical map ──────
        # Replace any previous "nav" obstacle entry with the current one.
        nav_entries = [e for e in self.state.obstacle_map if e.source != "nav"]
        obs_lat = data.get("obstacle_lat")
        obs_lon = data.get("obstacle_lon")
        if self.state.obstacle_detected and obs_lat is not None and obs_lon is not None:
            nav_entries.append(MapEntry(
                source       = "nav",
                object_class = "obstacle",
                latitude     = float(obs_lat),
                longitude    = float(obs_lon),
            ))
        self.state.obstacle_map = nav_entries

        # ── Nav-overlay geometry for map_panel.py ─────────────────────────
        nemo = data.get("point_nemo")
        self.state.point_nemo     = GPSCoordinate(nemo[0], nemo[1]) if nemo else None
        self.state.orbit_radius_m = float(data.get("orbit_radius_m") or 0.0)
        sr = data.get("search_radius_m")
        self.state.search_radius_m = float(sr) if sr is not None else None
        self.state.handoff_dist_m  = float(data.get("handoff_dist_m") or 50.0)
        tgt = data.get("nav_target_gps")
        self.state.nav_target_gps  = GPSCoordinate(tgt[0], tgt[1]) if tgt else None

        # Battery — prefer nav_feedback value when it differs from default
        batt_fb = data.get("battery_pct")
        if batt_fb is not None:
            self.state.battery = float(batt_fb)

        # ── Edge-triggered alerts from nav state changes ──────────────────
        phase = self.state.mission_phase
        if phase != self._prev_phase and self._prev_phase:
            self.alert_triggered.emit(
                f"Mission phase → {phase}",
                AlertLevel.INFO.value,
            )
        self._prev_phase = phase

        obs = self.state.obstacle_detected
        if obs and not self._prev_obstacle:
            self.alert_triggered.emit(
                "OBSTACLE DETECTED — evasive action",
                AlertLevel.WARNING.value,
            )
        elif not obs and self._prev_obstacle:
            self.alert_triggered.emit(
                "Obstacle cleared — resuming course",
                AlertLevel.INFO.value,
            )
        self._prev_obstacle = obs

        cap_present = cap_lat is not None
        if cap_present and not self._prev_capsule:
            self.alert_triggered.emit(
                "Capsule acquired — routing to capsule GPS",
                AlertLevel.INFO.value,
            )
        elif not cap_present and self._prev_capsule:
            self.alert_triggered.emit(
                "Capsule signal lost (C key or out of range)",
                AlertLevel.WARNING.value,
            )
        self._prev_capsule = cap_present

        manual = self.state.manual_override
        if manual and not self._prev_manual:
            self.alert_triggered.emit(
                "MANUAL OVERRIDE active — arrow keys to drive",
                AlertLevel.WARNING.value,
            )
        elif not manual and self._prev_manual:
            self.alert_triggered.emit(
                "Autonomous mode resumed",
                AlertLevel.INFO.value,
            )
        self._prev_manual = manual

        # ── Cross-track error watchdog ────────────────────────────────────
        xte = abs(self.state.cross_track_error_m)
        if xte > _CROSS_TRACK_WARN_M:
            now_mono = time.monotonic()
            if now_mono - self._last_xte_alert >= _XTE_ALERT_GAP_S:
                self._last_xte_alert = now_mono
                self.alert_triggered.emit(
                    f"Route deviation: {xte:.0f} m off track",
                    AlertLevel.WARNING.value,
                )

        self.state_updated.emit(self.state)

    # ------------------------------------------------------------------
    # Video frame receiver — called by QUdpSocket.readyRead
    # ------------------------------------------------------------------

    def _on_video_data(self):
        import cv2
        import numpy as np
        while self._video_sock.hasPendingDatagrams():
            size   = self._video_sock.pendingDatagramSize()
            data, _, _ = self._video_sock.readDatagram(size)
            try:
                buf   = np.frombuffer(bytes(data), dtype=np.uint8)
                frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
                if frame is not None:
                    self.video_frame_ready.emit(frame)
            except Exception:
                pass  # malformed packet — skip silently

    # ------------------------------------------------------------------
    # Shared-frame poller — reads JPEG written by Vision on this machine
    # ------------------------------------------------------------------

    def _poll_shared_frame(self):
        try:
            mtime = SHARED_FRAME_PATH.stat().st_mtime
        except (FileNotFoundError, OSError):
            return
        if mtime < self._session_start_wall:
            return  # stale file from a previous run — wait for Vision to write a fresh one
        if mtime == self._shared_frame_mtime:
            return
        self._shared_frame_mtime = mtime

        import cv2
        import numpy as np
        try:
            data = SHARED_FRAME_PATH.read_bytes()
        except OSError:
            return
        buf   = np.frombuffer(data, dtype=np.uint8)
        frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if frame is not None:
            self.video_frame_ready.emit(frame)

    # ------------------------------------------------------------------
    # Outbound commands — HTTP JSON to arknav's helm (NavPathfinding/arknav/API.md)
    # ------------------------------------------------------------------

    def send_manual_command(self, throttle: float, steering: float):
        """Manual drive. Call continuously while driving; the helm zeroes
        out after 1s of silence."""
        threading.Thread(
            target=self._helm_request,
            args=("/api/helm", {"thrust": throttle, "steer": steering}),
            daemon=True,
        ).start()

    def _ensure_helm_running(self):
        """Best-effort: if the helm isn't answering at all (not just
        latched — a real connection failure), start it on the rover over
        SSH. Debounced so repeated override clicks don't spam SSH
        attempts; a no-op once the helm actually answers."""
        now = time.monotonic()
        if now - self._last_helm_restart_attempt < _HELM_RESTART_COOLDOWN_S:
            return
        if self._helm_request("/api/state") is not None:
            return
        self._last_helm_restart_attempt = now
        try:
            subprocess.run(
                ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6",
                 _HELM_SSH_HOST, _HELM_START_CMD],
                timeout=10, capture_output=True,
            )
        except (subprocess.SubprocessError, OSError):
            pass

    def send_override_command(self, enabled: bool):
        """Toggle manual override. Turning it on needs no call — the helm
        enters manual the instant /api/helm is sent. Turning it off zeroes
        drive first, then hands control back to the autopilot — in that
        order, on one thread. Two separate threads here used to race: if
        override_off landed before the zero command, the stray zero would
        grab manual control right back, and the rover would never actually
        head home."""
        if enabled:
            threading.Thread(target=self._ensure_helm_running, daemon=True).start()
        else:
            def _hand_back():
                self._helm_request("/api/helm", {"thrust": 0.0, "steer": 0.0})
                self._helm_request("/api/override_off", {})
            threading.Thread(target=_hand_back, daemon=True).start()

    def send_resume(self):
        """Clear a latched stop. Continues to the stored target if there is
        one, otherwise sits in manual at zero thrust."""
        threading.Thread(
            target=self._helm_request, args=("/api/resume", {}), daemon=True,
        ).start()

    def send_stop(self):
        """Halt immediately and latch — highest priority, overrides manual
        driving and pauses the mission state machine, from any mode.
        Stays halted until send_resume()."""
        threading.Thread(
            target=self._helm_request, args=("/api/stop", {}), daemon=True,
        ).start()

    @staticmethod
    def _load_mission_config():
        """Read mission_config.json once at startup. Returns (drop_point,
        home), each a GPSCoordinate or None if missing/invalid — never
        raises, since a missing config file just means those buttons start
        disabled, not a startup failure."""
        try:
            data = json.loads(MISSION_CONFIG.read_text(encoding="utf-8"))
        except (FileNotFoundError, json.JSONDecodeError, OSError):
            return None, None

        def _point(key):
            raw = data.get(key)
            if not raw or "lat" not in raw or "lon" not in raw:
                return None
            try:
                return GPSCoordinate(latitude=float(raw["lat"]), longitude=float(raw["lon"]))
            except (TypeError, ValueError):
                return None

        return _point("drop_point"), _point("home")

    def _send_mission_event(self, body: dict, label: str):
        """POST /api/mission — the real recovery mission state machine
        (NavPathfinding/arknav/API.md). Runs transit -> orbit -> search ->
        approach -> handoff -> return -> arrived on its own; start, dropped
        and aboard are its three deliberate operator steps."""
        def _send():
            result = self._helm_request("/api/mission", body)
            if not result or not result.get("ok"):
                err = (result or {}).get("error", "no response from rover")
                self.alert_triggered.emit(f"{label} rejected: {err}", AlertLevel.WARNING.value)
        threading.Thread(target=_send, daemon=True).start()

    def send_mission_start(self):
        """Begin the recovery mission at the configured drop point. No-op
        if it isn't configured — the GUI is expected to disable the button
        in that case, this is just a second guard."""
        if self.mission_drop_point is None:
            return
        body = {"event": "start", "drop": {
            "lat": self.mission_drop_point.latitude, "lon": self.mission_drop_point.longitude,
        }}
        if self.mission_home is not None:
            body["home"] = {"lat": self.mission_home.latitude, "lon": self.mission_home.longitude}
        self._send_mission_event(body, "Mission start")

    def send_mission_aboard(self):
        """Capsule is aboard — go home. No coordinate needed; NAV already
        has home, from the start call (explicit, or defaulted to wherever
        the vessel was when the mission started)."""
        self._send_mission_event({"event": "aboard"}, "Go Home")

    def send_inject_vessel(self, lat: float, lon: float,
                           heading: float = 0.0, speed_kts: float = 0.0):
        """Place a simulated AIS vessel at (lat, lon) in CLDP's obstacle map."""
        self._send_cmd({
            "type": "inject_vessel",
            "lat": lat, "lon": lon,
            "heading": heading, "speed_kts": speed_kts,
        })

    def send_inject_obstacle(self, lat: float, lon: float):
        """Place a stationary obstacle at (lat, lon) in CLDP's obstacle map."""
        self._send_cmd({"type": "inject_obstacle", "lat": lat, "lon": lon})

    def send_clear_injections(self):
        """Remove all operator-injected vessels from CLDP."""
        self._send_cmd({"type": "clear_injections"})

    def _send_cmd(self, payload: dict):
        try:
            self._cmd_sock.sendto(
                json.dumps(payload).encode("utf-8"),
                (CMD_HOST, CMD_PORT),
            )
        except OSError:
            pass  # CLDP not listening yet — fire and forget

