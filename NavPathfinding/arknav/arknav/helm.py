"""The helm: a page on this Mac that drives the rover like a boat.

Two modes. Manual: the page sets throttle (0..1) and rudder (-1..1, positive
turns left); if the page stops sending for DEADMAN_S, both go to zero and the
boat coasts. Autopilot: a target lat/lon is set and guidance.py works the
throttle and rudder; any manual input takes the helm back, and override off
hands it back to the autopilot with the same target.

Stop latches: the rover holds still until resume, whatever else arrives. Once
a heartbeat has been heard, missing one for HEARTBEAT_S latches a stop too.
The calls are listed in API.md.

Ten times a second the loop steps the boat physics and sends the resulting
speed and turn rate to the rover as {"T":13,"X":v,"Z":r}.

    python -m arknav.helm                               # dry, no rover
    python -m arknav.helm --link /dev/cu.usbserial-XXXX
    python -m arknav.helm --link http://192.168.4.1
    python -m arknav.helm --list                        # serial ports on this Mac
    python -m arknav.helm --link <url> --check          # connection check, wheels stay still
    python -m arknav.helm --link /dev/ttyAMA0 --host <tailscale ip>   # on the rover's Pi
    ... --gyro rover_calib.json     # closed loop: steer by the rover's measured heading
    ... --api-only                  # serve the API without the page, for operator runs
    ... --arrive 0.05               # arrival radius in metres, for floor tests
    ... --log                       # write every tick to helm_<time>.csv (on by default with --gyro)
    ... --relay                     # L10: NMEA off the board plus $HCHDT to CLDP on TCP 10111
    ... --heading 87                # true heading the vessel points at Reset (default 0, north)
    ... --l4                        # read GPS and compass from CLDP (L4) and log them beside odometry
    ... --l4 --gps                  # Navigation steers by the GPS fix and the compass
    ... --l4 fake --gps             # the same on the Mac: a made up GPS and compass over the sim
    ... --vision                    # L1: read Vision's detections on UDP 5005, track the capsule, log every one
    ... --gyro rover_calib.json --imu pixhawk --l4   # heading and turn rate from the Pixhawk, distance from the wheels
    ... --l4 fake --gps --vision 5005               # the whole mission on the Mac (made up GPS and AIS; L1 from a test sender)
    ... --dodge legacy              # go round obstacles the 17 Nov way, with the 17 Nov rover drive (default smooth)
    ... --heartbeat-s 2.0           # heartbeat limit once armed (default 1.0 s); off: a lost link never stops the rover
    ... --vision-silent-s 3.0       # Vision silent this long ends the capsule approach with a stop (default 1.0 s)
    ... --record / --no-record      # run_<time>.jsonl, the full run recording (arknav/record.py); on with the CSV log
    ... --capsule-memory off        # no capsule memory: a lost track searches, as before 18 Nov (default on)
    ... --capsule-corridor off      # every obstacle counts in the approach, as before 18 Nov (default on)
    --link sim --gyro CALIB --imu pixhawk --l4 fake --gps --vision 5005   # the rover's code path on the Mac (tools/rehearse.py)

With --gyro, the autopilot and the map see the rover's real heading (gyro)
and position (wheel encoders) instead of the sim, and the turn rate the
physics asks for is held by measuring it, not assumed. The physics still
shapes how the boat responds to throttle and rudder.

The gyro only measures turns, so the true heading at the start comes from
outside (a phone compass for now): --heading at startup, or the heading field
on the page, which Reset applies.

With --l4, the helm reads Luke's L4 every tick: GPS lat/lon and the Pixhawk
compass (gnss.py). The first fix becomes the map origin, and Reset moves it to
the current fix, so odometry and GPS start from the same point and the log
holds both. With --gps as well, Navigation's Fix is the GPS position and the
compass heading (carried between compass readings by the gyro), and guidance
and progress use the ROVER_GPS presets. No fix yet means no target is taken.

With --vision, the helm reads Vision's L1 detections every tick (vision.py),
places each one on the map with the pose from when its frame was taken, and
keeps a capsule track from the confident ones. Every detection goes to
vision_<time>.csv. The capsule approach (approach.py, the Approach button or
/api/approach) steers by it; nothing else does.

With --imu pixhawk (needs --gyro for the wheel scale, and --l4), the heading
and the turn rate come from the Pixhawk through L4 instead of the rover
board's gyro, with no bias step and no heading at Reset: the heading is
already degrees true. Position is still the wheel encoders, from the start.

The mission (mission.py, /api/mission) runs the phases of a recovery in order:
transit, orbit, search, approach, handoff, return. AIS traffic from L4
(colregs.py) changes every autopilot heading request: give way or stand on.
Then obstacles Vision sees (obstacles.py, with --vision) change it again: the
vessel goes round any confirmed obstacle in its path, in every phase.
"""

import argparse
import csv
import json
import math
import threading
import time
from dataclasses import replace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from arknav import mission as missions
from arknav import record
from arknav.approach import APPROACH, FLOOR_MEMORY, HANDOFF, ROVER_MEMORY, Approach, CapsuleMemory
from arknav.colregs import ROVER_WIDE, Avoidance
from arknav.obstacles import ObstacleMap, make_dodge, toward_capsule
from arknav.frames import heading_to_true_deg, latlon_to_local, local_to_latlon, true_deg_to_heading
from arknav.gnss import L4_PORT, FakeL4, L4Source, open_cldp
from arknav.vision import L1_PORT, VisionLink, VisionParams, VisionSource
from arknav.guidance import (AUTO, MANUAL, ROVER, ROVER_GPS, ROVER_GPS_LEGACY, ROVER_LEGACY, STOP, STOPPED, Fix,
                             Guidance, NavCommand, wrap180)
from arknav.physics import CommandPacket, VesselState
from arknav.progress import ROVER as PROGRESS_ODO
from arknav.progress import ROVER_GPS as PROGRESS_GPS
from arknav.progress import ProgressMonitor, utc_now
from arknav.relay import HDT_EVERY_S, NmeaRelay, is_nmea
from arknav.rover import (LEGACY_DRIVE, SMOOTH_DRIVE, AttitudeOdometry, GyroOdometry, Rover, RoverVessel,
                          TurnRateLoop, load_calib, open_link)
from arknav.vessel import SimVessel

PORT = 8833
TICK_S = 0.1
MAX_DT = 0.25       # a stalled tick is not integrated as one long step
DEADMAN_S = 1.0
HEARTBEAT_S = 1.0   # once armed, this long without a heartbeat latches a stop
# With --heartbeat-s off, /api/state reports this as heartbeat.timeout_s (and heartbeat.limit "off"): an HMI may
# divide timeout_s, so it stays a finite number rather than null.
HEARTBEAT_OFF_REPORT_S = 86400.0
PAGE_HEADER = "X-Helm-Page"   # sent by helm.html; /api/reset needs it
TRACK_POINTS = 600
# A trail point every 0.10 m (was 0.02 until 19 Nov 2026): 600 points now cover 60 m (197 ft), a whole
# demo journey, where they covered the last 12 m (40 ft). The trail goes out in every /api/state reply,
# rounded to the centimetre: at full precision it was 42 bytes a point, about 25 KB of a 31 KB reply
# that the HMI asks for nearly 7 times a second.
TRACK_STEP_M = 0.10
HDT_STALE_S = 0.5   # no $HCHDT from a measured heading older than this
PAGE = Path(__file__).with_name("helm.html")
# Where the sim boat starts. Only the sim needs it; a real fix brings its own.
SIM_ORIGIN = (38.0386, -84.5039)


class NoPosition(Exception):
    """A target arrived before there was any fix to start the leg from."""


class Helm:
    """Mode and authority (stop latch, heartbeat, manual, auto), the NavCommand
    each tick, and the vessel that follows it.

    Navigation is guidance.py and progress.py; the vessel (SimVessel, or
    RoverVessel on the rover) stands in for the partner team's boat. No clock
    and no I/O: the caller passes now and dt, so tests drive it directly.
    """

    def __init__(self, params=None, start_true_deg=0.0, origin=SIM_ORIGIN, guidance=None,
                 sensor=None, vessel=None, monitor=None, use_gnss=False, avoid=None, dodge=None):
        self.origin = origin
        self.gnss = None         # the latest gnss.Reading from CLDP, or None without --l4
        self.use_gnss = use_gnss  # Navigation steers by gnss instead of odometry or the sim
        self.origin_from_gnss = False
        self.guidance = guidance or Guidance()
        self.monitor = monitor or ProgressMonitor()
        self.start_heading = true_deg_to_heading(start_true_deg)
        self.vessel = vessel or SimVessel(params, heading=self.start_heading)
        self.sensor = sensor     # measured pose; None means the sim vessel is the truth
        if sensor is not None:
            sensor.reset(self.start_heading)
        self.mode = "manual"
        self.command = None      # the last NavCommand
        self.thrust = 0.0        # manual input
        self.steer = 0.0
        self.input_at = None
        self.latched = None      # why the boat is held stopped; None when it may move
        self.heartbeat_at = None  # last heartbeat; None means the watchdog is not armed
        self.heartbeat_s = HEARTBEAT_S   # --heartbeat-s; None: off, a lost heartbeat never latches a stop
        self.seq = 0
        self.t = 0.0
        self.track = [(0.0, 0.0)]
        self.homing = None       # (heading true, speed request, waypoint) from the capsule approach, or None
        self.avoid = avoid or Avoidance()   # AIS traffic: give way or stand on (colregs.py)
        self.obstacles = []      # confirmed obstacles in the base frame (obstacles.py), set by the Station
        self.obstacle_upto_m = None   # during the approach: obstacles past the capsule do not count
        self.capsule_base = None      # during the approach: the capsule (base frame); "obstacles" on the line to it are it
        self.capsule_corridor = True  # --capsule-corridor off: every confirmed obstacle counts in the approach, as before 18 Nov
        self.dodge = dodge or make_dodge("smooth")   # going round them (obstacles.py, --dodge)
        # Guidance presets for odometry and GPS; --dodge legacy puts back the 17 Nov ones (SLOW before every waypoint).
        self.presets = (ROVER_LEGACY, ROVER_GPS_LEGACY) if self.dodge.kind == "legacy" else (ROVER, ROVER_GPS)

    @property
    def params(self):
        return self.vessel.params

    @property
    def state(self):
        """The sim vessel's state (sim only)."""
        return self.vessel.state

    def set_input(self, thrust, steer, now):
        """Manual input. Takes the helm from the autopilot. Ignored while latched."""
        if self.latched:
            return False
        cmd = CommandPacket(seq=0, t=now, thrust=thrust, steer=steer)  # clamps
        self.thrust, self.steer, self.input_at = cmd.thrust, cmd.steer, now
        self.mode = "manual"
        # A way round planned from where the vessel was is stale once a person drives it or it stops:
        # the autopilot plans afresh from where it is when it has the helm again.
        self.dodge.clear()
        return True

    def set_gnss(self, reading):
        """This tick's reading from CLDP. The first fix becomes the map origin."""
        self.gnss = reading
        if reading.has_fix and not self.origin_from_gnss:
            self.origin = (reading.lat, reading.lon)
            self.origin_from_gnss = True
            self.track = [self.local_xy()]

    def has_position(self):
        return self.fix().lat is not None

    def set_route(self, waypoints):
        """New route from where we are. While latched it is stored, and resume sails it.
        Raises NoPosition when there is no fix to start the leg from."""
        fix = self.fix()
        if fix.lat is None:
            raise NoPosition("no GPS fix yet")
        self.guidance.set_route(waypoints, fix)
        self.monitor.reset()
        if not self.latched:
            self.mode = "auto"

    def set_target(self, lat, lon):
        self.set_route([(lat, lon)])

    def ahead(self, metres, bearing_rel_deg=0.0):
        """Lat/lon this far from here, at this bearing from the bow (starboard positive)."""
        p = self.pose()
        h = p.heading - math.radians(bearing_rel_deg)
        return local_to_latlon(p.x + metres * math.cos(h), p.y + metres * math.sin(h), *self.origin)

    def override_off(self):
        """Hand the helm back to the autopilot with the target it had, on a new leg from here."""
        if self.latched or self.guidance.target is None or not self.has_position():
            return False
        self.mode = "auto"
        self.guidance.rebuild(self.fix())
        self.monitor.reset()
        return True

    def heartbeat(self, now):
        self.heartbeat_at = now

    def heartbeat_lost(self, now):
        return (self.heartbeat_s is not None and self.heartbeat_at is not None
                and now - self.heartbeat_at > self.heartbeat_s)

    def base_pose(self):
        """The helm's own pose: the sensor (gyro and encoders) when there is one, else the sim vessel."""
        if self.sensor is None:
            return self.vessel.state
        m = self.sensor
        return VesselState(x=m.x, y=m.y, heading=m.heading, v=m.v, r=m.r)

    def gps_xy(self):
        g = self.gnss
        if g is None or g.lat is None:
            return None
        return latlon_to_local(g.lat, g.lon, *self.origin)

    def pose(self):
        """Where Navigation thinks we are: GPS and compass under --gps, else the base pose.
        Speed and turn rate always come from the base."""
        b = self.base_pose()
        if not self.use_gnss:
            return b
        xy = self.gps_xy()
        g = self.gnss
        x, y = xy if xy else (b.x, b.y)
        heading = b.heading if g is None or g.heading_true is None else true_deg_to_heading(g.heading_true)
        return VesselState(x=x, y=y, heading=heading, v=b.v, r=b.r)

    def local_xy(self):
        p = self.pose()
        return (p.x, p.y)

    def fix(self):
        """What the sensors say about us, or the sim's truth without one.
        Under --gps: lat and lon None until CLDP has given a fix, and t is the
        older of the fix and the compass reading."""
        if self.use_gnss:
            b, g = self.base_pose(), self.gnss
            if g is None or g.lat is None:
                return Fix(None, None, None, b.r, b.v, -math.inf)
            return Fix(g.lat, g.lon, g.heading_true, b.r, b.v, g.t)
        s = self.pose()
        lat, lon = local_to_latlon(s.x, s.y, *self.origin)
        if self.sensor is None:
            t = None
        else:
            t = self.sensor.last_t if self.sensor.last_t is not None else -math.inf   # never heard: stale
        return Fix(lat, lon, heading_to_true_deg(s.heading), s.r, s.v, t)

    def deadman(self, now):
        return self.input_at is None or now - self.input_at > DEADMAN_S

    def all_stop(self, now, reason="stop"):
        """Safety stop: the vessel halts at once, not like a boat, and stays
        halted until resume. The target and its leg are kept for resume."""
        self.set_input(0.0, 0.0, now)
        self.latched = reason
        self.mode = "stopped"
        self.homing = None
        self.heartbeat_at = None
        if hasattr(self.vessel, "halt"):
            self.vessel.halt()

    def resume(self, now):
        """Clear the latch: back to the autopilot on the same leg if there is a target, else idle manual."""
        self.latched = None
        self.set_input(0.0, 0.0, now)
        if self.guidance.target is not None:
            self.mode = "auto"
            self.monitor.reset()

    def reset(self, now, start_true_deg=None):
        """All stop, then the vessel back to the origin with its track and
        target cleared and the latch released. start_true_deg, when given,
        is the true heading the vessel now points at."""
        if start_true_deg is not None:
            self.start_heading = true_deg_to_heading(start_true_deg)
        self.all_stop(now)
        self.guidance.clear()
        self.monitor.reset()
        self.dodge.clear()
        self.latched = None
        self.set_input(0.0, 0.0, now)
        self.vessel.reset(self.start_heading)
        if self.sensor is not None:
            self.sensor.reset(self.start_heading)
        if self.gnss is not None and self.gnss.has_fix:
            self.origin = (self.gnss.lat, self.gnss.lon)   # odometry and GPS start together again
        self.track = [self.local_xy() if self.use_gnss else (0.0, 0.0)]

    def nav_command(self, now):
        """This tick's NavCommand: what Navigation asks of the vessel."""
        if self.heartbeat_lost(now):
            if self.latched:
                self.heartbeat_at = None
            else:
                self.all_stop(now, "heartbeat lost")
        if self.latched:
            cmd = NavCommand(STOPPED, STOP)
        elif self.mode == "auto" and self.homing is not None:
            fix = self.fix()
            heading, speed, wp = self.homing
            if heading is None or fix.heading_true is None or self.monitor.stale(now, fix):
                cmd = NavCommand(AUTO, STOP, waypoint=wp)
            else:
                cmd = NavCommand(AUTO, speed, heading, wrap180(heading - fix.heading_true), wp, 0, 1)
        elif self.mode == "auto":
            fix = self.fix()
            if self.monitor.stale(now, fix):
                # Nothing steers, reaches or passes on an old or missing position.
                cmd = self.monitor.update(now, fix, NavCommand(AUTO, STOP), self.guidance)
            else:
                cmd = self.monitor.update(now, fix, self.guidance.update(fix), self.guidance)
            if self.use_gnss and self.gnss is not None:
                acc, radius = self.gnss.accuracy_m, self.guidance.params.accept_radius_m
                self.monitor.hold("gps_accuracy", acc is not None and acc > radius, "warn",
                                  f"GPS accuracy {acc} m is wider than the {radius:g} m arrival radius")
        if self.mode == "auto" and not self.latched:
            cmd = self.give_way(now, cmd)
            cmd = self.go_round(now, cmd)
        else:
            drive = None if self.deadman(now) else {"thrust": self.thrust, "steer": self.steer}
            cmd = NavCommand(MANUAL, drive=drive)
        cmd.seq, cmd.timestamp_utc = self.seq, utc_now()
        return cmd

    def give_way(self, now, cmd):
        """The AIS traffic's say on an autopilot command (colregs.py)."""
        fix = self.fix()
        if self.monitor.stale(now, fix):
            return cmd
        targets = self.gnss.targets if self.gnss is not None else []
        cmd = self.avoid.apply(cmd, fix.lat, fix.lon, fix.heading_true, fix.sog, targets, self.monitor.raise_alert)
        if self.avoid.action == "give_way":
            self.monitor.reset()          # off the leg on purpose: no stall or heading warnings
        elif self.avoid.resumed and self.homing is None and self.guidance.target is not None:
            self.guidance.rebuild(fix)    # back to the route on a new leg from here
            self.monitor.reset()
        return cmd

    def go_round(self, now, cmd):
        """The obstacles' say on an autopilot command (obstacles.py), in the base frame."""
        fix = self.fix()
        if self.monitor.stale(now, fix):
            return cmd
        b = self.base_pose()
        if self.obstacle_upto_m is not None:
            upto = self.obstacle_upto_m
        elif self.homing is None and self.guidance.range_m is not None:
            upto = self.guidance.range_m + self.dodge.params.clear_m
        else:
            upto = math.inf
        b_true = heading_to_true_deg(b.heading)
        obstacles = self.obstacles
        if self.capsule_corridor and self.capsule_base is not None and self.homing is not None:
            mine = toward_capsule(obstacles, b.x, b.y, *self.capsule_base, self.dodge.params.clear_m)
            obstacles = [o for o in obstacles if o.id not in mine]
        if self.dodge.kind == "legacy":
            cmd = self.dodge.apply(cmd, b.x, b.y, b_true, obstacles, self.monitor.raise_alert, upto)
        else:
            # While giving way to AIS traffic the plan runs along the give way heading, not to the waypoint.
            goal = None if self.avoid.action == "give_way" else self.goal_base(fix, b)
            cmd = self.dodge.apply(cmd, b.x, b.y, b_true, obstacles, self.monitor.raise_alert, upto, goal=goal)
        if self.dodge.action is not None:
            self.monitor.reset()          # off the leg on purpose: no stall or heading warnings
        elif self.dodge.resumed and self.homing is None and self.guidance.target is not None:
            self.guidance.rebuild(fix)    # back to the route on a new leg from here
            self.monitor.reset()
        return cmd

    def goal_base(self, fix, b):
        """The waypoint in the base frame: its range and its bearing from the bow, laid off from the
        base pose (obstacles live in the base frame). None while homing or with no waypoint."""
        g = self.guidance
        if self.homing is not None or g.target is None or g.range_m is None or fix.heading_true is None \
                or g.bearing_deg_true is None:
            return None
        brg = math.radians(heading_to_true_deg(b.heading) + g.bearing_deg_true - fix.heading_true)
        return (b.x + g.range_m * math.sin(brg), b.y + g.range_m * math.cos(brg))

    def tick(self, now, dt):
        dt = min(dt, MAX_DT)
        self.command = self.nav_command(now)
        v, r = self.vessel.follow(self.command, self.fix(), dt)
        if self.latched:
            v, r = 0.0, 0.0
        self.seq += 1
        self.t += dt
        last = self.track[-1]
        p = self.pose()
        if math.hypot(p.x - last[0], p.y - last[1]) > TRACK_STEP_M:
            self.track.append((p.x, p.y))
            del self.track[:-TRACK_POINTS]
        return v, r

    def snapshot(self, now):
        s = self.pose()
        fix = self.fix()
        g = self.guidance
        cmd = self.command
        target = self.homing[2] if self.homing and self.homing[2] else g.target
        auto = self.mode == "auto"
        return {
            "mode": self.mode,
            "latched": self.latched is not None,
            "latch_reason": self.latched,
            "heartbeat": {
                "armed": self.heartbeat_at is not None,
                "age_s": None if self.heartbeat_at is None else now - self.heartbeat_at,
                "timeout_s": HEARTBEAT_OFF_REPORT_S if self.heartbeat_s is None else self.heartbeat_s,
                "limit": "off" if self.heartbeat_s is None else "on",
            },
            "thrust": getattr(self.vessel, "thrust", 0.0) if auto else self.thrust,
            "steer": getattr(self.vessel, "steer", 0.0) if auto else self.steer,
            "deadman": self.mode == "manual" and self.deadman(now),
            "lat": fix.lat,
            "lon": fix.lon,
            "target": target,
            "target_xy": latlon_to_local(*target, *self.origin) if target else None,
            "route": g.route,
            "arrival_radius_m": g.params.accept_radius_m,
            "command": cmd.to_dict() if cmd else None,
            "progress": self.monitor.snapshot(g, cmd),
            "alerts": self.monitor.alerts,
            "vessel": {"kind": self.vessel.kind, "phase": self.vessel.phase},
            # Kept for one release so the page and early HMI code keep working; use progress.
            "guidance": None if target is None else {
                "status": g.status, "range_m": g.range_m,
                "bearing_true": g.bearing_deg_true,
                "heading_error": cmd.heading_error_deg if cmd else None},
            "v": s.v,
            "r": s.r,
            "heading_true": heading_to_true_deg(s.heading),
            "x": s.x,
            "y": s.y,
            "t": self.t,
            "track": [(round(x, 2), round(y, 2)) for x, y in self.track],
            "origin": list(self.origin),
            "measured": self.sensor is not None,
            "nav_position": self.position_kind(),
            "gps_xy": self.gps_xy(),
            "odometry_xy": None if self.sensor is None else (self.sensor.x, self.sensor.y),
            "obstacles": self.obstacles_snapshot(),
            "ais": dict(self.avoid.snapshot(), targets=[
                dict(t, xy=latlon_to_local(t["lat"], t["lon"], *self.origin))
                for t in self.avoid.snapshot()["targets"]]),
        }

    def base_to_nav(self, bx, by):
        """A point in the base frame (where obstacles and the capsule memory live) on the navigation map:
        (lat, lon, bearing true from the vessel, range): the vessel's navigation position plus the point's
        offset from the vessel in the base frame, turned by any difference between the two headings
        (none under --imu pixhawk or in the sim)."""
        p, b = self.pose(), self.base_pose()
        rng = math.hypot(bx - b.x, by - b.y)
        brg = (math.degrees(math.atan2(bx - b.x, by - b.y))
               + heading_to_true_deg(p.heading) - heading_to_true_deg(b.heading)) % 360.0
        lat, lon = local_to_latlon(p.x + rng * math.sin(math.radians(brg)),
                                   p.y + rng * math.cos(math.radians(brg)), *self.origin)
        return lat, lon, brg, rng

    def obstacles_snapshot(self):
        snap = {k: v for k, v in self.dodge.snapshot().items() if k != "path_xy"}
        snap["confirmed"] = [{"x": o.x, "y": o.y, "frames": o.n} for o in self.obstacles]
        b = self.base_pose()
        path = self.dodge.path_xy(b.x, b.y) if hasattr(self.dodge, "path_xy") else None
        snap["path"] = None if not path else [list(self.base_to_nav(x, y)[:2]) for x, y in path]
        return snap

    def set_position_source(self, gps):
        """Navigate by the GPS fix and compass (True) or by odometry (False), with that source's presets.
        A target in hand gets a new leg from where the new source says we are."""
        self.use_gnss = bool(gps)
        self.guidance.params = self.presets[1] if gps else self.presets[0]
        self.monitor.params = PROGRESS_GPS if gps else PROGRESS_ODO
        self.monitor.reset()
        self.track = [self.local_xy()]
        if self.mode == "auto" and self.guidance.target is not None and self.has_position():
            self.guidance.rebuild(self.fix())

    def position_kind(self):
        return "gps" if self.use_gnss else "odometry" if self.sensor is not None else "sim"


class Station:
    """The helm, the rover and the loop that joins them."""

    LOG_COLUMNS = ["t", "mode", "status", "x", "y", "heading_true", "range_m", "bearing_true",
                   "cross_track", "heading_cmd", "heading_error", "speed_request", "phase",
                   "v_sent", "z_sent", "v_real", "r_real", "integral", "odl", "odr",
                   "base_x", "base_y", "base_heading", "gps_lat", "gps_lon", "gps_x", "gps_y",
                   "gps_accuracy", "gps_fix_age", "compass", "heading_age", "gps_sog", "gps_cog",
                   # added 18 Nov 2026, at the end so older readers keep working
                   "mission_phase", "latch_reason", "battery_v", "dodge_action", "last_alert"]

    VISION_COLUMNS = ["t", "frame_t_wall", "frame_id", "class", "confidence", "range_m",
                      "bearing_rel_deg", "zoom", "used", "x", "y", "bearing_true",
                      "pose_x", "pose_y", "pose_heading", "nav_position"]

    def __init__(self, rover, helm=None, log_path=None, relay=None, gnss=None, vision=None,
                 vision_log_path=None):
        self.rover = rover
        self.helm = helm or Helm()
        self.zero_at_start = False
        self.relay = relay       # an NmeaRelay for L10, or None
        self.gnss = gnss         # an L4Source (CLDP or fake), or None
        self.vision = vision     # a VisionSource (L1), or None
        self.approach = Approach()   # capsule approach mode, needs vision
        self.obstacle_map = ObstacleMap(self.helm.dodge.params)   # cones Vision sees, base frame
        self.capsule_memory = CapsuleMemory()   # where the capsule was last seen, base frame
        self.memory_on = True    # --capsule-memory off: never remembered, so a lost track searches as before 18 Nov
        self.scale = None        # None: presets by the position source (GPS outdoors, odometry on the floor); "gps" or "floor" to force
        self.mission = missions.Mission()
        self.watch = False       # watch mode (23 Nov 2026, class demo): sit still, approach any capsule Vision tracks
        self.vlog_file = open(vision_log_path, "w", newline="") if vision_log_path else None
        self.vlog = csv.writer(self.vlog_file) if self.vlog_file else None
        if self.vlog:
            self.vlog.writerow(self.VISION_COLUMNS)
        self.hdt_at = None
        self.errors = 0              # ticks that raised (tick_failed)
        self.last_tick_error = None
        self.lock = threading.Lock()
        self.running = False
        self.sent = 0
        self.recorder = None     # a record.Recorder for run_<time>.jsonl, or None
        self.record_every = 1    # a state line every this many ticks
        self.record_n = 0
        self.last_ais = None     # the AIS targets last recorded
        self.log_file = open(log_path, "w", newline="") if log_path else None
        self.log = csv.writer(self.log_file) if self.log_file else None
        if self.log:
            self.log.writerow(self.LOG_COLUMNS)

    def loop(self):
        self.running = True
        with self.lock:
            self.rover.setup()
        last = time.monotonic()
        while self.running:
            time.sleep(TICK_S)
            now = time.monotonic()
            try:
                self.tick(now, now - last)
            except Exception as e:     # one bad tick must not end the loop: stop the wheels, latch, keep serving
                self.tick_failed(now, e)
            last = now

    def tick_failed(self, now, e):
        """A tick raised. Before 18 Nov this ended the loop thread: the API kept answering with a frozen
        state and the board kept the last drive command. Now the rover stops, the stop latches with the
        error as the reason (resume tries again), and the traceback goes to the helm's output."""
        import traceback
        traceback.print_exc()
        self.errors += 1
        self.last_tick_error = f"{type(e).__name__}: {e}"
        try:
            self.rover.stop()
        except Exception:
            pass
        with self.lock:
            if not self.helm.latched:
                self.helm.all_stop(now, "helm error")
                self.helm.monitor.raise_alert("critical", "helm_error", "helm error: " + self.last_tick_error)

    def tick(self, now, dt):
        with self.lock:
            lines = self.rover.poll()
            if self.gnss:
                base = heading_to_true_deg(self.helm.base_pose().heading)
                reading = self.gnss.read(now, base)
                if hasattr(self.helm.sensor, "set_attitude"):   # --imu pixhawk
                    self.helm.sensor.set_attitude(now, reading.compass_true, reading.heading_t, reading.rot_deg_min)
                    if reading.heading_t is not None and self.helm.sensor.heading_t is not None:
                        # The base heading is the Pixhawk heading itself, so L4Source's correction of a gyro
                        # toward the compass must not be added on top: it started 150 deg off at startup
                        # (the base's heading before the first sample) and decayed by 0.3 a sample, and led
                        # the compass by about two samples' worth of turn while turning.
                        reading.heading_true = heading_to_true_deg(self.helm.sensor.heading)
                self.helm.set_gnss(reading)
                if self.recorder is not None:
                    self.record_ais(now, reading)
            if self.vision:
                self.read_vision(now)
                c = self.vision.last.capsule
                if self.memory_on:
                    self.capsule_memory.update(c if c.x is not None else None)
            self.run_mission(now)
            if self.vision:
                self.run_watch(now)
                self.run_approach(now)
            if self.relay:
                for line in lines:
                    if is_nmea(line):
                        self.relay.send(line)
            v, r = self.helm.tick(now, dt)
            if self.relay and self.heading_fresh(now) and (
                    self.hdt_at is None or now - self.hdt_at >= HDT_EVERY_S - 0.01):
                self.relay.send_hdt(self.helm.fix().heading_true)
                self.hdt_at = now
            if self.helm.latched:
                v, r = 0.0, 0.0
            self.rover.drive(v, r)
            self.sent += 1
            if self.log:
                self.write_log(now, v, r)
        if self.recorder is not None:
            self.record_tick(now)

    def record_tick(self, now):
        """One state line: what /api/state returns, without the track. Never raises."""
        rec = self.recorder
        if not rec.on:
            return
        self.record_n += 1
        if self.record_n % self.record_every:
            return
        try:
            t0 = time.perf_counter()
            with self.lock:
                state = self._status(now)
                state.pop("track", None)
                line = record.dumps({"kind": "state", "wall": time.time(), "t": now, "state": state})
            rec.build_ms = round(1000.0 * (time.perf_counter() - t0), 3)
            rec.put(line)
        except Exception as e:
            rec.fail(e)

    def record_ais(self, now, reading):
        """The AIS targets as L4 gave them, when they change. Never raises."""
        try:
            targets = [record.plain(t) for t in (reading.targets or [])]
            if targets != self.last_ais:
                self.last_ais = targets
                self.recorder.put({"kind": "ais", "wall": time.time(), "t": now, "targets": targets})
        except Exception as e:
            self.recorder.fail(e)

    def record_post(self, t, path, body, code, reply, client):
        """One API POST and its answer. Never raises."""
        rec = self.recorder
        if rec is None or not rec.on:
            return
        try:
            rec.put({"kind": "post", "wall": time.time(), "t": t, "path": path, "body": body, "code": code,
                     "reply": reply, "client": client})
        except Exception as e:
            rec.fail(e)

    def recording_settings(self, extra=None):
        """Every parameter set in force, as plain dicts, for the recording's header. One that fails is a repr."""
        h = self.helm
        items = {
            "guidance": lambda: h.guidance.params,
            "guidance_presets": lambda: {"odometry": record.plain(h.presets[0]), "gps": record.plain(h.presets[1])},
            "progress": lambda: h.monitor.params,
            "progress_presets": lambda: {"odometry": record.plain(PROGRESS_ODO), "gps": record.plain(PROGRESS_GPS)},
            "vision": lambda: None if self.vision is None else self.vision.params,
            "colregs": lambda: h.avoid.params,
            "ais_off": lambda: h.avoid.off,
            "obstacles": lambda: h.dodge.params,
            "dodge_kind": lambda: h.dodge.kind,
            "mission": lambda: self.mission_params(),
            "mission_presets": lambda: {"odometry": record.plain(missions.ROVER), "gps": record.plain(missions.ROVER_GPS),
                                        "gps_legacy": record.plain(missions.ROVER_GPS_LEGACY)},
            "approach": lambda: self.approach.params,
            "capsule_memory": lambda: {"on": self.memory_on, "outdoors": record.plain(ROVER_MEMORY),
                                       "floor": record.plain(FLOOR_MEMORY)},
            "capsule_corridor": lambda: h.capsule_corridor,
            "heartbeat": lambda: {"limit": "off" if h.heartbeat_s is None else "on", "timeout_s": h.heartbeat_s,
                                  "deadman_s": DEADMAN_S},
            "vessel": lambda: {"kind": h.vessel.kind, "params": record.plain(getattr(h.vessel, "params", None)),
                               "drive": record.plain(getattr(h.vessel, "drive", None))},
            "position_source": lambda: h.position_kind(),
            "origin": lambda: list(h.origin),
            "start_heading_true": lambda: heading_to_true_deg(h.start_heading),
            "zero_at_start": lambda: self.zero_at_start,
            "scale": lambda: self.scale,
            "tick_s": lambda: TICK_S,
            "record_every": lambda: self.record_every,
        }
        out = {}
        for k, f in items.items():
            try:
                out[k] = record.plain(f())
            except Exception as e:
                out[k] = f"unavailable: {type(e).__name__}: {e}"
        for k, v in (extra or {}).items():
            out[k] = record.plain(v)
        return out

    def read_vision(self, now):
        p, b = self.helm.pose(), self.helm.base_pose()
        heading, b_heading = heading_to_true_deg(p.heading), heading_to_true_deg(b.heading)
        self.vision.read(now, p.x, p.y, heading, (b.x, b.y, b_heading))
        self.obstacle_map.update(now, self.vision.obstacle_sightings, b.x, b.y, b_heading,
                                 self.vision.last.status == "alive")
        self.helm.obstacles = self.obstacle_map.confirmed()
        if self.recorder is not None and self.vision.new:
            try:
                for d, s, fid in self.vision.new:
                    self.recorder.put({"kind": "detection", "wall": time.time(), "t": now, "frame_id": fid,
                                       "detection": record.plain(d), "sighting": record.plain(s),
                                       "used": s is not None and d.confidence >= self.vision.params.min_confidence
                                       and id(d) not in self.vision.masked})
            except Exception as e:
                self.recorder.fail(e)
        if not self.vlog:
            return
        kind = self.helm.position_kind()
        for d, s, fid in self.vision.new:
            used = s is not None and d.confidence >= self.vision.params.min_confidence and id(d) not in self.vision.masked
            row = [now, round(d.t_wall, 3), fid, d.cls, d.confidence, d.range_m, d.bearing_rel_deg,
                   int(d.zoom), int(used), s.x if s else None, s.y if s else None,
                   s.bearing_true if s else None, p.x, p.y, heading, kind]
            self.vlog.writerow(["" if c is None else round(c, 4) if isinstance(c, float) else c
                                for c in row])
        if self.vision.new:
            self.vlog_file.flush()

    def start_approach(self, now, standoff_m=None, keep_route=False):
        """Begin the capsule approach from here, stopping standoff_m short (None keeps the last). Returns an error string, or None.
        keep_route (the mission) leaves the search route in guidance, so resume or override off has somewhere to go.
        With no track but a fresh memory of where the capsule was seen, the approach starts out of sight
        (heading for that spot)."""
        if self.vision is None:
            return "needs --vision"
        if self.helm.latched:
            return "stopped: " + self.helm.latched + "; resume first"
        c = self.vision.last.capsule
        if self.vision.last.status != "alive":
            return "vision " + self.vision.last.status
        self.capsule_memory.params = self.memory_params()
        if c.x is None and not self.capsule_memory.fresh(now):
            return "no capsule track"
        h = self.helm
        if not keep_route:
            h.guidance.clear()      # resume after a stop goes idle, not to an old point
        h.monitor.reset()
        h.mode = "auto"
        self.approach.start(standoff_m)
        self.run_approach(now)
        return None

    def capsule_lost(self, now):
        """The capsule is lost: in a mission the mission searches (run_mission); on its own, a latched stop."""
        a, h = self.approach, self.helm
        h.homing = None
        if self.watch:
            self.capsule_memory.clear()   # back to sitting still, watching for the next sighting
        elif not self.mission.active:
            h.all_stop(now, "capsule lost")
            self.rover.stop()
        return a.end("capsule lost")

    def run_approach(self, now):
        """Each tick: home on the capsule; out of sight, go back and look where it was last seen;
        stop on silent Vision; face it in handoff."""
        a, h, mem = self.approach, self.helm, self.capsule_memory
        h.obstacle_upto_m = None
        h.capsule_base = None
        if a.state is None:
            h.homing = None
            return
        if h.latched or h.mode != "auto":
            h.homing = None
            return a.end("stopped" if h.latched else "manual")
        mem.params = self.memory_params()
        alert = h.monitor.raise_alert
        c = self.vision.last.capsule
        if self.vision.last.status != "alive":
            if a.active:
                h.homing = None
                if not self.watch:
                    h.all_stop(now, "vision silent")
                self.rover.stop()
                alert("warn", "vision_silent", "vision silent: stopped")
                return a.end("vision silent")
            h.homing = (None, STOP, None)    # handoff: already stopped; hold still until it is seen again
            return
        p = h.pose()
        if c.x is not None:
            if a.in_sight():
                alert("info", "capsule_in_sight", "capsule in sight again: approaching")
            # Between fresh sightings the range and bearing come from the track in the base frame: on GPS the
            # track's map position and the vessel's GPS position can be a GPS jump apart in the last metres.
            track_rb = None
            if c.bx is not None:
                _, _, brg_t, rng_t = h.base_to_nav(c.bx, c.by)
                track_rb = (rng_t, brg_t)
            heading, speed = a.steer(now, p.x, p.y, c, track_rb)
            h.homing = (heading, speed, local_to_latlon(*a.target_xy, *h.origin))
            h.obstacle_upto_m = max(0.0, a.range_m - h.dodge.params.clear_m)   # the capsule is not in the way
            h.capsule_base = (c.bx, c.by) if c.bx is not None else None         # nor is the capsule seen as an obstacle
            return
        # Out of sight.
        b, fix = h.base_pose(), h.fix()
        if a.state == HANDOFF:
            if mem.known:
                _, brg, _ = self.memory_bearing(b)
                h.homing = (brg, STOP, None)  # hold still, facing where it was
            else:
                h.homing = (None, STOP, None)
            return
        if not mem.fresh(now):
            alert("warn", "capsule_lost", "capsule out of sight too long: lost")
            return self.capsule_lost(now)
        rng, brg, wp = self.memory_bearing(b)
        before = a.mode
        out = a.recall(now, rng, brg, fix.heading_true, mem.params)
        if out is None:
            alert("warn", "capsule_lost", "capsule not found where it was last seen")
            return self.capsule_lost(now)
        if before is None:
            alert("warn", "capsule_recall", "capsule out of sight: heading for where it was last seen")
        if a.mode == "look" and before != "look":
            alert("info", "capsule_look", "at the capsule's last position: looking for it")
        h.homing = (out[0], out[1], wp)
        h.obstacle_upto_m = max(0.0, rng - h.dodge.params.clear_m)   # the remembered spot is not in the way
        h.capsule_base = (mem.bx, mem.by)

    def set_watch(self, now, on):
        """Watch mode on or off. Returns an error string, or None. Call with the lock held.

        On: any mission ends, a stop is cleared, and the vessel sits still with the autopilot
        holding no target. Whenever Vision has a capsule track, the approach starts (run_watch);
        it goes round cones on the way and stops at the standoff facing the capsule. A capsule
        lost or Vision going silent ends that approach without a latch, and the vessel sits and
        watches again. Stop latches as always; Resume and Manual released go back to watching.
        Off: the vessel stops where it is and does nothing more."""
        h = self.helm
        if on:
            if self.vision is None:
                return "needs --vision"
            if self.mission.active:
                self.mission.end("watch")
            if self.zero_at_start:
                self.rezero(now, 0.0)    # also clears the latch, old cones and the capsule memory
            elif h.latched:
                h.resume(now)
            self.approach.end("watch")
            h.guidance.clear()
            h.monitor.reset()
            h.dodge.clear()
            h.homing = None
            h.set_input(0.0, 0.0, now)
            h.mode = "auto"
            self.watch = True
            h.monitor.raise_alert("info", "watch", "watching for the capsule")
            return None
        self.watch = False
        self.approach.end("watch off")
        h.homing = None
        h.guidance.clear()
        if not h.latched:
            h.set_input(0.0, 0.0, now)
        self.rover.stop()
        h.monitor.raise_alert("info", "watch", "watch off")
        return None

    def run_watch(self, now):
        """Each tick in watch mode: start the approach when Vision has a capsule track."""
        if not self.watch or self.approach.state is not None:
            return
        h = self.helm
        if h.latched or h.mode != "auto" or self.vision.last.status != "alive":
            return
        if self.vision.last.capsule.x is None:
            return
        h.guidance.clear()
        h.monitor.reset()
        self.capsule_memory.params = self.memory_params()
        self.approach.start()
        h.monitor.raise_alert("info", "capsule_seen", "capsule seen: approaching")

    def back_to_watch(self, now):
        """After Resume or Manual released in watch mode: the autopilot again, sitting still."""
        h = self.helm
        if not self.watch or h.latched:
            return False
        h.set_input(0.0, 0.0, now)
        h.mode = "auto"
        h.monitor.reset()
        h.dodge.clear()
        return True

    def memory_bearing(self, b):
        """Range, bearing true and (lat, lon) of the remembered capsule spot from the base pose b."""
        lat, lon, brg, rng = self.helm.base_to_nav(self.capsule_memory.bx, self.capsule_memory.by)
        return rng, brg, (lat, lon)

    def memory_params(self):
        return ROVER_MEMORY if self.outdoors() else FLOOR_MEMORY

    def outdoors(self):
        return self.scale == "gps" if self.scale else self.helm.use_gnss

    def capsule_track(self):
        """The capsule track on the map (x, y), or None; only while Vision is alive."""
        if self.vision is None or self.vision.last.status != "alive":
            return None
        c = self.vision.last.capsule
        return None if c.x is None else (c.x, c.y)

    def mission_params(self):
        if not self.outdoors():
            return missions.ROVER
        p = missions.ROVER_GPS_LEGACY if self.helm.dodge.kind == "legacy" else missions.ROVER_GPS
        r = getattr(self, "orbit_radius_m", None)     # --orbit-radius-m: a smaller site (19 Nov 2026)
        return replace(p, orbit_radius_m=r) if r else p

    def rezero(self, now, heading_true=None):
        """All stop and start the map again where the vessel is (the helm's reset), with
        everything kept in the old map forgotten. Call with the lock held."""
        self.helm.reset(now, heading_true)
        if self.gnss:
            self.gnss.reset()     # the gyro heading restarted; relearn the compass correction
        if self.vision:
            self.vision.reset()   # old sightings are in the old map
            self.obstacle_map.reset()
            self.capsule_memory.clear()
            self.helm.obstacles = []
            self.approach.end("reset")
        self.rover.stop()

    def start_mission(self, drop, home=None, transit=()):
        """Start the mission from here. Returns an error string, or None.
        With zero_at_start (odometry test runs only) the map starts again first, where the
        vessel sits and facing 0 deg true, so a drop point given relative to the map origin
        is relative to the vessel at the moment of the start."""
        h = self.helm
        self.watch = False
        if self.zero_at_start:
            self.rezero(time.monotonic(), 0.0)
        if not h.has_position():
            return "no position" if not h.use_gnss else "no GPS fix yet"
        fix = h.fix()
        self.approach.end("mission")
        self.capsule_memory.clear()
        h.homing = None
        m = self.mission
        m.params = self.mission_params()
        h.set_route(m.start(drop, home or (fix.lat, fix.lon), transit))
        h.monitor.raise_alert("info", "mission", f"mission started: transit to {drop[0]:.6f}, {drop[1]:.6f}")
        if self.vision is None:
            h.monitor.raise_alert("warn", "mission_no_vision", "no Vision (--vision): the approach cannot start")
        return None

    def mission_event(self, now, event, where=None):
        """The operator's steps: dropped (optionally where), aboard, cancel. Returns an error string, or None."""
        m, h = self.mission, self.helm
        if not m.active:
            return "no mission running"
        if event == "cancel":
            m.end("cancelled")
            self.approach.end("mission cancelled")
            h.homing = None
            h.guidance.clear()
            h.monitor.reset()
            h.monitor.raise_alert("info", "mission", "mission cancelled")
            return None
        fix = h.fix()
        if fix.lat is None:
            return "no position"
        if event == "dropped":
            if m.phase not in (missions.TRANSIT, missions.ORBIT, missions.SEARCH):
                return f"capsule already found ({m.phase})"
            self.mission_route(m.search(where or m.drop))
            h.monitor.raise_alert("info", "mission", "capsule down: searching around "
                                  f"{m.search_centre[0]:.6f}, {m.search_centre[1]:.6f}")
            return None
        if event == "aboard":
            if m.phase in (missions.RETURN, missions.ARRIVED):
                return "already " + ("going home" if m.phase == missions.RETURN else "home")
            self.approach.end("aboard")
            h.homing = None
            self.forget_capsule_obstacles()
            self.mission_route(m.go_home())
            h.monitor.raise_alert("info", "mission", "capsule aboard: returning home")
            return None
        return "event must be dropped, aboard or cancel"

    def forget_capsule_obstacles(self):
        """The capsule is aboard: obstacles on the line to where it lay were the capsule seen as an obstacle.
        Close up they sit under the plain view range (view_min_m), so nothing else forgets them for
        forget_s (30 s): in the legacy rehearsal one stopped the rover as blocked for 20 s after aboard."""
        mem, b = self.capsule_memory, self.helm.base_pose()
        if self.vision is None or not mem.known:
            return
        mine = toward_capsule(self.obstacle_map.obstacles, b.x, b.y, mem.bx, mem.by, self.helm.dodge.params.clear_m)
        if mine:
            self.obstacle_map.obstacles = [o for o in self.obstacle_map.obstacles if o.id not in mine]
            self.helm.obstacles = self.obstacle_map.confirmed()

    def mission_route(self, waypoints):
        """Hand the mission's route to guidance from here, leaving the mode alone (manual stays manual).
        Orbit and search are patterns: their points are passed loosely."""
        h = self.helm
        h.guidance.set_route(waypoints, h.fix(),
                             loose=self.mission.phase in (missions.ORBIT, missions.SEARCH))
        h.monitor.reset()

    def run_mission(self, now):
        """Each tick: move the mission on. Waits while latched or under manual control."""
        m, h, a = self.mission, self.helm, self.approach
        if not m.active:
            return
        cap = self.capsule_track()
        mem = self.capsule_memory
        if mem.known:
            m.capsule_at = self.memory_bearing(h.base_pose())[2]    # where it was last seen
        elif cap is not None:
            m.capsule_at = local_to_latlon(*cap, *h.origin)
        if h.latched or h.mode != "auto":
            return
        fix = h.fix()
        if fix.lat is None:
            return
        here = (fix.lat, fix.lon)
        alert = h.monitor.raise_alert
        arrived = h.guidance.status == "arrived"
        if m.phase in (missions.ORBIT, missions.SEARCH) and self.vision is not None:
            h.monitor.hold("vision_silent", self.vision.last.status != "alive", "warn",
                           "Vision silent: searching on, the approach cannot start")
        if m.phase == missions.TRANSIT:
            if cap is not None and not m.capsule_logged:
                m.capsule_logged = True
                alert("info", "capsule_seen", "capsule seen in transit; carrying on to the drop point")
            if arrived:
                self.mission_route(m.orbit(here))
                mem.params = self.memory_params()
                if self.vision is not None and mem.fresh(now) and self.start_approach(now, keep_route=True) is None:
                    # Seen in transit: look where it was first; orbit only if nothing is there.
                    m.phase, m.look_first = missions.APPROACH, True
                    alert("info", "mission", "at the drop point: going to look where the capsule was seen in transit")
                else:
                    alert("info", "mission", f"at the drop point: orbiting at {m.params.orbit_radius_m:g} m")
        elif m.phase in (missions.ORBIT, missions.SEARCH):
            if cap is not None and self.start_approach(now, keep_route=True) is None:
                m.phase = missions.APPROACH
                alert("info", "mission", "capsule track: approaching")
            elif arrived and m.phase == missions.ORBIT:
                laps = m.laps + 1
                self.mission_route(m.orbit(here))
                m.laps = laps
            elif arrived:
                laps = m.laps + 1
                self.mission_route(m.search(m.search_centre))
                m.laps = laps
                alert("warn", "search_done", f"search pattern {laps} done, no capsule; searching again")
        elif m.phase in (missions.APPROACH, missions.HANDOFF):
            if a.state == HANDOFF:
                if m.phase != missions.HANDOFF:
                    alert("info", "mission", "at the capsule: waiting for it to be brought aboard")
                m.phase, m.look_first = missions.HANDOFF, False
            elif a.state == APPROACH:
                m.phase = missions.APPROACH
            elif a.reason in ("stopped", "manual") and self.start_approach(now, keep_route=True) is None:
                # A stop, a lost heartbeat or manual control ended the approach (or the wait at the capsule):
                # back on the autopilot it carries on from here, toward the capsule, not into a search.
                alert("info", "mission", "back on the autopilot: carrying on to the capsule")
            elif m.look_first:
                m.look_first = False
                self.mission_route(m.orbit(here))
                alert("warn", "mission", "nothing where the capsule was seen in transit: orbiting the drop point")
            else:
                centre = m.capsule_at or m.search_centre or m.drop
                self.mission_route(m.search(centre, m.params.reacquire_radius_m))
                alert("warn", "mission", "capsule not found: searching around where it was last seen")
        elif m.phase == missions.RETURN and arrived:
            m.phase = missions.ARRIVED
            alert("info", "mission", "home")

    def heading_fresh(self, now):
        """A heading worth sending: the sim's always, a measured one only while it keeps arriving."""
        sensor = self.helm.sensor
        if sensor is None:
            return True
        return sensor.last_t is not None and now - sensor.last_t <= HDT_STALE_S

    def write_log(self, now, v, z):
        h, p, g, c = self.helm, self.helm.pose(), self.helm.guidance, self.helm.command
        fb = self.rover.feedback or {}
        loop = getattr(h.vessel, "loop", None)
        row = [now, h.mode, g.status, p.x, p.y, heading_to_true_deg(p.heading),
               g.range_m, g.bearing_deg_true, g.cross_track_m,
               c.heading_cmd_deg_true if c else None, c.heading_error_deg if c else None,
               c.speed_request if c else None, h.vessel.phase,
               v, z, p.v, p.r, loop.integral if loop else None, fb.get("odl", ""), fb.get("odr", "")]
        b, g, gxy = h.base_pose(), h.gnss, h.gps_xy()
        row += [b.x, b.y, heading_to_true_deg(b.heading)]
        if g is None:
            row += [None] * 10
        else:
            row += [g.lat, g.lon, gxy[0] if gxy else None, gxy[1] if gxy else None, g.accuracy_m,
                    None if g.fix_t is None else now - g.fix_t, g.compass_true,
                    None if g.heading_t is None else now - g.heading_t, g.sog, g.cog_true]
        m = self.mission
        alerts = h.monitor.alerts
        row += [m.phase, h.latched, self.battery_v(), h.dodge.action,
                alerts[-1]["text"].replace(",", " ").replace("\n", " ").replace("\r", " ") if alerts else None]
        self.log.writerow(["" if c is None else round(c, 8) if isinstance(c, float) and abs(c) > 30
                           else round(c, 4) if isinstance(c, float) else c for c in row])
        if self.sent % 10 == 0:
            self.log_file.flush()

    def battery_v(self):
        """The driver board's battery reading in volts, or None. The board reports `v` in hundredths
        of a volt (1110 for 11.10 V, as check() reads it); a value under 50 is taken as volts already."""
        v = (self.rover.feedback or {}).get("v")
        if not isinstance(v, (int, float)):
            return None
        return round(v / 100.0, 2) if v > 50 else float(v)

    def obstacle_map_snapshot(self, now):
        b = self.helm.base_pose()
        out = []
        for d in self.obstacle_map.snapshot(b.x, b.y):
            lat, lon, brg, _ = self.helm.base_to_nav(d["x"], d["y"])
            out.append(dict(d, lat=lat, lon=lon, bearing_true=brg, age_s=now - d["last_t"]))
        return out

    def capsule_memory_snapshot(self, now):
        """None until a capsule is seen (cleared at each mission start), else where it was last seen."""
        mem = self.capsule_memory
        if self.vision is None or not mem.known:
            return None
        lat, lon, brg, rng = self.helm.base_to_nav(mem.bx, mem.by)
        tracked = self.vision.last.capsule.x is not None and mem.seen(now)
        return {"lat": lat, "lon": lon, "age_s": mem.age(now), "tracked": tracked,
                "fresh": mem.fresh(now), "range_m": rng, "bearing_true": brg}

    def status(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            return self._status(now)

    def _status(self, now):
        """status() without the lock: call with self.lock held."""
        out = self.helm.snapshot(now)
        fb_age = (time.time() - self.rover.feedback_at) if self.rover.feedback_at else None
        out.update({
            "link": self.rover.link.name,
            "last_sent": self.rover.last_sent,
            "sent": self.sent,
            "error": self.rover.last_error,
            "tick_errors": self.errors,
            "last_tick_error": self.last_tick_error,
            "feedback": self.rover.feedback,
            "feedback_age": fb_age,
            "gnss": None if self.gnss is None else dict(self.gnss.snapshot(now), fake=isinstance(
                self.gnss.link, FakeL4)),
            "vision": None if self.vision is None else self.vision.snapshot(
                now, out["x"], out["y"], out["heading_true"]),
            "approach": None if self.vision is None else self.approach.snapshot(),
            "obstacle_map": None if self.vision is None else self.obstacle_map_snapshot(now),
            "capsule_memory": self.capsule_memory_snapshot(now),
            "mission": self.mission.snapshot(),
            "watch": self.watch,
            "relay": None if self.relay is None else {
                "port": self.relay.port, "clients": self.relay.client_count(),
                "lines": self.relay.sent, "hdt": self.relay.hdt_sent},
            "recording": None if self.recorder is None else self.recorder.snapshot(),
        })
        return out


def make_handler(station, page=True):
    class Handler(BaseHTTPRequestHandler):
        # Keep alive (18 Nov 2026): the HMI sends its heartbeats on one open connection, so each one no
        # longer pays a TCP handshake on a slow link. Every reply carries Content-Length (_json, the page,
        # and BaseHTTPRequestHandler.send_error for what it rejects itself). HTTP/1.0 clients still get
        # their connection closed after the reply. An idle connection is dropped after timeout seconds.
        protocol_version = "HTTP/1.1"
        timeout = 60

        def log_message(self, *args):
            pass

        def _json(self, obj, code=200):
            body = json.dumps(obj).encode()
            if self.command == "POST":
                station.record_post(getattr(self, "post_t", None), self.path, getattr(self, "post_body", None),
                                    code, obj, self.client_address[0] if self.client_address else None)
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _body(self):
            n = int(self.headers.get("Content-Length") or 0)
            try:
                return json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                return None

        def do_GET(self):
            if page and self.path in ("/", "/index.html"):
                body = PAGE.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/api/state":
                self._json(station.status())
            else:
                self._json({"error": "not found"}, 404)

        def do_POST(self):
            self.post_t = time.monotonic()
            body = self.post_body = self._body()
            if body is None:
                return self._json({"error": "bad json"}, 400)
            now = self.post_t
            if self.path == "/api/helm":
                try:
                    thrust, steer = float(body["thrust"]), float(body["steer"])
                except (KeyError, TypeError, ValueError):
                    return self._json({"error": "needs thrust and steer"}, 400)
                if not (math.isfinite(thrust) and math.isfinite(steer)):
                    return self._json({"error": "needs thrust and steer"}, 400)
                with station.lock:
                    if not station.helm.set_input(thrust, steer, now):
                        return self._json({"error": "stopped: " + station.helm.latched + "; resume first"}, 409)
                return self._json({"ok": True})
            if self.path == "/api/target":
                try:
                    if ("ahead_m" in body or "range_m" in body) and not station.helm.has_position():
                        return self._json({"error": "no GPS fix yet"}, 409)
                    if "ahead_m" in body or "range_m" in body:
                        metres = float(body.get("ahead_m", body.get("range_m")))
                        bearing = float(body.get("bearing_rel_deg", 0.0))
                        if not (math.isfinite(metres) and math.isfinite(bearing)):
                            raise ValueError
                        with station.lock:
                            lat, lon = station.helm.ahead(metres, bearing)
                    elif "lat" in body:
                        lat, lon = float(body["lat"]), float(body["lon"])
                    else:
                        lat, lon = local_to_latlon(float(body["east_m"]), float(body["north_m"]),
                                                   *station.helm.origin)
                except (KeyError, TypeError, ValueError):
                    return self._json({"error": "needs lat and lon, east_m and north_m, ahead_m, "
                                                "or range_m and bearing_rel_deg"}, 400)
                if not (math.isfinite(lat) and math.isfinite(lon) and -90 <= lat <= 90):
                    return self._json({"error": "needs lat and lon, or east_m and north_m"}, 400)
                with station.lock:
                    try:
                        station.helm.set_target(lat, lon)
                    except NoPosition as e:
                        return self._json({"error": str(e)}, 409)
                    latched = station.helm.latched is not None
                return self._json({"ok": True, "target": [lat, lon], "latched": latched})
            if self.path == "/api/route":
                try:
                    wps = [(float(w["lat"]), float(w["lon"])) for w in body["waypoints"]]
                except (KeyError, TypeError, ValueError):
                    return self._json({"error": "needs waypoints: [{lat, lon}, ...]"}, 400)
                if not wps or not all(math.isfinite(a) and math.isfinite(b) and -90 <= a <= 90 for a, b in wps):
                    return self._json({"error": "needs waypoints: [{lat, lon}, ...]"}, 400)
                with station.lock:
                    try:
                        station.helm.set_route(wps)
                    except NoPosition as e:
                        return self._json({"error": str(e)}, 409)
                    latched = station.helm.latched is not None
                return self._json({"ok": True, "waypoint_count": len(wps), "latched": latched})
            if self.path == "/api/approach":
                standoff = body.get("standoff_m")
                if standoff is not None:
                    try:
                        standoff = float(standoff)
                    except (TypeError, ValueError):
                        standoff = math.nan
                    if not (math.isfinite(standoff) and standoff >= 0):
                        return self._json({"error": "standoff_m must be metres, 0 or more"}, 400)
                with station.lock:
                    error = station.start_approach(now, standoff)
                    state = station.approach.state
                if error:
                    return self._json({"error": error}, 409)
                return self._json({"ok": True, "state": state})
            if self.path == "/api/mission":
                event = body.get("event")
                if event == "start":
                    try:
                        drop = (float(body["drop"]["lat"]), float(body["drop"]["lon"]))
                        home = body.get("home")
                        home = None if home is None else (float(home["lat"]), float(home["lon"]))
                        transit = [(float(w["lat"]), float(w["lon"])) for w in body.get("transit") or []]
                    except (KeyError, TypeError, ValueError):
                        return self._json({"error": "start needs drop: {lat, lon}; home and transit are optional"}, 400)
                    pts = [drop] + ([home] if home else []) + transit
                    if not all(math.isfinite(a) and math.isfinite(b) and -90 <= a <= 90 for a, b in pts):
                        return self._json({"error": "start needs drop: {lat, lon}; home and transit are optional"}, 400)
                    with station.lock:
                        error = station.start_mission(drop, home, transit)
                        snap = station.mission.snapshot()
                elif event in ("dropped", "aboard", "cancel"):
                    where = None
                    if event == "dropped" and "lat" in body:
                        try:
                            where = (float(body["lat"]), float(body["lon"]))
                        except (KeyError, TypeError, ValueError):
                            where = (math.nan, math.nan)
                        if not (math.isfinite(where[0]) and math.isfinite(where[1]) and -90 <= where[0] <= 90):
                            return self._json({"error": "dropped takes lat and lon, or nothing"}, 400)
                    with station.lock:
                        error = station.mission_event(now, event, where)
                        snap = station.mission.snapshot()
                else:
                    return self._json({"error": "event must be start, dropped, aboard or cancel"}, 400)
                if error:
                    return self._json({"error": error}, 409)
                return self._json({"ok": True, "phase": snap["phase"]})
            if self.path == "/api/watch":
                on = body.get("on")
                if not isinstance(on, bool):
                    return self._json({"error": "needs on: true or false"}, 400)
                with station.lock:
                    error = station.set_watch(now, on)
                    watch = station.watch
                if error:
                    return self._json({"error": error}, 409)
                return self._json({"ok": True, "watch": watch})
            if self.path == "/api/position":
                source = body.get("source")
                if source not in ("gps", "odometry"):
                    return self._json({"error": "source must be gps or odometry"}, 400)
                if source == "gps" and station.gnss is None:
                    return self._json({"error": "GPS needs the helm started with --l4"}, 409)
                with station.lock:
                    station.helm.set_position_source(source == "gps")
                    kind = station.helm.position_kind()
                return self._json({"ok": True, "nav_position": kind})
            if self.path == "/api/xte_alert":
                try:
                    metres = float(body["metres"])
                except (KeyError, TypeError, ValueError):
                    return self._json({"error": "needs metres"}, 400)
                if not (math.isfinite(metres) and metres > 0):
                    return self._json({"error": "needs metres above zero"}, 400)
                with station.lock:
                    station.helm.monitor.params = replace(station.helm.monitor.params, xte_alert_m=metres)
                return self._json({"ok": True, "xte_alert_m": metres})
            if self.path == "/api/stop":
                with station.lock:
                    station.helm.all_stop(now)
                    station.rover.stop()
                return self._json({"ok": True})
            if self.path == "/api/resume":
                with station.lock:
                    station.helm.resume(now)
                    station.back_to_watch(now)
                    mode = station.helm.mode
                return self._json({"ok": True, "mode": mode})
            if self.path == "/api/override_off":
                with station.lock:
                    if station.helm.latched:
                        return self._json({"error": "stopped: " + station.helm.latched + "; resume first"}, 409)
                    if station.back_to_watch(now):
                        return self._json({"ok": True, "mode": "auto", "watch": True})
                    if not station.helm.override_off():
                        error = "no position" if not station.helm.has_position() else "no target to return to"
                        return self._json({"error": error}, 409)
                return self._json({"ok": True, "mode": "auto"})
            if self.path == "/api/fake_l4":
                fake = station.gnss.link if station.gnss else None
                if not isinstance(fake, FakeL4):
                    return self._json({"error": "only with --l4 fake"}, 404)
                with station.lock:
                    if "gps" in body:
                        fake.gps_on = bool(body["gps"])
                    if "compass" in body:
                        fake.compass_on = bool(body["compass"])
                    kind = body.get("encounter")
                    if kind is not None:
                        fix = station.helm.fix()
                        if fix.lat is None or fix.heading_true is None:
                            return self._json({"error": "no position or heading yet"}, 409)
                        try:
                            fake.add_encounter(kind, fix.lat, fix.lon, fix.heading_true,
                                               station.helm.avoid.params.own_speed_m_s)
                        except KeyError:
                            return self._json({"error": "encounter must be head_on, crossing_starboard, "
                                                        "crossing_port, overtaking or stationary"}, 400)
                    if body.get("clear_vessels"):
                        fake.vessels.clear()
                    vessels = len(fake.vessels)
                return self._json({"ok": True, "gps": fake.gps_on, "compass": fake.compass_on, "vessels": vessels})
            if self.path == "/api/heartbeat":
                with station.lock:
                    station.helm.heartbeat(now)
                return self._json({"ok": True})
            if self.path == "/api/reset":
                if not page or self.headers.get(PAGE_HEADER) != "1":
                    return self._json({"error": "reset is for the helm page only"}, 403)
                heading = body.get("heading_true")
                if heading is not None:
                    try:
                        heading = float(heading)
                    except (TypeError, ValueError):
                        heading = math.nan
                    if not math.isfinite(heading):
                        return self._json({"error": "heading_true must be degrees true"}, 400)
                with station.lock:
                    station.rezero(now, heading)
                    start = heading_to_true_deg(station.helm.start_heading)
                return self._json({"ok": True, "heading_true": start})
            self._json({"error": "not found"}, 404)

    return Handler


def sim_truth(helm, link=None):
    """The base pose as lat, lon, degrees true and speed, from the fixed sim origin; FakeL4 reads this.
    With a simulated board (--link sim) it is the simulated rover's true pose and rate of turn instead,
    so the made up GPS and compass come from where the rover is, not from the helm's own odometry."""
    if hasattr(link, "truth"):
        return link.truth(SIM_ORIGIN)
    b = helm.base_pose()
    lat, lon = local_to_latlon(b.x, b.y, *SIM_ORIGIN)
    return lat, lon, heading_to_true_deg(b.heading), b.v


class HelmServer(ThreadingHTTPServer):
    """The API server. request_queue_size: the socketserver default listen backlog is 5, and connections
    past it are reset ("Connection reset by peer"): measured on the Mac at about 1% of requests under a
    burst of 130 a second, and 42 failed requests in a rehearsal while the Mac was busy. On the rover the
    Pi's cores are shared with Vision, so the helm can be slow to accept for a moment."""
    request_queue_size = 64
    daemon_threads = True

    def handle_error(self, request, client_address):
        """A client that gave up before its answer was written (the HMI on a slow link) is not a helm fault:
        one line, not a traceback, so the helm log stays readable."""
        import sys
        e = sys.exc_info()[1]
        if isinstance(e, (BrokenPipeError, ConnectionResetError, TimeoutError)):
            print(f"helm: {client_address[0]} closed before its answer was sent ({type(e).__name__})", flush=True)
            return
        super().handle_error(request, client_address)


def serve(station, port, host="127.0.0.1", page=True):
    server = HelmServer((host, port), make_handler(station, page))
    threading.Thread(target=station.loop, daemon=True).start()
    return server


def list_ports():
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    if not ports:
        print("no serial ports")
    for p in ports:
        print(f"{p.device}  {p.description}")


def check(url, wait_s=2.0):
    """Open the link, set the chassis type, ask for feedback. Sends no drive command."""
    rover = Rover(open_link(url))
    print(f"link   {rover.link.name}")
    print(f"sent   {rover.setup()}")
    print(f"sent   {rover.request_feedback()}")
    heard = []
    end = time.monotonic() + wait_s
    while time.monotonic() < end:
        heard += rover.poll()
        time.sleep(0.05)
    if rover.last_error:
        print(f"error  {rover.last_error}")
    print(f"heard  {len(heard)} lines")
    for line in heard[:5]:
        print(f"       {line}")
    if rover.feedback:
        fb = rover.feedback
        print(f"T:1001 L={fb.get('L')} R={fb.get('R')} battery={fb.get('v', 0) / 100:.2f} V")
        ok = True
    else:
        print("T:1001 none")
        ok = False
    rover.link.close()
    return ok


def heartbeat_arg(text):
    """--heartbeat-s: seconds above zero, or off (None)."""
    if text.strip().lower() == "off":
        return None
    return seconds_arg(text)


def seconds_arg(text):
    try:
        v = float(text)
    except ValueError:
        v = math.nan
    if not (math.isfinite(v) and v > 0):
        raise argparse.ArgumentTypeError("must be seconds above zero")
    return v


def start_recording(station, path, extra=None):
    """Open the full run recording and write its header. A recorder that cannot open its file stays off
    and says so in /api/state; nothing here raises."""
    import sys
    try:
        settings = station.recording_settings(extra)
    except Exception as e:
        settings = {"error": f"{type(e).__name__}: {e}"}
    header = {"kind": "header", "wall": time.time(), "t": time.monotonic(), "argv": list(sys.argv),
              "settings": settings}
    try:
        station.recorder = record.Recorder(path, header)
    except Exception as e:
        print(f"helm: recording off: {type(e).__name__}: {e}", flush=True)
        station.recorder = None
    return station.recorder


def recording_word(station):
    rec = station.recorder
    if rec is None:
        return "  recording off"
    return f"  record {rec.path}" if rec.on else f"  recording off: {rec.error}"


def main():
    ap = argparse.ArgumentParser(description="Manual helm page for the rover.")
    ap.add_argument("--link", default="dry", help="dry, sim (a simulated board and rover, for rehearsals on the Mac), "
                                                  "a serial port, socket://host:port, or http://board")
    ap.add_argument("--port", type=int, default=PORT, help="page port")
    ap.add_argument("--host", default="127.0.0.1", help="address to serve the page on")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--check", action="store_true", help="check the link and exit; no drive command")
    ap.add_argument("--gyro", metavar="CALIB", help="rover_calib.json: steer by the rover's measured heading")
    ap.add_argument("--imu", choices=["board", "pixhawk"], default="board",
                    help="with --gyro: heading and turn rate from the rover board's gyro (board), or from the "
                         "Pixhawk through L4 with no bias step (pixhawk; needs --l4). Distance is the wheels either way")
    ap.add_argument("--api-only", action="store_true", help="serve the API without the helm page")
    ap.add_argument("--arrive", type=float, metavar="M", help="arrival radius in metres (default 1.0)")
    ap.add_argument("--log", action=argparse.BooleanOptionalAction, default=None,
                    help="write every tick to helm_<time>.csv; on by default with --gyro")
    ap.add_argument("--relay", type=int, nargs="?", const=10111, metavar="PORT",
                    help="L10: relay the board's NMEA plus $HCHDT to CLDP on this TCP port (10111)")
    ap.add_argument("--heading", type=float, default=0.0, metavar="DEG",
                    help="true heading the vessel points at Reset (default 0)")
    ap.add_argument("--l4", nargs="?", const="cldp", choices=["cldp", "fake"],
                    help="read GPS and compass from CLDP's L4 (cldp), or a made up one over the sim (fake)")
    ap.add_argument("--cldp", metavar="DIR", help="CLDP folder holding nav/link.py (default: look in the usual places)")
    ap.add_argument("--l4-port", type=int, default=L4_PORT, help=f"L4 UDP port (default {L4_PORT})")
    ap.add_argument("--vision", type=int, nargs="?", const=L1_PORT, metavar="PORT",
                    help=f"read Vision's L1 detections on this UDP port (default {L1_PORT}) and track the capsule")
    ap.add_argument("--min-confidence", type=float, metavar="C",
                    help="detections below this confidence are logged but not tracked (default 0.5)")
    ap.add_argument("--gps", action="store_true", help="Navigation steers by the L4 fix and compass; needs --l4")
    ap.add_argument("--heartbeat-s", type=heartbeat_arg, default=HEARTBEAT_S, metavar="SECONDS|off",
                    help=f"once armed, this long without a heartbeat latches a stop (default {HEARTBEAT_S:g}); "
                         "off: no heartbeat limit, a lost link never stops the rover")
    ap.add_argument("--orbit-radius-m", type=seconds_arg, default=None, metavar="METRES",
                    help="outdoors, the radius of the circle driven round the drop point (default 10)")
    ap.add_argument("--vision-silent-s", type=seconds_arg, default=VisionParams().silent_s, metavar="SECONDS",
                    help="Vision silent this long counts as down: it ends the capsule approach with a stop "
                         f"(default {VisionParams().silent_s:g})")
    ap.add_argument("--record", action=argparse.BooleanOptionalAction, default=None,
                    help="write the full run recording run_<time>.jsonl (every state, every API call); "
                         "on whenever the CSV log is on")
    ap.add_argument("--dodge", choices=["smooth", "legacy"], default="smooth",
                    help="how to go round obstacles: smooth (plan a path once, keep speed; default) or legacy "
                         "(the 17 Nov heading search, slow, with the 17 Nov rover drive numbers)")
    ap.add_argument("--capsule-memory", choices=["on", "off"], default="on",
                    help="on (default): a capsule out of sight is headed for and looked at where it was last seen, "
                         "and one seen in transit is looked for at the drop point; off: as before 18 Nov, a track "
                         "lost for 5 s means a search, and the drop point always starts the orbit")
    ap.add_argument("--capsule-corridor", choices=["on", "off"], default="on",
                    help="on (default): in the approach, an obstacle on the line to the capsule is the capsule seen "
                         "as an obstacle and is not gone round (a real cone there is not either); off: every "
                         "confirmed obstacle is gone round, as before 18 Nov")
    ap.add_argument("--zero-at-start", action="store_true",
                    help="odometry test runs: a mission start first starts the map again where the vessel "
                         "sits, facing 0 deg true, so the drop point is relative to it then (not with --gps)")
    args = ap.parse_args()
    if args.gps and not args.l4:
        ap.error("--gps needs --l4")
    if args.zero_at_start and args.gps:
        ap.error("--zero-at-start is for odometry runs, not --gps")
    if args.imu == "pixhawk" and not (args.gyro and args.l4):
        ap.error("--imu pixhawk needs --gyro CALIB (for the wheel scale) and --l4")

    if args.list:
        return list_ports()
    if args.check:
        raise SystemExit(0 if check(args.link) else 1)

    if args.dodge == "legacy":
        preset = ROVER_GPS_LEGACY if args.gps else ROVER_LEGACY
    else:
        preset = ROVER_GPS if args.gps else ROVER
    guidance = Guidance(replace(preset, accept_radius_m=args.arrive) if args.arrive else preset)
    monitor = ProgressMonitor(PROGRESS_GPS) if args.gps else None
    want_log = (args.gyro or args.l4) if args.log is None else args.log
    stamp = time.strftime("%Y%m%d-%H%M%S")
    log_path = f"helm_{stamp}.csv" if want_log else None
    want_record = bool(want_log) if args.record is None else args.record
    if args.gyro:
        calib = load_calib(args.gyro)
        sensor = AttitudeOdometry(calib) if args.imu == "pixhawk" else GyroOdometry(calib)
        drive = LEGACY_DRIVE if args.dodge == "legacy" else SMOOTH_DRIVE
        helm = Helm(start_true_deg=args.heading, guidance=guidance, sensor=sensor,
                    vessel=RoverVessel(TurnRateLoop(), drive), monitor=monitor, use_gnss=args.gps,
                    dodge=make_dodge(args.dodge))
        rover = Rover(open_link(args.link), odometry=sensor)
    else:
        helm = Helm(start_true_deg=args.heading, guidance=guidance, monitor=monitor, use_gnss=args.gps,
                    dodge=make_dodge(args.dodge))
        rover = Rover(open_link(args.link))
    gnss = None
    if args.l4 == "cldp":
        gnss = L4Source(open_cldp(args.cldp, args.l4_port), "cldp")
    elif args.l4 == "fake":
        gnss = L4Source(FakeL4(lambda: sim_truth(helm, rover.link)), "fake")
    relay = NmeaRelay(args.relay) if args.relay else None
    vision, vlog_path = None, None
    if args.vision:
        vp = VisionParams(silent_s=args.vision_silent_s)
        if args.min_confidence is not None:
            vp = replace(vp, min_confidence=args.min_confidence)
        vision = VisionSource(VisionLink(args.vision), vp)
        vlog_path = f"vision_{stamp}.csv"
    helm.heartbeat_s = args.heartbeat_s
    station = Station(rover, helm, log_path, relay, gnss, vision, vlog_path)
    station.zero_at_start = args.zero_at_start
    station.orbit_radius_m = args.orbit_radius_m
    station.memory_on = args.capsule_memory == "on"
    helm.capsule_corridor = args.capsule_corridor == "on"
    record_path = None
    if want_record:
        record_path = f"run_{stamp}.jsonl"
        start_recording(station, record_path, {"imu": args.imu if args.gyro else None, "link": args.link,
                                               "l4": args.l4, "gps": args.gps, "vision_port": args.vision,
                                               "ais_mode": "off" if helm.avoid.off else
                                               "wide" if helm.avoid.params is ROVER_WIDE else "demo",
                                               "arrive_m": args.arrive, "heading_at_reset": args.heading})
    server = serve(station, args.port, args.host, page=not args.api_only)
    ais_word = "off" if helm.avoid.off else "wide" if helm.avoid.params is ROVER_WIDE else "demo"   # ARKNAV_AIS
    print(f"helm on http://{args.host}:{args.port}  link {station.rover.link.name}"
          + (("  steering by the Pixhawk heading" if args.imu == "pixhawk" else "  steering by gyro") if args.gyro else "") + ("  api only, no page" if args.api_only else "")
          + f"  arrive {guidance.params.accept_radius_m} m  dodge {args.dodge}  "
          + ("no heartbeat limit" if args.heartbeat_s is None else f"heartbeat {args.heartbeat_s:g} s")
          + f"  capsule memory {args.capsule_memory}  corridor {args.capsule_corridor}  AIS {ais_word}" + (f"  log {log_path}" if log_path else "")
          + (f"  relay {relay.name}" if relay else "")
          + (f"  L4 {args.l4}" if args.l4 else "") + ("  steering by GPS" if args.gps else "")
          + (f"  vision UDP {args.vision}, min confidence {vision.params.min_confidence}, "
             f"silent after {vision.params.silent_s:g} s, log {vlog_path}" if vision else "")
          + (recording_word(station) if record_path else ""), flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        station.running = False
        with station.lock:
            station.rover.stop()
        station.rover.link.close()
        if relay:
            relay.close()
        if station.log_file:
            station.log_file.close()
        if vision:
            vision.link.close()
        if station.vlog_file:
            station.vlog_file.close()
        if station.recorder is not None:
            station.recorder.close()


if __name__ == "__main__":
    main()
