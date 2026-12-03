"""Simulation scenes: the whole helm (Station) driving a model of the rover past cones and to a capsule.

Built 18 Nov 2026 to compare the smooth way round obstacles with the legacy one
on the same scene, and to test the capsule memory. Nothing here runs on the rover.

    python3 -m arknav.scene            # the 60 ft transit with two cones, smooth against legacy

The rover model (RoverModel) is fitted to the 17 Nov outdoor runs
(field_logs/2026-11-17/helm_*.csv), not to any physics:
* forward speed follows the speed sent with a 0.4 s lag;
* the turn rate needs |Z| past a breakaway level before it starts (1.7 at rest,
  1.0 at 0.12 m/s, 0.3 at 0.30 m/s: the wheels stuck until then on 17 Nov), then
  runs at gain * (|Z| - deadband), with a 0.3 s lag. At 0.30 m/s that gives about
  0.2 rad/s for Z 0.35 (measured median 0.197 for Z 0.2 to 0.5); at 0.12 m/s
  about 0.1 for Z 0.5 to 0.8 (measured 0.099).

The camera (SceneCamera) sends one L1 message a tick with every cone and the
capsule inside 50 deg of the bow. Noise, from the same runs: bearing 2 deg and
range 3% (1 sigma), which scatters the placed positions about 0.1 m at 2 m as
measured (0.10 m median while driving); cone ranges past 3 m read short by 4% a
metre (the far object's placed position crept 1.6 m outward as the rover closed
from 6.8 to 3.7 m); 1 in 10 detections missed. As in run 2, the capsule can also
come through as an "obstacle" at 0.72 of its range on the same bearing.
"""

import math
import random

from arknav.frames import local_to_latlon
from arknav.guidance import ROVER_GPS, ROVER_GPS_LEGACY, STOP, Guidance, SLOW, wrap180
from arknav.gnss import KNOT, L4Source
from arknav.helm import SIM_ORIGIN, Helm, Station
from arknav.obstacles import make_dodge
from arknav.progress import ROVER_GPS as PROGRESS_GPS
from arknav.progress import ProgressMonitor
from arknav.rover import LEGACY_DRIVE, SMOOTH_DRIVE, DryLink, Rover, RoverVessel, TurnRateLoop
from arknav.simboard import RoverModel  # noqa: F401 (the model lives in simboard.py since 18 Nov)
from arknav.vision import Detection, VisionParams, VisionSource

DT = 0.1


class TruthSensor:
    """The helm's sensor reading the model's truth (the odometry a perfect rover would give)."""

    def __init__(self, model, clock):
        self.model, self.clock = model, clock

    def reset(self, heading=0.0):
        pass

    x = property(lambda s: s.model.x)
    y = property(lambda s: s.model.y)
    heading = property(lambda s: s.model.heading)
    v = property(lambda s: s.model.v)
    r = property(lambda s: s.model.r)
    last_t = property(lambda s: s.clock[0])


class SceneCamera:
    """An L1 link that sees the scene from the model's pose (see the module notes for the noise)."""

    HALF_FOV_DEG = 50.0
    CONE_RANGE = (0.3, 12.0)
    CAPSULE_RANGE = (0.3, 25.0)

    def __init__(self, model, clock, cones, capsule=None, seed=1, capsule_as_obstacle=True,
                 hidden=(), lone_phantom=0.0):
        self.model, self.clock = model, clock
        self.cones = list(cones)
        self.capsule = capsule
        self.rng = random.Random(seed)
        self.capsule_as_obstacle = capsule_as_obstacle
        self.hidden = list(hidden)      # (from_s, to_s): the capsule is not detected (taken away, or a test gap)
        self.lone_phantom = lone_phantom   # chance that a frame missing the capsule box still has its "obstacle" box
        self.items = []
        self.received = 0

    def _see(self, tx, ty, lo, hi):
        m = self.model
        hdg = math.degrees(math.atan2(math.cos(m.heading), math.sin(m.heading)))
        dx, dy = tx - m.x, ty - m.y
        rng = math.hypot(dx, dy)
        rel = wrap180(math.degrees(math.atan2(dx, dy)) - hdg)
        if not (lo <= rng <= hi and abs(rel) <= self.HALF_FOV_DEG):
            return None
        if self.rng.random() < 0.1:
            return None
        return rng, rel + self.rng.gauss(0.0, 2.0)

    def frame(self):
        t = self.clock[0]
        dets = []
        for cx, cy in self.cones:
            seen = self._see(cx, cy, *self.CONE_RANGE)
            if seen:
                rng, rel = seen
                rng *= (1.0 - 0.04 * max(0.0, rng - 3.0)) * (1.0 + self.rng.gauss(0.0, 0.03))
                dets.append(Detection("obstacle", rel, rng, 0.8, 100.0 + t))
        if self.capsule is not None and not any(a <= t < b for a, b in self.hidden):
            seen = self._see(*self.capsule, *self.CAPSULE_RANGE)
            if seen:
                rng, rel = seen
                rng *= 1.0 + self.rng.gauss(0.0, 0.03)
                dets.append(Detection("capsule", rel, rng, 0.85, 100.0 + t))
                if self.capsule_as_obstacle:
                    dets.append(Detection("obstacle", rel + self.rng.gauss(0.0, 0.5), 0.72 * rng, 0.7, 100.0 + t))
            elif self.lone_phantom and self.rng.random() < self.lone_phantom:
                # The capsule box missed this frame but its "obstacle" box came through (2 of 583 frames on 17 Nov).
                m = self.model
                hdg = math.degrees(math.atan2(math.cos(m.heading), math.sin(m.heading)))
                dx, dy = self.capsule[0] - m.x, self.capsule[1] - m.y
                rng = math.hypot(dx, dy)
                rel = wrap180(math.degrees(math.atan2(dx, dy)) - hdg)
                if self.CAPSULE_RANGE[0] <= rng <= self.CAPSULE_RANGE[1] and abs(rel) <= self.HALF_FOV_DEG:
                    dets.append(Detection("obstacle", rel + self.rng.gauss(0.0, 2.0), 0.72 * rng, 0.7, 100.0 + t))
        self.items.append((t, 100.0 + t, self.received, dets))
        self.received += 1

    def pop(self):
        out, self.items = self.items, []
        return out


class SceneGPS:
    """An L4 link (Luke's snapshot shape) for the scene: the model's true position plus a GPS error
    given as a function of time, err(t) -> (metres east, metres north), at 1 Hz; the compass is the
    true heading at 10 Hz with the rate of turn (the Pixhawk's, as on the rover). For the GPS drift
    scenes (18 Nov 2026): steering by GPS while the obstacles are kept on odometry."""

    def __init__(self, model, clock, err, origin=SIM_ORIGIN):
        self.model, self.clock, self.err, self.origin = model, clock, err, origin
        self.fix = None

    def snapshot(self):
        t, m = self.clock[0], self.model
        if self.fix is None or t - self.fix[0] >= 1.0 - 1e-9:
            e, n = self.err(t)
            self.fix = (t,) + local_to_latlon(m.x + e, m.y + n, *self.origin)
        hdg = math.degrees(math.atan2(math.cos(m.heading), math.sin(m.heading))) % 360.0
        own = {"has_fix": True, "lat": self.fix[1], "lon": self.fix[2], "accuracy_m": 1.0,
               "fix_age_s": t - self.fix[0], "heading_deg": hdg, "heading_age_s": 0.0,
               "sog_kn": m.v / KNOT, "cog_deg": hdg, "rot_deg_min": -math.degrees(m.r) * 60.0}
        return {"own": own, "targets": []}


class Scene:
    """A Station on a RoverModel in a field of cones, optionally with a capsule.
    The vessel starts at (0, 0) facing north (0 deg true). With gps (a function of time giving the
    GPS error in metres east and north), Navigation steers by a GPS fix and the compass as on the
    rover (--l4 --gps), while the obstacles and the capsule memory stay on odometry (the model's truth)."""

    def __init__(self, cones=(), capsule=None, dodge="smooth", seed=1, capsule_as_obstacle=True, hidden=(),
                 vision_params=None, scale="gps", gps=None, lone_phantom=0.0):
        self.clock = [0.0]
        self.model = RoverModel()
        drive = LEGACY_DRIVE if dodge == "legacy" else SMOOTH_DRIVE
        self.helm = Helm(sensor=TruthSensor(self.model, self.clock), vessel=RoverVessel(TurnRateLoop(), drive),
                         guidance=Guidance(ROVER_GPS_LEGACY if dodge == "legacy" else ROVER_GPS), monitor=ProgressMonitor(PROGRESS_GPS),
                         dodge=make_dodge(dodge))
        self.camera = SceneCamera(self.model, self.clock, cones, capsule, seed, capsule_as_obstacle, hidden,
                                  lone_phantom)
        vp = vision_params or VisionParams()
        self.vision = VisionSource(self.camera, vp, wall=lambda: 100.0 + self.clock[0], mono=lambda: self.clock[0])
        gnss = None
        if gps is not None:
            gnss = L4Source(SceneGPS(self.model, self.clock, gps), "scene")
            self.helm.use_gnss = True
        self.station = Station(Rover(DryLink()), self.helm, vision=self.vision, gnss=gnss)
        self.station.scale = scale     # outdoor presets for the mission and the capsule memory
        if gps is not None:
            self.station.tick(0.0, DT)  # the first fix becomes the map origin
        self.cones = list(cones)
        self.capsule = capsule
        self.ticks = []          # one dict a tick, for the measures
        self.on_tick = None      # called with the scene after each tick

    def latlon(self, x, y):
        return local_to_latlon(x, y, *self.helm.origin)

    def step(self):
        self.clock[0] += DT
        self.camera.frame()
        self.station.tick(self.clock[0], DT)
        sent = self.station.rover.last_sent
        v = z = 0.0
        if sent and '"T":13' in sent:
            import json
            msg = json.loads(sent)
            v, z = msg["X"], msg["Z"]
        self.model.step(v, z, DT)
        h, c = self.helm, self.helm.command
        self.ticks.append({
            "t": self.clock[0], "x": self.model.x, "y": self.model.y, "v_sent": v, "z_sent": z,
            "speed": c.speed_request if c else None, "heading_cmd": c.heading_cmd_deg_true if c else None,
            "phase": h.vessel.phase, "dodge": h.dodge.action, "mission": self.station.mission.phase,
            "approach": self.station.approach.state, "latched": h.latched, "status": h.guidance.status})
        if self.on_tick:
            self.on_tick(self)

    def run(self, seconds, until=None):
        for _ in range(round(seconds / DT)):
            self.step()
            if until is not None and until(self):
                break
        return self

    def measures(self, upto=None):
        """The scene test's measures over the ticks so far (or up to tick index upto)."""
        ticks = self.ticks[:upto]
        auto = [k for k in ticks if k["status"] == "underway" and not k["latched"]]
        pivots = sum(1 for a, b in zip(ticks, ticks[1:]) if b["phase"] == "turning" and a["phase"] != "turning")
        stops = sum(1 for a, b in zip(auto, auto[1:]) if b["speed"] == STOP and a["speed"] != STOP)
        slow_dodge = sum(DT for k in auto if k["speed"] == SLOW and k["dodge"] is not None)
        slow_all = sum(DT for k in auto if k["speed"] == SLOW)
        jumps = 0
        for a, b in zip(ticks, ticks[1:]):
            if a["heading_cmd"] is not None and b["heading_cmd"] is not None and \
                    abs(wrap180(b["heading_cmd"] - a["heading_cmd"])) > 3.0:
                jumps += 1
        closest = [min(math.hypot(cx - k["x"], cy - k["y"]) for k in ticks) for cx, cy in self.cones]
        arrived = next((k["t"] for k in ticks if k["status"] == "arrived"), None)
        stopped_wheels = sum(DT for k in auto if k["v_sent"] == 0.0)
        return {"arrived_s": None if arrived is None else round(arrived, 1), "pivots": pivots, "stops": stops, "slow_s_dodge": round(slow_dodge, 1),
                "slow_s_total": round(slow_all, 1), "heading_jumps_over_3deg": jumps,
                "closest_m": [round(c, 2) for c in closest], "wheels_stopped_s": round(stopped_wheels, 1),
                "plans": getattr(self.helm.dodge, "plans", None)}


TRANSIT_M = 18.29          # 60 ft
CONES = [(0.0, 8.0), (0.6, 9.2)]   # one on the line at 26 ft, one 2 ft to starboard and 4 ft beyond it


def transit_scene(dodge="smooth", seed=1, cones=CONES):
    s = Scene(cones, dodge=dodge, seed=seed)
    s.helm.set_target(*s.latlon(0.0, TRANSIT_M))
    s.run(150.0, until=lambda sc: sc.helm.guidance.status == "arrived")
    return s


def main():
    print(f"Transit {TRANSIT_M:.1f} m (60 ft) north at cruise; cones at {CONES} (m east, m north).")
    print("Clearance asked for: 0.5 m (1.6 ft) from a cone's centre. slow_s_total includes guidance's SLOW before "
          "the waypoint (3.5 m smooth, 6 m legacy); slow_s_dodge is the dodge's own.")
    for kind in ("smooth", "legacy"):
        rows = [transit_scene(kind, seed).measures() for seed in (1, 2, 3)]
        print(f"\n{kind}")
        for seed, m in zip((1, 2, 3), rows):
            print(f"  seed {seed}: " + ", ".join(f"{k} {v}" for k, v in m.items()))


if __name__ == "__main__":
    main()
