"""A simulated Waveshare board for whole mission rehearsals on the Mac (`--link sim`).

Simulation side only: nothing here runs on the rover, and Navigation never imports it.
It exists so the helm on the Mac can run the same code path as on the rover
(`--gyro CALIB --imu pixhawk`: RoverVessel, the turn rate loop, AttitudeOdometry from
wheel encoder feedback) instead of the boat hull SimVessel that `--link dry` uses.

    SimBoardLink   takes {"T":13,"X","Z"} lines like the board, steps a RoverModel on
                   the wall clock, and answers each poll with one T:1001 feedback line
                   (odl and odr in centimetres, gz in gyro counts, v the battery in
                   hundredths of a volt), plus the model's true pose under sim_* keys
                   so a rehearsal can place what the camera sees from where the rover
                   really is.
    RoverModel     the rover's response to X and Z, fitted to the 17 Nov outdoor runs
                   (moved here from scene.py, which still uses it).

With `--l4 fake`, the helm's FakeL4 reads truth() from this link (the model, not the
helm's own odometry), so the made up GPS and compass come from where the rover is.
"""

import json
import math
import time

from arknav.frames import heading_to_true_deg


def _lerp(v, table):
    """Linear in |v| through (v, value) points, held flat past the ends."""
    v = abs(v)
    if v <= table[0][0]:
        return table[0][1]
    for (v0, a), (v1, b) in zip(table, table[1:]):
        if v <= v1:
            return a + (b - a) * (v - v0) / (v1 - v0)
    return table[-1][1]


class RoverModel:
    """The rover's response to {"X": v, "Z": z}, fitted to 17 Nov. Frame as physics.py:
    x east, y north, heading radians counterclockwise from east, r positive left.

    * forward speed follows the speed sent with a 0.4 s lag;
    * the turn rate needs |Z| past a breakaway level before it starts (1.7 at rest,
      1.0 at 0.12 m/s, 0.3 at 0.30 m/s: the wheels stuck until then on 17 Nov), then
      runs at gain * (|Z| - deadband), with a 0.3 s lag.
    """

    BREAKAWAY = [(0.0, 1.7), (0.12, 1.0), (0.30, 0.3)]
    DEADBAND = [(0.0, 0.6), (0.12, 0.3), (0.30, 0.1)]
    GAIN = [(0.0, 0.7), (0.12, 0.6), (0.30, 0.8)]
    V_LAG_S = 0.4
    R_LAG_S = 0.3

    def __init__(self, x=0.0, y=0.0, heading=math.pi / 2):
        self.x, self.y, self.heading = x, y, heading
        self.v = 0.0
        self.r = 0.0
        self.travelled = 0.0

    def step(self, v_sent, z_sent, dt):
        self.v += (v_sent - self.v) * min(1.0, dt / self.V_LAG_S)
        turning = abs(self.r) > 0.05
        level = _lerp(self.v, self.DEADBAND) if turning else _lerp(self.v, self.BREAKAWAY)
        if abs(z_sent) > level:
            r_target = math.copysign(_lerp(self.v, self.GAIN) * (abs(z_sent) - _lerp(self.v, self.DEADBAND)), z_sent)
        else:
            r_target = 0.0
        self.r += (r_target - self.r) * min(1.0, dt / self.R_LAG_S)
        self.heading += self.r * dt
        self.x += self.v * math.cos(self.heading) * dt
        self.y += self.v * math.sin(self.heading) * dt
        self.travelled += self.v * dt


class SimBoardLink:
    """The board as a link (send, read_lines, close), driving a RoverModel on the wall clock."""

    name = "sim"
    MAX_STEP_S = 0.25        # a stalled poll is not integrated as one long step

    def __init__(self, model=None, clock=time.monotonic, battery_v=12.1, gz_per_deg=1.0, gz_bias=0.0):
        self.model = model or RoverModel()
        self.clock = clock
        self.battery_v = battery_v
        self.gz_per_deg, self.gz_bias = gz_per_deg, gz_bias
        self.v_sent = self.z_sent = 0.0
        self.last_t = None
        self.sent = []

    def send(self, line):
        self.sent.append(line)
        del self.sent[:-50]
        try:
            msg = json.loads(line)
        except ValueError:
            return
        if isinstance(msg, dict) and msg.get("T") == 13:
            self.v_sent, self.z_sent = float(msg.get("X", 0.0)), float(msg.get("Z", 0.0))

    def _step(self):
        now = self.clock()
        if self.last_t is not None:
            dt = min(max(now - self.last_t, 0.0), self.MAX_STEP_S)
            if dt > 0:
                self.model.step(self.v_sent, self.z_sent, dt)
        self.last_t = now

    def read_lines(self):
        self._step()
        m = self.model
        cm = round(m.travelled * 100.0)
        fb = {"T": 1001, "L": 0, "R": 0, "odl": cm, "odr": cm,
              "gz": round(self.gz_bias + math.degrees(m.r) * self.gz_per_deg, 2),
              "v": round(self.battery_v * 100), "sim_x": round(m.x, 4), "sim_y": round(m.y, 4),
              "sim_heading_true": round(heading_to_true_deg(m.heading), 3), "sim_wall": round(time.time(), 3)}
        return [json.dumps(fb, separators=(",", ":"))]

    def truth(self, origin):
        """(lat, lon, heading true, speed m/s, rate of turn deg/min starboard positive) for FakeL4."""
        from arknav.frames import local_to_latlon
        m = self.model
        lat, lon = local_to_latlon(m.x, m.y, *origin)
        return lat, lon, heading_to_true_deg(m.heading), m.v, -math.degrees(m.r) * 60.0

    def close(self):
        pass
