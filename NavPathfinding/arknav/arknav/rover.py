"""Thin driver for the Waveshare rover's ESP32 board.

The board takes one JSON command per line (Waveshare `ugv_base_ros`
firmware, `json_cmd.h`). This module turns a forward speed and a turn rate
into `{"T":13,"X":m/s,"Z":rad/s}` and hands it to a link. physics.py never
imports this.

Links, picked by the URL given to open_link():

    dry                      nothing sent; commands are only recorded
    sim                      a simulated board and rover on the Mac (simboard.py), for rehearsals
    /dev/cu.usbserial-XXXX   USB cable from this Mac to the board, 115200 baud
    socket://127.0.0.1:5003  anything pyserial opens: Luke's mock ESP32, loop:// in tests
    http://192.168.4.1       the board's own Wi-Fi web server, GET /js?json=...
"""

import json
import math
import time
import urllib.parse
import urllib.request
from dataclasses import dataclass

from arknav.frames import true_deg_to_heading
from arknav.guidance import CRUISE, MANUAL, SLOW, STOP, STOPPED

BAUD = 115200

CMD_ROS_CTRL = 13          # {"T":13,"X":m/s,"Z":rad/s}, Z positive turns left
CMD_BASE_FEEDBACK = 130    # ask for one T:1001
CMD_MM_TYPE_SET = 900      # chassis type; the board forgets it at power off
FEEDBACK_BASE_INFO = 1001

# {"T":900,"main":1,"module":0} is RaspRover (four wheel drive), no module.
RASPROVER_MAIN = 1


def encode(cmd):
    return json.dumps(cmd, separators=(",", ":"))


class DryLink:
    name = "dry"

    def __init__(self):
        self.sent = []

    def send(self, line):
        self.sent.append(line)

    def read_lines(self):
        return []

    def close(self):
        pass


class SerialLink:
    def __init__(self, url):
        import serial  # only needed when a real port is used

        self.name = url
        self.port = serial.serial_for_url(url, BAUD, timeout=0)
        self._buf = b""

    def send(self, line):
        self.port.write((line + "\n").encode("ascii"))

    def read_lines(self):
        waiting = self.port.in_waiting
        if waiting:
            self._buf += self.port.read(waiting)
        *lines, self._buf = self._buf.split(b"\n")
        return [raw.decode("ascii", "replace").strip() for raw in lines if raw.strip()]

    def close(self):
        self.port.close()


class HttpLink:
    """The board's web server answers each command with its feedback, if any."""

    def __init__(self, base, timeout=0.5):
        self.name = base
        self.base = base.rstrip("/")
        self.timeout = timeout
        self._replies = []

    def send(self, line):
        url = self.base + "/js?json=" + urllib.parse.quote(line)
        with urllib.request.urlopen(url, timeout=self.timeout) as reply:
            text = reply.read().decode("ascii", "replace").strip()
        if text:
            self._replies.append(text)

    def read_lines(self):
        out, self._replies = self._replies, []
        return out

    def close(self):
        pass


def open_link(url):
    if url in (None, "", "dry"):
        return DryLink()
    if url == "sim":
        from arknav.simboard import SimBoardLink   # simulation side only
        return SimBoardLink()
    if url.startswith(("http://", "https://")):
        return HttpLink(url)
    return SerialLink(url)


class Rover:
    def __init__(self, link, odometry=None):
        self.link = link
        self.odometry = odometry   # a GyroOdometry or AttitudeOdometry, fed every T:1001
        self.last_sent = None
        self.last_error = None
        self.feedback = None       # latest T:1001 as a dict
        self.feedback_at = None

    def _send(self, cmd):
        line = encode(cmd)
        try:
            self.link.send(line)
            self.last_error = None
        except Exception as e:     # a dropped cable or Wi-Fi must not kill the loop
            self.last_error = f"{type(e).__name__}: {e}"
        self.last_sent = line
        return line

    def setup(self):
        return self._send({"T": CMD_MM_TYPE_SET, "main": RASPROVER_MAIN, "module": 0})

    def drive(self, v, r):
        return self._send({"T": CMD_ROS_CTRL, "X": round(v, 3), "Z": round(r, 3)})

    def stop(self):
        return self.drive(0.0, 0.0)

    def request_feedback(self):
        return self._send({"T": CMD_BASE_FEEDBACK})

    def poll(self, now=None):
        """Read whatever the board said; keep the latest T:1001."""
        try:
            lines = self.link.read_lines()
        except Exception as e:
            self.last_error = f"{type(e).__name__}: {e}"
            return []
        for line in lines:
            try:
                msg = json.loads(line)
            except ValueError:
                continue
            if isinstance(msg, dict) and msg.get("T") == FEEDBACK_BASE_INFO:
                self.feedback = msg
                self.feedback_at = time.time() if now is None else now
                if self.odometry is not None:
                    self.odometry.update(time.monotonic() if now is None else now, msg)
        return lines


# Closed loop steering on the rover. Measured on 8 Oct 2026 (OPEN_ITEMS.md):
# the rover turns at about 0.45 of the Z it is sent, and 0.38 to 0.54
# depending on direction and speed, so a fixed factor alone is not enough.
TURN_GAIN = 0.45        # real yaw rate per unit Z, feedforward only
TURN_KI = 1.5           # Z per radian of accumulated yaw rate error
Z_MAX = 3.0             # largest Z sent, rad/s; the highest rate tested on 8 Oct
REST_V = 0.005          # m/s; below this speed and REST_R the turn loop counts as at rest
REST_R = 0.005          # rad/s


def load_calib(path):
    with open(path) as f:
        calib = json.load(f)
    for key in ("gz_bias", "gz_per_deg", "left_is_positive"):
        if key not in calib:
            raise ValueError(f"{path} has no {key}; run arknav.rover_calibrate bias and spin")
    return calib


class GyroOdometry:
    """Where the rover is, from its own board: heading from the gyro, distance
    from the wheel encoders. Rover only; the boat gets this from GNSS and a
    compass instead.

    Same frame as physics.py: metres east and north of the start, heading in
    radians counterclockwise from east, yaw rate positive turning left.
    """

    MAX_GAP_S = 0.5     # a longer silence is not integrated as one step
    SPEED_WINDOW_S = 0.5

    def __init__(self, calib, heading=0.0):
        self.bias = calib["gz_bias"]
        self.per_deg = calib["gz_per_deg"]
        # Counts per degree differ by direction (camera checked, 8 Oct); use both when known.
        self.per_deg_pos = calib.get("gz_per_deg_pos", self.per_deg)
        self.per_deg_neg = calib.get("gz_per_deg_neg", self.per_deg)
        self.sign = 1 if calib["left_is_positive"] else -1
        # Real metres per encoder metre; the encoders read 3 to 6% long against tape (20 and 21 Oct).
        self.odo_scale = calib.get("odo_scale", 1.0)
        self.reset(heading)

    def reset(self, heading=0.0):
        self.x = 0.0
        self.y = 0.0
        self.heading = heading
        self.v = 0.0
        self.r = 0.0
        self.last_t = None
        self.last_odo = None
        self.win_d = 0.0
        self.win_t = 0.0

    def update(self, now, msg):
        if "gz" not in msg:
            return
        counts = msg["gz"] - self.bias
        r = self.sign * math.radians(counts / (self.per_deg_pos if counts > 0 else self.per_deg_neg))
        odo = (msg.get("odl", 0) / 100.0 * self.odo_scale, msg.get("odr", 0) / 100.0 * self.odo_scale)
        if self.last_t is not None and 0 < now - self.last_t <= self.MAX_GAP_S:
            dt = now - self.last_t
            self.heading += self.r * dt
            d = ((odo[0] - self.last_odo[0]) + (odo[1] - self.last_odo[1])) / 2.0
            self.x += d * math.cos(self.heading)
            self.y += d * math.sin(self.heading)
            # Samples arrive in bursts microseconds apart, so speed is taken over
            # at least SPEED_WINDOW_S; one burst gap read 490 m/s (20 Oct).
            self.win_d += d
            self.win_t += dt
            if self.win_t >= self.SPEED_WINDOW_S:
                self.v = self.win_d / self.win_t
                self.win_d = self.win_t = 0.0
        self.r = r
        self.last_t = now
        self.last_odo = odo


class AttitudeOdometry:
    """Where the rover is, with the heading and turn rate from an attitude
    source off the board (the Pixhawk, through CLDP's L4) and the distance from
    the wheel encoders. Built 5 Nov 2026 after the board's IMU froze in the
    field. Needs no gyro bias or scale: the Pixhawk keeps its own. Rover only:
    the boat has no wheels.

    Same frame as GyroOdometry, except the heading is absolute (degrees true
    from the source), so reset() zeroes the position and keeps the heading.
    last_t is the older of the encoder feedback and the heading sample, so a
    lost Pixhawk reads as a stale fix and the autopilot stops.
    """

    MAX_GAP_S = 0.5
    SPEED_WINDOW_S = 0.5
    CARRY_S = 0.5       # the heading is carried past its sample by the turn rate for at most this long

    def __init__(self, calib=None, heading=0.0):
        self.odo_scale = (calib or {}).get("odo_scale", 1.0)
        self.heading = heading      # until the first attitude sample
        self.heading_t = None
        self.r = 0.0
        self.reset(heading)

    def reset(self, heading=0.0):
        self.x = 0.0
        self.y = 0.0
        if self.heading_t is None:
            self.heading = heading
        self.v = 0.0
        self.odo_t = None
        self.last_odo = None
        self.win_d = 0.0
        self.win_t = 0.0

    @property
    def last_t(self):
        if self.odo_t is None or self.heading_t is None:
            return None
        return min(self.odo_t, self.heading_t)

    def set_attitude(self, now, heading_true, heading_t, rot_deg_min):
        """This tick's attitude: degrees true, when it was measured (helm clock), and the
        rate of turn in degrees a minute, starboard positive. None means unknown."""
        if heading_true is None or heading_t is None:
            return
        self.r = 0.0 if rot_deg_min is None else -math.radians(rot_deg_min / 60.0)
        carry = min(max(now - heading_t, 0.0), self.CARRY_S)
        self.heading = true_deg_to_heading(heading_true) + self.r * carry
        self.heading_t = heading_t

    def update(self, now, msg):
        if "odl" not in msg:
            return
        odo = (msg.get("odl", 0) / 100.0 * self.odo_scale, msg.get("odr", 0) / 100.0 * self.odo_scale)
        if self.odo_t is not None and 0 < now - self.odo_t <= self.MAX_GAP_S:
            dt = now - self.odo_t
            d = ((odo[0] - self.last_odo[0]) + (odo[1] - self.last_odo[1])) / 2.0
            self.x += d * math.cos(self.heading)
            self.y += d * math.sin(self.heading)
            self.win_d += d
            self.win_t += dt
            if self.win_t >= self.SPEED_WINDOW_S:
                self.v = self.win_d / self.win_t
                self.win_d = self.win_t = 0.0
        self.odo_t = now
        self.last_odo = odo


class TurnRateLoop:
    """Picks the Z that makes the rover really turn at the rate asked for.

    Feedforward divides by the measured gain; the integral of the rate error
    makes up whatever the floor, the battery or a loose wheel takes away.

    reset_on_reversal (the smooth drive, 18 Nov 2026): when the rate error turns
    against the integral, the integral restarts from zero instead of unwinding
    slowly. On 17 Nov the wheels stuck while the integral grew, then broke free
    and the stored integral spun the rover 8 to 23 deg past the heading asked for
    (helm_20261117-213307.csv, 21:36:10 to 21:36:23 UTC).
    """

    def __init__(self, gain=TURN_GAIN, ki=TURN_KI, z_max=Z_MAX, i_max=None, reset_on_reversal=False):
        self.gain = gain
        self.ki = ki
        self.z_max = z_max
        self.i_max = z_max if i_max is None else i_max   # cap on the correction, so stuck wheels do not wind it up
        self.integral = 0.0
        self.reset_on_reversal = reset_on_reversal

    def command(self, v_want, r_want, r_real, dt):
        if abs(v_want) < REST_V and abs(r_want) < REST_R:
            # at rest: send nothing, carry nothing over. The boat model coasts toward
            # zero without reaching it, so an exact zero test never fired and a hand
            # turn wound the integral up into a spin (15 Oct 2026).
            self.integral = 0.0
            return 0.0
        err = r_want - r_real
        if self.reset_on_reversal and err * self.integral < 0:
            self.integral = 0.0
        self.integral += self.ki * err * dt
        self.integral = max(-self.i_max, min(self.i_max, self.integral))
        z = r_want / self.gain + self.integral
        return max(-self.z_max, min(self.z_max, z))


# Turning in place by the gyro, proven on 8 Oct 2026 (rover_calibrate turn):
# ten 90 deg turns within 1.7 deg. The autopilot turn uses the same recipe.
TURN_I_MAX = 1.0        # cap on the turn loop integral while turning in place
TURN_R_MIN = 0.25       # rad/s; slower than this the wheels stick
TURN_R_MAX = 0.6        # rad/s; faster and wheels that break free overshoot
TURN_SLOW_GAIN = 1.0    # rad/s per radian left, so it slows over the last 35 deg
COAST_S = 0.3           # it keeps turning this long after a stop command


def turn_in_place_rate(err, r_real):
    """Turn rate to ask for with err radians left to turn (left positive), or 0.0
    when it is close enough that coasting carries it the rest of the way."""
    coast = abs(r_real) * COAST_S if r_real * err > 0 else 0.0
    if abs(err) < math.radians(0.5) + coast:
        return 0.0
    r_want = max(-TURN_R_MAX, min(TURN_R_MAX, TURN_SLOW_GAIN * err))
    if abs(r_want) < TURN_R_MIN:
        r_want = math.copysign(TURN_R_MIN, err)
    return r_want


@dataclass(frozen=True)
class RoverDrive:
    """How the rover stand in makes the heading and speed asked for. Rover only, never sent to a boat."""
    v_slow: float              # m/s for SLOW
    v_cruise: float            # m/s for CRUISE
    turn_in_place_deg: float   # heading error past this: stop and turn in place
    turn_done_deg: float       # back to driving once under this
    kp_drive: float            # rad/s of turn per radian of heading error while driving
    r_drive_max: float         # rad/s
    drive_i_max: float         # cap on the turn loop integral while driving
    reset_on_reversal: bool    # restart the integral when the rate error turns against it


# Yesterday's numbers (17 Nov and before), restored by the helm's --dodge legacy.
LEGACY_DRIVE = RoverDrive(v_slow=0.12, v_cruise=0.30, turn_in_place_deg=20.0, turn_done_deg=4.0,
                          kp_drive=1.0, r_drive_max=0.3, drive_i_max=Z_MAX, reset_on_reversal=False)
# Smooth (18 Nov 2026), from the 17 Nov outdoor runs (helm_20261117-*.csv):
# * At cruise (0.30 m/s) it steers while driving: heading errors of 10 to 12 deg closed in
#   1.2 to 1.5 s with |Z| at most 0.6, then held within 3 deg for 6 to 8 s. The turn rate
#   came out at 0.69 of Z (median, Z 0.2 to 0.5). So a modest error is steered out on the
#   move: the pivot threshold goes from 20 to 40 deg.
# * At slow (0.12 m/s) it barely steers: 0.07 to 0.17 of Z, the wheels stuck until |Z|
#   reached about 1.0, then lurched at 0.5 rad/s. The integral never needed more than
#   about 0.8 to break free, so it is capped at 1.2 while driving and restarts on reversal.
# * Pivots ended while still turning at 0.3 to 1.1 rad/s and overshot 8 to 23 deg: the
#   pivot now hands over to driving at 10 deg and lets the driving loop finish the turn.
SMOOTH_DRIVE = RoverDrive(v_slow=0.12, v_cruise=0.30, turn_in_place_deg=40.0, turn_done_deg=10.0,
                          kp_drive=1.0, r_drive_max=0.3, drive_i_max=1.2, reset_on_reversal=True)


class RoverVessel:
    """The rover standing in for the partner team's boat: follows a NavCommand.

    Built for what the floor showed on 20 Oct 2026: turning in place by the
    gyro works, turning while driving forward barely does at slow speed. So far
    off the commanded heading it turns in place first, then drives at the speed
    for the request and steers the rest of the way on the move. How far off is
    far is the drive profile (SMOOTH_DRIVE by default, LEGACY_DRIVE for --dodge
    legacy). These numbers exist only for this project and are never sent to a
    boat. Every one is UNCONFIRMED, see OPEN_ITEMS.md.
    """

    kind = "rover"
    V_MANUAL_MAX = 0.5       # m/s at full manual throttle
    R_MANUAL_MAX = 0.8       # rad/s at full manual rudder

    def __init__(self, turn_loop=None, drive=SMOOTH_DRIVE):
        self.loop = turn_loop or TurnRateLoop()
        self.drive = drive
        self.loop.reset_on_reversal = drive.reset_on_reversal
        self.phase = "idle"

    # Kept so older code reading the class constants still works; the profile is what counts.
    V_SLOW = LEGACY_DRIVE.v_slow
    V_CRUISE = LEGACY_DRIVE.v_cruise
    TURN_IN_PLACE_DEG = LEGACY_DRIVE.turn_in_place_deg
    TURN_DONE_DEG = LEGACY_DRIVE.turn_done_deg

    def reset(self, heading=0.0):
        self.loop.integral = 0.0
        self.phase = "idle"

    def _set_phase(self, phase):
        if phase != self.phase:
            self.loop.integral = 0.0      # a fresh integral for every phase
            self.loop.i_max = TURN_I_MAX if phase in ("turning", "facing") else (
                self.drive.drive_i_max if phase == "driving" else self.loop.z_max)
        self.phase = phase

    def follow(self, cmd, fix, dt):
        d = self.drive
        r_real = fix.yaw_rate
        if cmd.mode == STOPPED:
            self._set_phase("stopped")
            return 0.0, 0.0
        if cmd.mode == MANUAL:
            self._set_phase("manual")
            if not cmd.drive:
                return 0.0, 0.0
            v = cmd.drive["thrust"] * self.V_MANUAL_MAX
            r_want = cmd.drive["steer"] * self.R_MANUAL_MAX
            return v, self.loop.command(v, r_want, r_real, dt)
        if cmd.speed_request == STOP and cmd.heading_error_deg is not None:
            # Make no way but face the heading asked for (the capsule approach's handoff).
            self._set_phase("facing")
            r_want = turn_in_place_rate(math.radians(-cmd.heading_error_deg), r_real)
            return 0.0, self.loop.command(0.0, r_want, r_real, dt)
        if cmd.speed_request not in (SLOW, CRUISE) or cmd.heading_error_deg is None:
            self._set_phase("idle")
            return 0.0, 0.0
        err_deg = cmd.heading_error_deg               # starboard positive
        err_left = math.radians(-err_deg)             # this frame turns left positive
        if self.phase != "turning" and abs(err_deg) > d.turn_in_place_deg:
            self._set_phase("turning")
        elif self.phase == "turning" and abs(err_deg) < d.turn_done_deg:
            self._set_phase("driving")
        elif self.phase not in ("turning", "driving"):
            self._set_phase("driving")
        if self.phase == "turning":
            r_want = turn_in_place_rate(err_left, r_real)
            return 0.0, self.loop.command(0.0, r_want, r_real, dt)
        v = d.v_slow if cmd.speed_request == SLOW else d.v_cruise
        r_want = max(-d.r_drive_max, min(d.r_drive_max, d.kp_drive * err_left))
        return v, self.loop.command(v, r_want, r_real, dt)
