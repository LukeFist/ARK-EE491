#!/usr/bin/env python3
"""
MOCK ONLY - stand-ins for the rover's hardware.

Each class here pretends to be one real device. It says what that device
says, in the format the device uses, so the main program can be run and
tested before the hardware is wired up:

    MockGPS     the Holybro M9N GNSS module: $GN sentences once a second
    MockAIS     the em-trak B921 transceiver: !AIVDM for the traffic it
                hears, !AIVDO for what it transmits as us
    MockESP32   the Waveshare driver board: JSON commands in, JSON
                feedback out, and the wheels moving the rover in between
    MockCamera  the vision subsystem: a capsule at a chosen spot, reported
                as range and bearing whenever the rover's camera can see it
    Rover       where the rover is and how it is moving - the one thing
                all of them have to agree on

A device has the shape a serial line gives it: write(line) for what the
host sends, step(now) to do whatever it does on its own clock, and drain()
for what it has said since it was last asked. ports.py puts each one on a
TCP port, and the desktop demo hands them to the Runner in-process.
"""

import collections
import datetime
import json
import math
import time

from CLDP.nav.geo import NM_M
from CLDP.nav.ownship import OwnShipConfig
from CLDP.nmea import gnss
from CLDP.nmea.sentence import frame
from mock.sim.vessel import Vessel

MPS_TO_KNOTS = 3600.0 / NM_M
M_PER_DEG_LAT = NM_M * 60.0

# Where a fix is, how it is moving, and how sure it is. heading is None
# when nothing on board measures one.
Fix = collections.namedtuple("Fix", "lat lon sog cog heading accuracy_m")


def own_ship_fix(own):
    """What OwnShip last read off the bus, as a Fix, or None without one."""
    if not own.has_fix():
        return None
    return Fix(own.lat, own.lon, own.sog, own.cog, own.heading,
               own.accuracy_m)


class Device:
    """The serial-line shape every mock device shares."""

    def __init__(self):
        self._out = []

    def write(self, line, now=None):
        """Something the host sent. Ignored unless a device says otherwise:
        nothing is ever written to the M9N or the B921."""

    def step(self, now):
        """Do whatever the device does on its own clock."""

    def drain(self):
        """Every line said since the last call, oldest first."""
        out, self._out = self._out, []
        return out


# ------------------------------------------------------------------ rover --

# ROS_Driver/ugv_config.h, UGV Rover (mainType 2): wheel centre to wheel
# centre, which is what turns a difference in wheel speed into a turn.
TRACK_WIDTH_M = 0.172

# Below this the rover is standing still as far as a GNSS receiver can tell,
# and a course over ground means nothing.
MOVING_MPS = 0.01


class Rover:
    """A differential-drive rover: two wheel speeds in, a track out.

    With cruise set it drives a straight line at a fixed speed, for testing
    the main program before anything is sending the ESP32 drive commands.
    The first drive command ends it.
    """

    def __init__(self, lat, lon, heading=0.0):
        self.lat = lat
        self.lon = lon
        self.heading = heading % 360.0   # degrees true, where the nose points
        self.left = 0.0                  # wheel speeds, m/s
        self.right = 0.0
        self.odl = 0.0                   # metres each wheel has rolled
        self.odr = 0.0
        self.cruise = None               # knots, while nothing is driving it

    def drive(self, left, right):
        self.cruise = None
        self.left, self.right = float(left), float(right)

    def set_cruise(self, sog_kn, cog):
        self.cruise = sog_kn
        self.heading = cog % 360.0
        self.left = self.right = sog_kn / MPS_TO_KNOTS

    @property
    def speed(self):
        """m/s along the nose, negative in reverse."""
        return (self.left + self.right) / 2.0

    @property
    def yaw_rate(self):
        """rad/s, positive turning left, as a gyro's z axis reads it."""
        return (self.right - self.left) / TRACK_WIDTH_M

    @property
    def course(self):
        """Course over ground, or None when not going anywhere."""
        if abs(self.speed) < MOVING_MPS:
            return None
        return self.heading if self.speed > 0 else (self.heading + 180.0) % 360.0

    def step(self, dt):
        """Move forward by dt seconds.

        Not geo.advance(): that rounds to five decimals of a degree, a
        metre or so, and a rover moves centimetres per step.
        """
        if dt <= 0:
            return
        # Heading runs clockwise, so a left turn takes it down.
        self.heading = (self.heading
                        - math.degrees(self.yaw_rate * dt)) % 360.0
        course = self.course
        if course is not None:
            metres = abs(self.speed) * dt
            scale = max(math.cos(math.radians(self.lat)), 1e-6)
            self.lat += metres * math.cos(math.radians(course)) / M_PER_DEG_LAT
            self.lon += (metres * math.sin(math.radians(course))
                         / (M_PER_DEG_LAT * scale))
        self.odl += self.left * dt
        self.odr += self.right * dt

    def fix(self, accuracy_m=None):
        """Where the rover is, as a GNSS receiver would put it. No heading:
        nothing that feeds the GNSS or AIS measures one."""
        return Fix(self.lat, self.lon, abs(self.speed) * MPS_TO_KNOTS,
                   self.course, None, accuracy_m)


# -------------------------------------------------------------------- GNSS --

class RoverGNSS:
    """What the M9N on the rover says: $GN sentences and no heading.

    The M9N combines constellations, so it talks as GN rather than GP, and
    its puck's compass is on I2C rather than the UART, so no $HCHDT.
    """

    ACCURACY_M = 2.5            # an M9N with a clear sky, give or take

    def __init__(self, rover):
        self.rover = rover

    def speed_source(self):
        return "mock M9N"

    def sentences(self):
        f = self.rover.fix(self.ACCURACY_M)
        lines = gnss.fix_sentences(
            datetime.datetime.now(datetime.timezone.utc), f.lat, f.lon,
            sog=round(f.sog, 1), cog=f.cog, accuracy_m=f.accuracy_m)
        return [frame("GN" + line[3:line.index("*")], "$") for line in lines]


class MockGPS(Device):
    """A GNSS module: one burst of sentences a second, moving or not.

    The source is anything with sentences(), and optionally step(dt) and
    speed_source(): RoverGNSS on the Pi, the phone or the bench position in
    the desktop demo.
    """

    def __init__(self, source, period_s=1.0):
        super().__init__()
        self.source = source
        self.period_s = period_s
        self._next = None

    @property
    def speed_source(self):
        describe = getattr(self.source, "speed_source", None)
        return describe() if describe is not None else None

    def resume(self, now):
        self._next = now

    def step(self, now):
        if self._next is None:
            self._next = now
        if now < self._next:
            return
        self._next = now + self.period_s
        advance = getattr(self.source, "step", None)
        if advance is not None:
            advance(self.period_s)
        self._out += self.source.sentences()


# --------------------------------------------------------------------- AIS --

class Transponder:
    """Our own Class B unit, run the way the B921 runs it.

    Type 18 on the Class B schedule and type 24 parts A and B every six
    minutes, all as !AIVDO so the map can tell us from everyone else by one
    character. With no fix the position goes out as the not-available
    sentinel, which is what a real unit does: it keeps announcing itself,
    without a position, rather than going quiet.
    """

    def __init__(self, config=None):
        c = config or OwnShipConfig()
        # A Vessel of transponder class B that is never stepped: its state
        # is whatever the fix last said.
        self._unit = Vessel(
            mmsi=c.mmsi, name=c.name, callsign=c.callsign,
            ship_type=c.ship_type, to_bow=c.to_bow, to_stern=c.to_stern,
            to_port=c.to_port, to_starboard=c.to_starboard,
            transponder_class="B", channel=c.channel, vendor_id=c.vendor_id,
            unit_model=c.unit_model, serial=c.serial, nav_status=15,
            lat=None, lon=None, sog=None, cog=None, heading=None)
        self._msg_id = 0

    def due(self, now, fix=None):
        """!AIVDO sentences the unit has sent by now."""
        u = self._unit
        if fix is None:
            u.lat = u.lon = u.sog = u.cog = u.heading = None
            u.pos_accuracy = 0
        else:
            u.lat, u.lon, u.sog, u.cog = fix.lat, fix.lon, fix.sog, fix.cog
            u.heading = (None if fix.heading is None
                         else int(round(fix.heading)) % 360)
            # One bit of accuracy: 1 means within 10 m, and nothing about how.
            u.pos_accuracy = int(fix.accuracy_m is not None
                                 and fix.accuracy_m <= 10.0)
        if now >= u.next_static_at:
            self._msg_id = (self._msg_id + 1) % 10
        return [line for _kind, line in u.due(now, self._msg_id, "AIVDO")]


class MockAIS(Device):
    """An AIS transceiver: the traffic it hears, and our own reports.

    where() says where we are, or None without a fix. The scene is kept
    centred there, and the transponder reports it.
    """

    def __init__(self, scene, where, transponder=None):
        super().__init__()
        self.scene = scene
        self.where = where
        self.transponder = transponder

    def resume(self, now):
        """Carry on after a pause without the traffic leaping ahead by it."""
        self.scene.skip_to(now)

    def step(self, now):
        fix = self.where()
        if fix is not None:
            self.scene.set_ownship(fix.lat, fix.lon, fix.sog, fix.cog)
        self._out += self.scene.tick(now)
        if self.transponder is not None:
            self._out += self.transponder.due(now, fix)


# ------------------------------------------------------------------- ESP32 --

# ROS_Driver/json_cmd.h in waveshareteam/ugv_base_ros - the firmware the
# "ROS Driver for Robots" board ships with. Only what a rover bridge needs.
CMD_EMERGENCY_STOP = 0              # {"T":0}
CMD_SPEED_CTRL = 1                  # {"T":1,"L":0.5,"R":0.5}   m/s per side
CMD_ROS_CTRL = 13                   # {"T":13,"X":0.1,"Z":0.3}  m/s, rad/s
CMD_GET_IMU_DATA = 126              # {"T":126}
CMD_BASE_FEEDBACK = 130             # {"T":130}
CMD_BASE_FEEDBACK_FLOW = 131        # {"T":131,"cmd":1}   stream on (default)
CMD_HEART_BEAT_SET = 136            # {"T":136,"cmd":3000}
CMD_FEEDBACK_FLOW_INTERVAL = 142    # {"T":142,"cmd":0}   extra delay, ms
CMD_UART_ECHO_MODE = 143            # {"T":143,"cmd":0}
CMD_RESET_EMERGENCY = 999           # {"T":999}
FEEDBACK_BASE_INFO = 1001
FEEDBACK_IMU_DATA = 1002

# ugv_config.h: with no motion command for this long, the wheels stop.
HEART_BEAT_MS = 3000

# Not from the firmware, whose loop runs as fast as it can. Ten a second
# keeps a terminal watching the port readable.
FEEDBACK_PERIOD_S = 0.1

# A 3S pack, and how far it sags per m/s of wheel speed. Invented.
BATTERY_V = 12.0
SAG_V_PER_MPS = 1.0

# Earth's field around Lexington, roughly: horizontal toward north, and
# down. Enough for a heading to come out of mx and my.
FIELD_H_UT = 20.0
FIELD_DOWN_UT = 45.0
GRAVITY = 9.81


class MockESP32(Device):
    """The Waveshare driver board: JSON lines in, JSON lines out.

    Drive commands set the wheel speeds, the heartbeat stops the wheels
    when commands stop coming, and a T:1001 goes out ten times a second
    unless turned off.

    UNITS ARE A GUESS for the IMU fields. The firmware sends the ICM20948
    readings without saying their scale, so these are SI - deg/s, m/s^2,
    microtesla - with x forward, y left and z up, and heading =
    atan2(my, mx). Read a few lines off the real board and change them to
    match. odl and odr are centimetres, as the firmware's odl_cm says.
    """

    def __init__(self, rover):
        super().__init__()
        self.rover = rover
        self.stream = True
        self.echo = False
        self.emergency = False
        self.heartbeat_ms = HEART_BEAT_MS
        self.extra_ms = 0
        self.commands = 0
        self._motion_at = None
        self._next_feedback = None
        self._last = None
        self._last_speed = 0.0
        self._accel = 0.0

    # -- in --

    def write(self, line, now=None):
        now = time.time() if now is None else now
        try:
            cmd = json.loads(line)
        except ValueError:
            return                      # the firmware ignores what it cannot parse
        if not isinstance(cmd, dict):
            return
        self.commands += 1
        if self.echo:
            self._out.append(line.strip())
        kind = cmd.get("T")
        try:
            if kind == CMD_EMERGENCY_STOP:
                self.emergency = True
                self.rover.drive(0.0, 0.0)
            elif kind == CMD_RESET_EMERGENCY:
                self.emergency = False
            elif kind == CMD_SPEED_CTRL:
                self._drive(float(cmd["L"]), float(cmd["R"]), now)
            elif kind == CMD_ROS_CTRL:
                x, z = float(cmd["X"]), float(cmd["Z"])
                half = z * TRACK_WIDTH_M / 2.0
                self._drive(x - half, x + half, now)
            elif kind == CMD_BASE_FEEDBACK:
                self._out.append(self.base_info())
            elif kind == CMD_GET_IMU_DATA:
                self._out.append(self.imu_data())
            elif kind == CMD_BASE_FEEDBACK_FLOW:
                self.stream = bool(cmd["cmd"])
            elif kind == CMD_HEART_BEAT_SET:
                self.heartbeat_ms = int(cmd["cmd"])
            elif kind == CMD_FEEDBACK_FLOW_INTERVAL:
                self.extra_ms = max(0, int(cmd["cmd"]))
            elif kind == CMD_UART_ECHO_MODE:
                self.echo = bool(cmd["cmd"])
        except (KeyError, TypeError, ValueError):
            pass                        # a command missing its fields does nothing

    def _drive(self, left, right, now):
        if self.emergency:
            return                      # held stopped until T:999
        self.rover.drive(left, right)
        self._motion_at = now

    # -- its own clock --

    def step(self, now):
        if self._last is not None and now > self._last:
            self._accel = (self.rover.speed - self._last_speed) / (now - self._last)
        self._last, self._last_speed = now, self.rover.speed

        if (self._motion_at is not None and self.rover.cruise is None
                and now - self._motion_at > self.heartbeat_ms / 1000.0):
            self.rover.drive(0.0, 0.0)
            self._motion_at = None

        if self._next_feedback is None:
            self._next_feedback = now
        if self.stream and now >= self._next_feedback:
            self._next_feedback = now + FEEDBACK_PERIOD_S + self.extra_ms / 1000.0
            self._out.append(self.base_info())

    # -- out --

    def _imu(self):
        r = self.rover
        h = math.radians(r.heading)
        return {
            "gx": 0.0, "gy": 0.0, "gz": round(math.degrees(r.yaw_rate), 2),
            "ax": round(self._accel, 3),
            "ay": round(r.speed * r.yaw_rate, 3),      # centripetal, to the left
            "az": GRAVITY,
            "mx": round(FIELD_H_UT * math.cos(h), 2),
            "my": round(FIELD_H_UT * math.sin(h), 2),
            "mz": -FIELD_DOWN_UT,
        }

    def base_info(self):
        """{"T":1001,...} in the field order json_cmd.h documents."""
        r = self.rover
        imu = self._imu()
        load = (abs(r.left) + abs(r.right)) / 2.0
        info = {"T": FEEDBACK_BASE_INFO, "L": round(r.left, 3),
                "R": round(r.right, 3)}
        for key in ("gx", "gy", "gz", "ax", "ay", "az", "mx", "my", "mz"):
            info[key] = imu[key]
        info["odl"] = round(r.odl * 100.0, 1)
        info["odr"] = round(r.odr * 100.0, 1)
        info["v"] = round(BATTERY_V - SAG_V_PER_MPS * load, 2)
        return json.dumps(info, separators=(",", ":"))

    def imu_data(self):
        info = {"T": FEEDBACK_IMU_DATA}
        info.update(self._imu())
        return json.dumps(info, separators=(",", ":"))


# ------------------------------------------------------------------ camera --

# The OV5647 on its M12 lens sees roughly 54 degrees across; half of that
# either side of the nose. The detector finds the capsule out to about ten
# metres on the ground tests (vision/capsule-range/real_tests).
CAMERA_HALF_FOV_DEG = 27.0
CAMERA_RANGE_M = 10.0
CAMERA_PERIOD_S = 0.2


class MockCamera(Device):
    """The vision subsystem, faked: one capsule at a fixed spot on the map.

    Says what vision/capsule-range/pi/capsule_live.py says, one JSON object
    per frame:

        {"timestamp", "frame_id",
         "detections": [{"object_class": "capsule", "distance_m",
                         "bearing_deg", "confidence"}]}

    bearing_deg is from the rover's nose, positive to the right, which is
    what a camera looking forward measures. An empty detections list means
    a frame with nothing in it. ASSUMED: the real vision code's bearing sign
    has not been confirmed; check it against a real capsule before relying
    on this.

    Vision sends its own messages to navigation and the GUI. This does the
    same, so nothing here passes through the CLDP program.
    """

    def __init__(self, rover, capsule, half_fov_deg=CAMERA_HALF_FOV_DEG,
                 range_m=CAMERA_RANGE_M, period_s=CAMERA_PERIOD_S):
        super().__init__()
        self.rover = rover
        self.capsule = capsule          # (lat, lon), or None for no capsule
        self.half_fov_deg = half_fov_deg
        self.range_m = range_m
        self.period_s = period_s
        self.frame_id = 0
        self._next = None

    def sight(self):
        """(distance m, bearing from the nose deg), or None if out of view."""
        if self.capsule is None:
            return None
        lat, lon = self.capsule
        r = self.rover
        north = (lat - r.lat) * M_PER_DEG_LAT
        east = ((lon - r.lon) * M_PER_DEG_LAT
                * math.cos(math.radians(r.lat)))
        distance = math.hypot(north, east)
        if distance > self.range_m:
            return None
        true_bearing = math.degrees(math.atan2(east, north))
        relative = (true_bearing - r.heading + 180.0) % 360.0 - 180.0
        if abs(relative) > self.half_fov_deg:
            return None
        return distance, relative

    def frame(self, now):
        """One frame's message."""
        self.frame_id += 1
        detections = []
        seen = self.sight()
        if seen is not None:
            distance, bearing = seen
            # A nearer capsule fills more of the frame and scores higher.
            confidence = max(0.4, 0.95 - 0.04 * distance)
            detections.append({"object_class": "capsule",
                               "distance_m": round(distance, 2),
                               "bearing_deg": round(bearing, 2),
                               "confidence": round(confidence, 4)})
        return {"timestamp": now, "frame_id": self.frame_id,
                "detections": detections}

    def step(self, now):
        if self._next is None:
            self._next = now
        if now < self._next:
            return
        self._next = now + self.period_s
        self._out.append(json.dumps(self.frame(now), separators=(",", ":")))


def offset_m(lat, lon, bearing_deg, metres):
    """The point so many metres away along a true bearing. Flat earth, which
    is exact enough over the few metres a camera sees."""
    north = metres * math.cos(math.radians(bearing_deg))
    east = metres * math.sin(math.radians(bearing_deg))
    return (lat + north / M_PER_DEG_LAT,
            lon + east / (M_PER_DEG_LAT * math.cos(math.radians(lat))))
