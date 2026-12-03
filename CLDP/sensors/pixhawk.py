#!/usr/bin/env python3
"""
The Pixhawk as a GNSS and compass: MAVLink in, NMEA out.

The Holybro M9N plugs into the Pixhawk, and the Pixhawk (ArduPilot) reaches
the Pi over USB. ArduPilot talks MAVLink on that port, not NMEA, so this
feed reads four of its messages and says what they say as NMEA:

    GPS_RAW_INT           ->  $GPRMC $GPGGA $GPVTG   the M9N's own fix
                              $GPGST                 its error in metres
    GLOBAL_POSITION_INT   ->  $HCHDT                 the heading ArduPilot
                                                     makes from the compass
    ATTITUDE              ->  $TIROT                 rate of turn, from the gyro
    SYSTEM_TIME           ->  $GPZDA                 UTC date and time

GPS_RAW_INT.time_usec is time since the Pixhawk booted, not UTC, so the
fix is stamped with the UTC that SYSTEM_TIME last gave, carried forward on
our clock; until one arrives, with our clock alone.

Position comes from GPS_RAW_INT, which is the receiver's fix as the
receiver reported it, and not from ArduPilot's blended estimate. Without a
fix, ArduPilot still fills lat and lon with whatever it last had; those
are never passed on, and the sentences say there is no fix instead.

The heading is degrees true only once ArduPilot knows the local
declination, which it looks up from the first GPS fix (COMPASS_AUTODEC).
Before that it is magnetic, and the compass must be calibrated in Mission
Planner or QGroundControl before it is worth anything.

Every other message the Pixhawk sends is read past, and the latest of each
kept (latest()) for anything that wants to look, such as the demo's
Pixhawk tab. It sends these messages at the rates its SR0_* parameters set
(about 2 Hz each on a stock USB port), which is plenty for a 1 Hz GNSS but
slow for steering. With rate_hz, the one thing ever written to the Pixhawk
is a request (MAV_CMD_SET_MESSAGE_INTERVAL) for GLOBAL_POSITION_INT and
ATTITUDE, the heading and the turn rate, at that rate. It changes no
parameter and the Pixhawk forgets it at reboot, so it is sent again after
every reconnect. The feed looks like SerialNMEA to the loop: start(),
stop(), drain(), and the same counters.

pymavlink is imported only when a port is actually opened.
"""

import collections
import datetime
import threading
import time

from CLDP.nmea import gnss

# MAVLink's "not known" for each field this feed reads.
UNKNOWN_U16 = 65535
UNKNOWN_EPH = 9999

# GPS_FIX_TYPE: 0 no GPS, 1 no fix, 2 2D, 3 3D, 4 DGPS, 5 RTK float,
# 6 RTK fixed. A 2D fix is still a position; GGA quality says how good.
MIN_FIX = 2
GGA_QUALITY = {2: 1, 3: 1, 4: 2, 5: 5, 6: 4}

CMS_TO_KNOTS = 0.0194384
RAD_S_TO_DEG_MIN = 57.29578 * 60

BAUD = 115200                # USB CDC ignores it; a telemetry radio does not

# MAVLink ids for the rate request: the command, and the two messages that
# carry heading (GLOBAL_POSITION_INT) and turn rate (ATTITUDE).
MAV_CMD_SET_MESSAGE_INTERVAL = 511
MSG_ATTITUDE = 30
MSG_GLOBAL_POSITION_INT = 33
FAST_MESSAGES = (MSG_GLOBAL_POSITION_INT, MSG_ATTITUDE)
MAV_TYPE_GCS = 6             # a heartbeat from a ground station, not the autopilot
READ_TIMEOUT_S = 0.5
RECONNECT_S = 2.0
BUFFER_LINES = 2000


def _utc(seconds):
    return datetime.datetime.fromtimestamp(seconds, datetime.timezone.utc)


def gps_sentences(fix_type, lat_e7, lon_e7, alt_mm, eph, vel_cms, cog_cdeg,
                  satellites, utc=None, h_acc_mm=0, v_acc_mm=0):
    """One GPS_RAW_INT as RMC, GGA and VTG, and GST when it says its error.

    Unknown fields go out empty, never as zero. Below a 2D fix the
    position ArduPilot left in the message is not used at all.
    """
    when = _utc(time.time() if utc is None else utc)
    sats = None if satellites == 255 else satellites
    if fix_type < MIN_FIX:
        # Void, but still how many satellites it can see: indoors, the one
        # number that says whether moving to the window is helping.
        return [gnss.gprmc(when, None, None, valid=False),
                gnss.gpgga(when, None, None, quality=0, satellites=sats)]
    lat, lon = lat_e7 / 1e7, lon_e7 / 1e7
    sog = None if vel_cms == UNKNOWN_U16 else vel_cms * CMS_TO_KNOTS
    cog = None if cog_cdeg == UNKNOWN_U16 else cog_cdeg / 100.0
    hdop = None if eph in (UNKNOWN_EPH, UNKNOWN_U16) else eph / 100.0
    lines = [
        gnss.gprmc(when, lat, lon, sog, cog, valid=True),
        gnss.gpgga(when, lat, lon, quality=GGA_QUALITY.get(fix_type, 1),
                   satellites=sats, hdop_value=hdop, altitude=alt_mm / 1000.0),
        gnss.gpvtg(cog, sog),
    ]
    if h_acc_mm:                     # 0 is ArduPilot's "not known"
        lines.append(gnss.gpgst(when, h_acc_mm / 1000.0,
                                v_acc_mm / 1000.0 if v_acc_mm else None))
    return lines


def heading_sentence(hdg_cdeg):
    """GLOBAL_POSITION_INT.hdg as $HCHDT, or None when ArduPilot has none."""
    if hdg_cdeg == UNKNOWN_U16:
        return None
    return gnss.hdt((hdg_cdeg / 100.0) % 360.0)


def rot_sentence(yawspeed_rad_s):
    """ATTITUDE.yawspeed as $TIROT in degrees a minute."""
    return gnss.rot(yawspeed_rad_s * RAD_S_TO_DEG_MIN)


def zda_sentence(time_unix_usec):
    """SYSTEM_TIME as $GPZDA, or None while the Pixhawk has no UTC yet."""
    if not time_unix_usec:
        return None
    return gnss.gpzda(_utc(time_unix_usec / 1e6))


def pymavlink_opener():
    """The real opener, or an ImportError that says what to install."""
    try:
        from pymavlink import mavutil
    except ImportError as exc:
        raise ImportError("reading a Pixhawk needs pymavlink: "
                          "pip install pymavlink") from exc

    def opener(port, baud):
        return mavutil.mavlink_connection(port, baud=baud, autoreconnect=False)
    return opener


class PixhawkNMEA:
    """Read a Pixhawk in the background; drain() its fix and heading as NMEA."""

    def __init__(self, port, baud=BAUD, name="Pixhawk", heading=True,
                 opener=None, rate_hz=None):
        self.port = port
        self.baud = baud
        self.name = name
        self.heading = heading       # False leaves heading to another source
        self.rate_hz = rate_hz       # None leaves the Pixhawk's own rates
        self.rate_acks = []          # MAV_RESULT of each request; 0 = accepted
        self._rates_sent = False
        self.heard = 0               # sentences made
        self.bad = 0                 # messages that would not convert
        self.last_error = None
        self.connected = False
        self._opener = opener
        self._utc_offset = None      # SYSTEM_TIME's UTC minus our clock
        self._latest = {}            # message type -> its last message
        self.counts = collections.Counter()
        self._lines = collections.deque(maxlen=BUFFER_LINES)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    def start(self, wait=False):
        """Open the port and start reading. Raises if the port is not there,
        unless wait, which retries it in the background instead."""
        opener = self._opener or pymavlink_opener()
        try:
            link = opener(self.port, self.baud)
            self.connected = True
        except OSError as exc:
            if not wait:
                raise
            self.last_error = exc
            link = None
        self._stop.clear()
        self._thread = threading.Thread(target=self._run,
                                        args=(opener, link), daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(READ_TIMEOUT_S * 4)
            self._thread = None

    def drain(self):
        """Every sentence made since the last call, oldest first."""
        with self._lock:
            lines = list(self._lines)
            self._lines.clear()
        return lines

    def latest(self):
        """The last message of each type heard, as a copy."""
        with self._lock:
            return dict(self._latest)

    @property
    def address(self):
        return "{} (MAVLink) at {} baud".format(self.port, self.baud)

    def _run(self, opener, link):
        while not self._stop.is_set():
            if link is None:
                try:
                    link = opener(self.port, self.baud)
                    self.connected = True
                except Exception as exc:
                    self.last_error = exc
                    self._stop.wait(RECONNECT_S)
                    continue
            try:
                msg = link.recv_match(blocking=True, timeout=READ_TIMEOUT_S)
            except Exception as exc:     # unplugged, or pymavlink upset:
                # either way, let go of the port and open it again.
                self.last_error = exc
                self.connected = False
                try:
                    link.close()
                except Exception:
                    pass
                link = None
                self._rates_sent = False
                continue
            if msg is not None:
                self._maybe_request_rates(link, msg)
                self.take(msg)
        if link is not None:
            link.close()
        self.connected = False

    def _maybe_request_rates(self, link, msg):
        """Ask for heading and turn rate at rate_hz, once per connection.

        The request needs the autopilot's system and component id, which
        its first heartbeat gives. A ground station on the same link sends
        heartbeats too, and is not who to ask.
        """
        if (self.rate_hz is None or self._rates_sent
                or msg.get_type() != "HEARTBEAT"
                or getattr(msg, "type", None) == MAV_TYPE_GCS):
            return
        interval_us = int(1e6 / self.rate_hz)
        try:
            for msg_id in FAST_MESSAGES:
                link.mav.command_long_send(
                    msg.get_srcSystem(), msg.get_srcComponent(),
                    MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                    msg_id, interval_us, 0, 0, 0, 0, 0)
        except Exception as exc:     # the read loop will notice a dead port
            self.last_error = exc
            return
        self._rates_sent = True

    def take(self, msg, now=None):
        """Turn one MAVLink message into sentences, and keep them."""
        now = time.time() if now is None else now
        try:
            kind = msg.get_type()
            with self._lock:
                self._latest[kind] = msg
            self.counts[kind] += 1
            if kind == "GPS_RAW_INT":
                utc = (None if self._utc_offset is None
                       else now + self._utc_offset)
                lines = gps_sentences(msg.fix_type, msg.lat, msg.lon, msg.alt,
                                      msg.eph, msg.vel, msg.cog,
                                      msg.satellites_visible, utc,
                                      getattr(msg, "h_acc", 0),
                                      getattr(msg, "v_acc", 0))
            elif kind == "GLOBAL_POSITION_INT" and self.heading:
                line = heading_sentence(msg.hdg)
                lines = [] if line is None else [line]
            elif kind == "ATTITUDE":
                lines = [rot_sentence(msg.yawspeed)]
            elif kind == "COMMAND_ACK":
                if msg.command == MAV_CMD_SET_MESSAGE_INTERVAL:
                    self.rate_acks.append(msg.result)
                return
            elif kind == "SYSTEM_TIME":
                line = zda_sentence(msg.time_unix_usec)
                if line is None:
                    return
                self._utc_offset = msg.time_unix_usec / 1e6 - now
                lines = [line]
            else:
                return
        except (AttributeError, TypeError, ValueError, OverflowError):
            self.bad += 1
            return
        with self._lock:
            self._lines.extend(lines)
        self.heard += len(lines)
