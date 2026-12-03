#!/usr/bin/env python3
"""
A real NMEA device on a serial line - a GNSS receiver or an AIS transceiver.

Every piece of hardware this subsystem will meet speaks NMEA 0183 over a
serial port, and none of it needs anything said back:

    Holybro M9N puck      u-blox M9N GNSS, through a USB-UART adapter.
                          $GNRMC $GNGGA $GNVTG and friends, 1 Hz.
    em-trak B921          Class B AIS transceiver, over its USB port or
                          NMEA 0183 wiring. !AIVDM for traffic heard,
                          !AIVDO for what it transmits itself.

So one reader serves both. It runs in its own thread, because a serial
port hands over bytes when the device sends them rather than when the loop
asks, and it keeps every well-formed sentence until the loop drains them.
Nothing is ever written to the device. In particular the transceiver is
never configured from here: its MMSI and settings belong to the vendor's
tool, and the transmitter stays entirely under its own control.

Garbage is expected, not exceptional. A u-blox that has been set up by a
flight controller may be mixing UBX binary in with its NMEA, a baud rate
that is almost right produces noise, and a cable pulled mid-run raises.
Bad lines are counted and dropped, and a lost port is reopened every few
seconds, so the stream picks up again once the connector goes back in.

pyserial is imported only when a port is actually opened, so everything
else still runs on a machine without it.
"""

import collections
import threading
import time

from CLDP.nmea.sentence import is_valid

# Tried in this order. 38400 first because it is the u-blox default and the
# NMEA 0183-HS rate every AIS unit uses; 9600 is plain NMEA 0183; 115200
# and up are where a flight controller tends to leave a GNSS module.
BAUDS = (38400, 9600, 115200, 230400, 57600, 19200, 4800)

# Long enough to catch at least one burst from a receiver that talks once a
# second. A quiet AIS unit may say nothing for minutes, which is why the
# transceiver gets a fixed rate rather than detection.
DETECT_S = 2.0

# How long one read may block, which bounds how long stop() waits.
READ_TIMEOUT_S = 0.5

# How often to try the port again after it has gone away.
RECONNECT_S = 2.0

# Far more than one step's worth. If nothing drains for a long while, the
# oldest lines go rather than memory.
BUFFER_LINES = 2000


def pyserial_opener():
    """The real opener, or an ImportError that says what to install."""
    try:
        import serial
    except ImportError:
        raise ImportError(
            "reading a serial device needs pyserial: pip install pyserial, "
            "or on Raspberry Pi OS: sudo apt install python3-serial") from None

    def opener(port, baud, timeout):
        # serial_for_url takes a device path as well as loop:// and
        # socket:// URLs, which lets a test stand in for the hardware.
        return serial.serial_for_url(port, baud, timeout=timeout)
    return opener


def sentence(raw):
    """Bytes off the wire -> one valid sentence, or None.

    A line may start with binary junk that happened to end in a newline.
    '$' and '!' never appear inside a sentence body, so the last one in the
    line is where the sentence begins.
    """
    text = raw.decode("ascii", "replace").strip()
    start = max(text.rfind("$"), text.rfind("!"))
    if start < 0:
        return None
    line = text[start:]
    return line if is_valid(line) else None


def detect_baud(port, bauds=BAUDS, listen_s=None, opener=None):
    """The first baud rate at which the port says something valid, or None.

    A wrong rate produces bytes, but never a sentence whose checksum
    matches, so one good sentence settles it.
    """
    listen_s = DETECT_S if listen_s is None else listen_s
    opener = opener or pyserial_opener()
    for baud in bauds:
        device = opener(port, baud, 0.2)
        try:
            end = time.monotonic() + listen_s
            while time.monotonic() < end:
                if sentence(device.readline()):
                    return baud
        finally:
            device.close()
    return None


class SerialNMEA:
    """Read sentences from a serial device in the background; drain() them."""

    def __init__(self, port, baud=None, name="device", opener=None):
        self.port = port
        self.baud = baud             # None: detect it at start()
        self.name = name
        self.heard = 0
        self.bad = 0
        self.last_error = None
        self.connected = False
        self._opener = opener
        self._lines = collections.deque(maxlen=BUFFER_LINES)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    def start(self, wait=False):
        """Open the port and start reading. Raises if the port is not there.

        The first open is done here, not in the thread, so a wrong port
        name is an error at startup rather than a silent retry forever.
        With wait, a port that is not there yet is retried in the background
        instead: for a service that starts before its devices do. The baud
        rate must then be known, since detecting it needs the port.
        """
        opener = self._opener or pyserial_opener()
        if self.baud is None:
            self.baud = detect_baud(self.port, opener=opener)
            if self.baud is None:
                raise OSError(
                    "no NMEA heard on {} at any of {} baud. Check that TX "
                    "and RX are not swapped, and that the device is set to "
                    "output NMEA".format(
                        self.port, ", ".join(map(str, BAUDS))))
        try:
            device = opener(self.port, self.baud, READ_TIMEOUT_S)
            self.connected = True
        except OSError as exc:
            if not wait:
                raise
            self.last_error = exc
            device = None
        self._stop.clear()
        self._thread = threading.Thread(target=self._run,
                                        args=(opener, device), daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(READ_TIMEOUT_S * 4)
            self._thread = None

    def drain(self):
        """Every sentence heard since the last call, oldest first."""
        with self._lock:
            lines = list(self._lines)
            self._lines.clear()
        return lines

    @property
    def address(self):
        return "{} at {} baud".format(self.port, self.baud)

    def _run(self, opener, device):
        while not self._stop.is_set():
            if device is None:
                try:
                    device = opener(self.port, self.baud, READ_TIMEOUT_S)
                    self.connected = True
                except OSError as exc:
                    self.last_error = exc
                    self._stop.wait(RECONNECT_S)
                    continue
            try:
                raw = device.readline()
            except OSError as exc:
                # Unplugged, most likely. Let go of the port so it can be
                # reopened when the device comes back.
                self.last_error = exc
                self.connected = False
                device.close()
                device = None
                continue
            if raw:
                self._take(raw)
        if device is not None:
            device.close()
        self.connected = False

    def _take(self, raw):
        if not raw.strip():
            return                   # a bare line ending is not a fault
        line = sentence(raw)
        if line is None:
            self.bad += 1
            return
        with self._lock:
            self._lines.append(line)
        self.heard += 1
