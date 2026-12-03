#!/usr/bin/env python3
"""
Checks on running on the rover Pi: the stream reaches every destination
given, a device that is not there yet is waited for under --wait, and with
the Pixhawk as the heading, navigation's $HCHDT is dropped.

Run:  python -m pytest CLDP/tests/test_pi.py
"""

import socket
import time

import pytest

from CLDP import headless
from CLDP.nmea import gnss
from CLDP.nmea.bus import Bus
from CLDP.sensors.pixhawk import PixhawkNMEA
from CLDP.sensors.serial_nmea import SerialNMEA


def _listener():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(2)
    return sock


def test_bus_sends_to_every_host_given():
    """127.0.0.1 and localhost are one machine, so a listener there hears
    the same sentence twice: once per destination, one looked up by name."""
    a = _listener()
    with Bus(["127.0.0.1", "localhost"], a.getsockname()[1]) as bus:
        bus.send([gnss.hdt(91.0)])
        assert bus.sent == 1 and bus.errors == 0
    for _ in range(2):
        assert a.recvfrom(256)[0].startswith(b"$HCHDT,91.0,T")
    a.close()


def test_bus_skips_a_host_it_cannot_find():
    a = _listener()
    with Bus(["no-such-host.invalid", "127.0.0.1"], a.getsockname()[1]) as bus:
        bus.send([gnss.hdt(10.0)])
        bus.send([gnss.hdt(11.0)])
        assert bus.sent == 2 and bus.errors == 1     # looked up once, not twice
    assert a.recvfrom(256)[0].startswith(b"$HCHDT,10.0")
    a.close()


def test_bus_sends_from_a_fixed_source_port_when_asked():
    """The laptop opens the tailnet path by sending to this port first, so
    the stream has to come from it, not a random one each run."""
    a = _listener()
    probe = _listener()
    fixed = probe.getsockname()[1]
    probe.close()
    with Bus("127.0.0.1", a.getsockname()[1], source_port=fixed) as bus:
        bus.send([gnss.hdt(12.0)])
    _data, peer = a.recvfrom(256)
    assert peer[1] == fixed
    a.close()
    assert headless.arguments(["--pixhawk", "COM4"]).source_port is None
    assert headless.arguments(["--pixhawk", "COM4", "--source-port",
                               "10112"]).source_port == 10112


def test_host_is_repeatable_and_defaults_to_broadcast():
    assert headless.arguments(["--pixhawk", "COM4"]).host == ["255.255.255.255"]
    args = headless.arguments(["--pixhawk", "COM4", "--host", "127.0.0.1",
                               "--host", "hmi-laptop"])
    assert args.host == ["127.0.0.1", "hmi-laptop"]


def test_wait_needs_a_known_baud_for_a_serial_port():
    with pytest.raises(SystemExit):
        headless.arguments(["--gps", "/dev/ttyACM0", "--wait"])
    headless.arguments(["--gps", "/dev/ttyACM0", "--gps-baud", "9600", "--wait"])
    headless.arguments(["--nmea", "socket://127.0.0.1:10111", "--wait"])


def _missing(*_a):
    raise OSError("not there yet")


def test_without_wait_a_missing_device_is_an_error():
    with pytest.raises(OSError):
        SerialNMEA("x", 9600, opener=_missing).start()
    with pytest.raises(OSError):
        PixhawkNMEA("x", opener=_missing).start()


def test_with_wait_a_missing_device_is_retried_until_it_appears():
    class Device:
        def readline(self):
            time.sleep(0.01)
            return (gnss.hdt(42.0) + "\r\n").encode()

        def close(self):
            pass

    tries = []

    def late(*_a):
        tries.append(1)
        if len(tries) == 1:
            raise OSError("not there yet")
        return Device()

    feed = SerialNMEA("x", 9600, opener=late)
    import CLDP.sensors.serial_nmea as sn
    saved, sn.RECONNECT_S = sn.RECONNECT_S, 0.05
    try:
        feed.start(wait=True)                        # does not raise
        end = time.monotonic() + 2
        while feed.heard == 0 and time.monotonic() < end:
            time.sleep(0.02)
        assert len(tries) >= 2 and "not there" in str(feed.last_error)
        assert feed.connected and feed.drain()[0].startswith("$HCHDT,42.0")
    finally:
        feed.stop()
        sn.RECONNECT_S = saved


def test_pixhawk_waits_too():
    feed = PixhawkNMEA("x", opener=_missing).start(wait=True)
    try:
        assert not feed.connected and feed.last_error is not None
    finally:
        feed.stop()


class Relay:
    name = headless.RELAY_NAME
    heard = 3

    def drain(self):
        return [gnss.hdt(308.0), "$GPRMC,stand-in", "!AIVDM,stand-in"]


def test_with_the_pixhawk_heading_navigations_hdt_is_dropped():
    args = headless.arguments(["--pixhawk", "COM4",
                               "--nmea", "socket://127.0.0.1:10111"])
    assert headless.pixhawk_heading(args)
    relay = headless.WithoutHeading(Relay())
    assert relay.drain() == ["$GPRMC,stand-in", "!AIVDM,stand-in"]
    assert relay.heard == 3 and relay.name == headless.RELAY_NAME

    args = headless.arguments(["--pixhawk", "COM4", "--no-pixhawk-heading",
                               "--nmea", "socket://127.0.0.1:10111"])
    assert not headless.pixhawk_heading(args)
