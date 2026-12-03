#!/usr/bin/env python3
"""
The subsystem, run from a terminal: devices in, the NMEA stream out.

This is what runs on the Pi. It reads the GNSS module and the AIS
transceiver, puts everything they say on the network as one multiplexed
stream, and prints the nav picture on an interval so whoever is watching
can see that what is on the wire makes sense.

Every sentence comes from a device; nothing is simulated here. Until the
hardware is connected, the mock devices in mock/ stand in for it on TCP
ports, and the same serial reader reads them:

    hardware    --gps /dev/serial/by-id/...   --ais /dev/ttyACM0
    mock        --gps socket://127.0.0.1:5001 --ais socket://127.0.0.1:5002
                (start them first:  python3 -m mock)

Either device can be left out. GNSS alone gives own ship and no traffic.
AIS alone gives traffic, and own position only if the transceiver is set
to output its GNSS sentences.

On the rover the ESP32 port belongs to navigation (INTERFACES.md, L0 and
L10). Navigation relays the raw NMEA, plus its own $HCHDT heading, as one
stream, and --nmea reads that. CLDP reports what the sensors say; it decides
nothing and commands nothing.

Run:  python3 run_cldp.py --gps PORT [--ais PORT] [--host H]
      python3 run_cldp.py --nmea socket://NAV_HOST:PORT      (L10, the rover)
      python3 run_cldp.py --replay FILE

On the rover Pi (deploy/cldp.service runs this at boot):
      python3 run_cldp.py --pixhawk /dev/serial/by-id/usb-Holybro... \
          --nmea socket://127.0.0.1:10111 \
          --host 127.0.0.1 --host HMI_LAPTOP --wait
"""

import argparse
import sys
import time

from CLDP.nav.own_ais import OwnAIS
from CLDP.nav.ownship import OwnShip
from CLDP.nmea.bus import DEFAULT_HOST, DEFAULT_PORT, Bus
from CLDP.nmea.replay import Recorder, replay
from CLDP.runner import Runner
from CLDP.sensors.pixhawk import BAUD as PIXHAWK_BAUD, PixhawkNMEA
from CLDP.sensors.serial_nmea import SerialNMEA

# How long the main loop sleeps between steps when nothing arrives.
STEP_S = 0.2

# NMEA 0183-HS, the rate every AIS unit's data port runs at. Not detected:
# a transceiver with no traffic in range can be silent for minutes.
AIS_BAUD = 38400

# A pyserial URL (socket://host:port) is a TCP connection, where a baud rate
# means nothing and detecting one would only open the connection twice.
URL_BAUD = 38400


def arguments(argv=None):
    ap = argparse.ArgumentParser(
        prog="run_cldp.py",
        description="Read the GNSS module and AIS transceiver and put the "
                    "ARK CLDP stream on the network.")
    ap.add_argument("--gps", metavar="PORT",
                    help="GNSS receiver: a serial port such as /dev/ttyUSB0 "
                         "or COM5, or socket://host:port for the mock")
    ap.add_argument("--gps-baud", type=int, default=None,
                    help="GNSS baud rate (default: detect it)")
    ap.add_argument("--ais", metavar="PORT",
                    help="AIS transceiver: traffic heard and our own !AIVDO. "
                         "A serial port, or socket://host:port for the mock")
    ap.add_argument("--ais-baud", type=int, default=AIS_BAUD,
                    help="AIS baud rate (default {})".format(AIS_BAUD))
    ap.add_argument("--nmea", metavar="PORT",
                    help="L10: one stream carrying everything, as navigation "
                         "relays it off the ESP32 (GNSS, AIS and its $HCHDT "
                         "heading). Usually socket://host:port")
    ap.add_argument("--nmea-baud", type=int, default=None,
                    help="baud rate for --nmea when it is a serial line "
                         "(default: detect it)")
    ap.add_argument("--pixhawk", metavar="PORT",
                    help="GNSS fix and compass heading from a Pixhawk "
                         "(ArduPilot, MAVLink) with the M9N plugged into it, "
                         "e.g. /dev/ttyACM0 or COM4")
    ap.add_argument("--pixhawk-baud", type=int, default=PIXHAWK_BAUD,
                    help="Pixhawk baud rate (default {}; USB ignores "
                         "it)".format(PIXHAWK_BAUD))
    ap.add_argument("--pixhawk-rate", type=float, default=None, metavar="HZ",
                    help="ask the Pixhawk for heading and turn rate this "
                         "often, e.g. 10 (default: its own rate, about 2 Hz). "
                         "Changes no parameter; forgotten at reboot")
    ap.add_argument("--no-pixhawk-heading", action="store_true",
                    help="take only the fix from the Pixhawk, and leave "
                         "heading to navigation's $HCHDT on --nmea")
    ap.add_argument("--own-ais", action="store_true",
                    help="put our own !AIVDO (type 18 and 24) on the stream, "
                         "made from own ship, until a transceiver's own "
                         "!AIVDO is heard. Display only: never transmitted")
    ap.add_argument("--own-ais-every", type=float, default=None,
                    metavar="S",
                    help="with --own-ais, a position report every S seconds "
                         "instead of the Class B schedule (30 s moving, "
                         "3 min at rest)")
    ap.add_argument("--host", action="append", metavar="HOST",
                    help="where the stream goes; give it once per "
                         "destination, e.g. --host 127.0.0.1 --host "
                         "hmi-laptop; HOST:PORT for a copy on another "
                         "port (default: broadcast, {})".format(
                             DEFAULT_HOST))
    ap.add_argument("--wait", action="store_true",
                    help="keep retrying a device that is not there yet "
                         "instead of exiting: for running at boot")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="bus port")
    ap.add_argument("--source-port", type=int, default=None, metavar="PORT",
                    help="send from this fixed UDP port instead of a random "
                         "one, so a laptop the tailnet ACL won't let us "
                         "reach can open the path by sending to it first, "
                         "e.g. 10112. Not --port: navigation listens there")
    ap.add_argument("--interval", type=float, default=5.0,
                    help="seconds between readouts")
    ap.add_argument("--duration", type=float, default=None,
                    help="stop after this many seconds (default: run)")
    ap.add_argument("--record", metavar="FILE",
                    help="log every sentence sent, with its time, to FILE")
    ap.add_argument("--replay", metavar="FILE",
                    help="play FILE back onto the bus instead of reading "
                         "devices")
    ap.add_argument("--speed", type=float, default=1.0,
                    help="replay speed: 2 plays an hour in thirty minutes")
    args = ap.parse_args(argv)
    if args.pixhawk_rate is not None and (not args.pixhawk
                                          or not 0 < args.pixhawk_rate <= 50):
        ap.error("--pixhawk-rate needs --pixhawk and a rate from 0 to 50 Hz")
    if args.pixhawk and args.gps:
        ap.error("--pixhawk and --gps are both a position. Use the one the "
                 "M9N is plugged into")
    if not (args.gps or args.ais or args.nmea or args.pixhawk or args.replay):
        ap.error("nothing to read: give --gps and/or --ais, or --nmea for "
                 "navigation's relay. To run without the hardware, start "
                 "the mock devices first (python3 -m mock) and point these "
                 "at the ports it prints")
    if args.nmea and (args.gps or args.ais):
        ap.error("--nmea is the one stream navigation relays; it replaces "
                 "--gps and --ais")
    if args.gps and args.gps == args.ais:
        ap.error("--gps and --ais name the same port. If the AIS unit "
                 "sends its GNSS sentences, --ais alone is enough")
    if args.own_ais_every is not None and (not args.own_ais
                                           or args.own_ais_every <= 0):
        ap.error("--own-ais-every needs --own-ais and a time over 0")
    if args.wait and args.gps and args.gps_baud is None \
            and "://" not in args.gps:
        ap.error("--wait needs --gps-baud: detecting the baud rate needs "
                 "the port to be there")
    if args.wait and args.nmea and args.nmea_baud is None \
            and "://" not in args.nmea:
        ap.error("--wait needs --nmea-baud: detecting the baud rate needs "
                 "the port to be there")
    args.host = args.host or [DEFAULT_HOST]
    if args.gps and args.gps_baud is None and "://" in args.gps:
        args.gps_baud = URL_BAUD
    if args.nmea and args.nmea_baud is None and "://" in args.nmea:
        args.nmea_baud = URL_BAUD
    return args


def main(argv=None):
    args = arguments(argv)
    # The readout uses a degree sign. A terminal that cannot show one gets a
    # question mark rather than a crash halfway through an integration run.
    try:
        sys.stdout.reconfigure(errors="replace")
    except AttributeError:
        pass

    bus = Bus(args.host, args.port, args.source_port)
    if args.replay:
        return replay_main(args, bus)

    feeds = []
    try:
        if args.gps:
            if args.gps_baud is None:
                print("GNSS on {}: detecting baud rate ...".format(args.gps),
                      flush=True)
            feeds.append(SerialNMEA(args.gps, args.gps_baud,
                                    "GNSS").start(args.wait))
        if args.ais:
            feeds.append(SerialNMEA(args.ais, args.ais_baud,
                                    "AIS").start(args.wait))
        if args.nmea:
            relay = SerialNMEA(args.nmea, args.nmea_baud,
                               RELAY_NAME).start(args.wait)
            if pixhawk_heading(args):
                relay = WithoutHeading(relay)
            feeds.append(relay)
        if args.pixhawk:
            feeds.append(PixhawkNMEA(
                args.pixhawk, args.pixhawk_baud,
                heading=not args.no_pixhawk_heading,
                rate_hz=args.pixhawk_rate).start(args.wait))
    except (OSError, ImportError) as exc:
        for feed in feeds:
            feed.stop()
        bus.close()
        print("error:", exc, file=sys.stderr)
        return 2

    own_ais = OwnAIS(args.own_ais_every) if args.own_ais else None
    runner = Runner(bus, OwnShip(), feeds=feeds, own_ais=own_ais)

    recorder = None
    if args.record:
        recorder = Recorder(args.record)
        bus.tap(recorder)

    print("bus {}   Ctrl-C to stop".format(bus.address))
    for feed in feeds:
        print("{} on {}".format(feed.name, feed.address))
    if not args.ais and not args.nmea:
        print("no AIS transceiver: no traffic heard")
    if own_ais is not None:
        print("own AIS: !AIVDO made from own ship, display only, until a "
              "transceiver's own is heard")
    elif not args.ais and not args.nmea:
        print("no !AIVDO of our own: add --own-ais to make one from own ship")
    if pixhawk_heading(args) and args.nmea:
        print("heading from the Pixhawk compass; navigation's $HCHDT is "
              "dropped. Add --no-pixhawk-heading to use navigation's instead")
    if recorder is not None:
        print("recording to", recorder.path)
    print()

    started = time.time()
    next_readout = started
    watch = LinkWatch(feeds)
    try:
        while True:
            now = time.time()
            runner.step(now)
            for note in watch.check(now):
                print(note, flush=True)
            if now >= next_readout:
                next_readout += args.interval
                print(runner.readout(now))
                print(status_line(bus, now - started, feeds))
                print()
            if args.duration is not None and now - started >= args.duration:
                break
            time.sleep(STEP_S)
    except KeyboardInterrupt:
        pass
    finally:
        for feed in feeds:
            feed.stop()
        bus.close()
        if recorder is not None:
            recorder.close()
            print("recorded {} sentences to {}".format(recorder.count,
                                                       recorder.path))
    return 0


# The name navigation's relay feed goes by in the log and the status line.
RELAY_NAME = "NAV relay"


def pixhawk_heading(args):
    """Whether the Pixhawk's compass is the heading."""
    return bool(args.pixhawk) and not args.no_pixhawk_heading


class WithoutHeading:
    """A feed with its $--HDT taken out, so that the Pixhawk's compass is
    the only heading. Two sources would make it flip between them."""

    def __init__(self, feed):
        self._feed = feed

    def __getattr__(self, name):
        return getattr(self._feed, name)

    def drain(self):
        return [line for line in self._feed.drain() if line[3:6] != "HDT"]


def link_id(name):
    """The INTERFACES.md link a feed is: L10 for navigation's relay, else L0."""
    return "L10" if name == RELAY_NAME else "L0"


class LinkWatch:
    """Say so when a feed is first heard from, and when it goes quiet.

    INTERFACES.md section 6: a receiver logs "[Lx] from <sender>" on the
    first message and warns when a link goes quiet past three times its
    rate. GNSS talks at 1 Hz, so three seconds of silence is the warning.
    An AIS unit talks only when a vessel transmits, and a Class B one at
    rest does so every three minutes, so it gets a minute before the warning.
    """

    QUIET_S = 3.0
    QUIET_S_BY_NAME = {"AIS": 60.0}

    def __init__(self, feeds, quiet_s=QUIET_S):
        self.feeds = list(feeds)
        self.quiet_s = quiet_s
        self._count = {}
        self._last = {}
        self._warned = set()

    def check(self, now):
        """Lines to print for what changed since the last call."""
        notes = []
        for feed in self.feeds:
            name = feed.name
            tag = link_id(name)
            if feed.heard != self._count.get(name, 0):
                if name not in self._last:
                    notes.append("[{}] from {}".format(tag, feed.address))
                elif name in self._warned:
                    notes.append("[{}] {} is talking again".format(tag, name))
                self._count[name] = feed.heard
                self._last[name] = now
                self._warned.discard(name)
            elif (name in self._last and name not in self._warned
                  and now - self._last[name]
                  > self.QUIET_S_BY_NAME.get(name, self.quiet_s)):
                self._warned.add(name)
                notes.append("[{}] WARNING: {} quiet for {:.0f} s".format(
                    tag, name, now - self._last[name]))
        return notes


def replay_main(args, bus):
    """Play a recording back at its original timing, or faster.

    No devices and no own ship: the tape already has everything they said.
    """
    print("bus {}   replaying {} at {:g}x   Ctrl-C to stop\n".format(
        bus.address, args.replay, args.speed))
    started = time.time()
    next_status = started
    count = 0
    try:
        for _when, _line in replay(args.replay, bus, args.speed):
            count += 1
            now = time.time()
            if now >= next_status:
                next_status += args.interval
                print(status_line(bus, now - started))
    except KeyboardInterrupt:
        pass
    finally:
        bus.close()
    print("replayed {} sentences".format(count))
    return 0


def status_line(bus, elapsed, feeds=()):
    line = "bus {}   {} sentences in {:.0f} s".format(
        bus.address, bus.sent, elapsed)
    if bus.errors:
        line += "   {} send errors, last: {}".format(bus.errors, bus.last_error)
    for feed in feeds:
        # Garbled lines are worth seeing: a count that climbs with nothing
        # heard is a wrong baud rate or a u-blox talking binary.
        line += "\n{} {}: {} heard, {} garbled".format(
            feed.name, "connected" if feed.connected else "DISCONNECTED",
            feed.heard, feed.bad)
        if not feed.connected and feed.last_error:
            line += ", last error: {}".format(feed.last_error)
    return line


if __name__ == "__main__":
    sys.exit(main())
