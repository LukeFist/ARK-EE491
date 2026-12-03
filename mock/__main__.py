#!/usr/bin/env python3
"""
MOCK ONLY - the rover's hardware, faked.

    GPS     :5001       the Holybro M9N         $GN sentences, 1 Hz
    AIS     :5002       the em-trak B921        !AIVDM traffic, our !AIVDO
    ESP32   :5003       the Waveshare board     JSON commands in, T:1001 out
    camera  -> :5005    the vision subsystem    capsule range and bearing, UDP

All of them share one rover. Drive commands to the ESP32 move it, the GPS
reports where it went, the AIS traffic stays centred on it, and the camera
reports the capsule whenever the rover is facing it from close enough.
Until something sends drive commands, --sog and --cog give the rover a
straight line to follow.

The capsule sits 5 m ahead of the rover's start unless told otherwise:
--capsule LAT,LON puts it anywhere, --capsule-ahead M at so many metres
along the start heading, and --no-capsule takes it away. The camera sends
to every --vision-to address, the way vision sends to navigation and the
GUI directly.

Run from the repository root, then point the main program at the ports:

    python3 -m mock [--sog 0.4 --cog 90] [--capsule 38.0457,-84.5025]
    python3 run_cldp.py --gps socket://127.0.0.1:5001 --ais socket://127.0.0.1:5002
    python3 -m mock.gui                       the operator's GUI, faked

On the rover, where the Pixhawk is the real GPS and CLDP makes our own
!AIVDO (--own-ais), only the AIS traffic is mock, and the phone can be
carried around as one more vessel (--count 0 makes it the only one):

    python3 -m mock --ais-only --no-transponder --phone-vessel \\
                    --lat 38.0457 --lon -84.5025 --radius 2
    python3 run_cldp.py --pixhawk PORT --own-ais --ais socket://127.0.0.1:5002 \\
                        --host 127.0.0.1 --host 127.0.0.1:10111

The phone page shows what the phone's vessel is sending and lets the phone
change it. Given a copy of CLDP's stream on --rover-port (the second --host
above), it also shows what the rover says about itself.

Watch or poke a port by hand:   nc 127.0.0.1 5003   then {"T":1,"L":0.2,"R":0.2}
"""

import argparse
import socket
import sys
import time

from CLDP.nav.readout import dmm
from mock.devices import (MPS_TO_KNOTS, MockAIS, MockCamera, MockESP32,
                          MockGPS, Rover, RoverGNSS, Transponder, offset_m)
from mock.ports import PortServer
from mock.sensors.phone_gps import DEFAULT_PORT as PHONE_PORT, FixSource
from mock.sim.phone_vessel import PhonePanel, PhoneVessel, RoverLink
from mock.sim.traffic import DEFAULT_POSITION, TrafficScene

# How often the loop runs. The ESP32 streams at ten a second, so twenty
# keeps its feedback on time without busy-waiting.
TICK_S = 0.05

# Where vision's own example sends (capsule_live.py --udp 127.0.0.1:5005).
VISION_TO = "127.0.0.1:5005"
CAPSULE_AHEAD_M = 5.0

# Where the phone page listens for a copy of CLDP's stream. Not 10110:
# navigation has that one on the rover, and a port has one listener.
ROVER_PORT = 10111


def _address(text):
    host, _, port = text.rpartition(":")
    if not host or not port.isdigit():
        raise argparse.ArgumentTypeError("expected HOST:PORT, got " + text)
    return host, int(port)


def _latlon(text):
    try:
        lat, lon = (float(x) for x in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError(
            "expected LAT,LON in decimal degrees, got " + text) from None
    return lat, lon


def arguments(argv=None):
    ap = argparse.ArgumentParser(
        prog="python3 -m mock",
        description="MOCK hardware for the ARK rover: a GPS, an AIS "
                    "transceiver and the ESP32 driver board on TCP ports, "
                    "and a camera that sees a capsule.")
    ap.add_argument("--lat", type=float, default=DEFAULT_POSITION[0],
                    help="rover start")
    ap.add_argument("--lon", type=float, default=DEFAULT_POSITION[1])
    ap.add_argument("--heading", type=float, default=0.0,
                    help="rover start heading, degrees true")
    ap.add_argument("--sog", type=float, default=0.0,
                    help="drive straight at this many knots until the ESP32 "
                         "gets a drive command")
    ap.add_argument("--cog", type=float, default=0.0,
                    help="...along this course, degrees true")
    ap.add_argument("--count", type=int, default=12,
                    help="simulated AIS targets")
    ap.add_argument("--radius", type=float, default=24.0,
                    help="traffic radius in nautical miles")
    ap.add_argument("--seed", type=int, default=None,
                    help="reproduce a traffic scenario")
    ap.add_argument("--bind", default="127.0.0.1",
                    help="address to serve on; 0.0.0.0 lets another machine "
                         "connect")
    ap.add_argument("--gps-port", type=int, default=5001)
    ap.add_argument("--ais-port", type=int, default=5002)
    ap.add_argument("--esp-port", type=int, default=5003)

    cam = ap.add_argument_group("camera: the capsule, and who hears about it")
    where = cam.add_mutually_exclusive_group()
    where.add_argument("--capsule", type=_latlon, metavar="LAT,LON",
                       help="put the capsule here, decimal degrees")
    where.add_argument("--capsule-ahead", type=float, metavar="M",
                       help="put it this many metres along the start heading "
                            "(default {:g})".format(CAPSULE_AHEAD_M))
    where.add_argument("--no-capsule", action="store_true",
                       help="no capsule: the camera only sends empty frames")
    cam.add_argument("--vision-to", type=_address, action="append",
                     metavar="HOST:PORT",
                     help="send camera messages here; repeat for each "
                          "listener (default {})".format(VISION_TO))
    cam.add_argument("--no-camera", action="store_true",
                     help="no camera messages at all")

    rover = ap.add_argument_group("on the rover: real GPS, mock traffic")
    rover.add_argument("--ais-only", action="store_true",
                       help="serve only the AIS port: no GPS, no ESP32 and "
                            "no camera, for when the real ones are there")
    rover.add_argument("--no-transponder", action="store_true",
                       help="no !AIVDO of our own: CLDP --own-ais makes it "
                            "from the real fix instead")
    rover.add_argument("--phone-vessel", action="store_true",
                       help="serve the phone page; once the phone reports, it "
                            "is a Class B vessel (PHONE) in the traffic")
    rover.add_argument("--phone-port", type=int, default=PHONE_PORT,
                       help="phone page port (default {})".format(PHONE_PORT))

    rover.add_argument("--rover-port", type=int, default=ROVER_PORT,
                       help="UDP port where a copy of CLDP's stream arrives "
                            "(run_cldp.py --host 127.0.0.1:{0}), so the phone "
                            "page can show the rover; 0 for none (default "
                            "{0})".format(ROVER_PORT))

    ap.add_argument("--interval", type=float, default=5.0,
                    help="seconds between status lines")
    ap.add_argument("--duration", type=float, default=None,
                    help="stop after this many seconds (default: run)")
    args = ap.parse_args(argv)
    if args.vision_to is None:
        args.vision_to = [_address(VISION_TO)]
    if args.ais_only:
        args.no_camera = True
    return args


def capsule_position(args):
    if args.no_capsule:
        return None
    if args.capsule is not None:
        return args.capsule
    ahead = CAPSULE_AHEAD_M if args.capsule_ahead is None else args.capsule_ahead
    return offset_m(args.lat, args.lon, args.heading, ahead)


def build(args):
    """The rover, its devices, a port for each, and the camera."""
    rover = Rover(args.lat, args.lon, args.heading)
    if args.sog:
        rover.set_cruise(args.sog, args.cog)
    gps = MockGPS(RoverGNSS(rover))
    ais = MockAIS(TrafficScene(args.count, args.radius, args.seed),
                  lambda: rover.fix(RoverGNSS.ACCURACY_M),
                  None if args.no_transponder else Transponder())
    servers = [PortServer(ais, args.ais_port, args.bind, "AIS  ")]
    if not args.ais_only:
        esp = MockESP32(rover)
        servers = [
            PortServer(gps, args.gps_port, args.bind, "GPS  "),
            servers[0],
            # The ESP32 ends its JSON lines with a bare newline, not CR LF.
            PortServer(esp, args.esp_port, args.bind, "ESP32", newline="\n"),
        ]
    camera = None if args.no_camera else MockCamera(rover, capsule_position(args))
    return rover, servers, camera


class VisionSender:
    """Camera messages as UDP datagrams, one copy per listener."""

    def __init__(self, destinations):
        self.destinations = list(destinations)
        self.sent = 0
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, lines):
        for line in lines:
            data = line.encode("ascii")
            for dest in self.destinations:
                try:
                    self._sock.sendto(data, dest)
                    self.sent += 1
                except OSError:
                    pass

    def close(self):
        self._sock.close()


STANDS_FOR = {"GPS": "Holybro M9N GNSS", "AIS": "em-trak B921 AIS transceiver",
              "ESP32": "Waveshare ESP32 driver board"}


def _device(servers, kind):
    return next((s.device for s in servers if isinstance(s.device, kind)),
                None)


def status(rover, servers, esp, camera=None, phone_vessel=None):
    line = "rover {} {}  {:5.2f} m/s ({:.1f} kn)  hdg {:03.0f}{}".format(
        dmm(rover.lat, True), dmm(rover.lon, False), rover.speed,
        abs(rover.speed) * MPS_TO_KNOTS, rover.heading,
        "  cruising" if rover.cruise is not None else "")
    ports = "   ".join("{} {} client{}".format(
        s.name.strip(), s.clients, "" if s.clients == 1 else "s")
        for s in servers)
    if esp is None:
        out = "{}\n  {}".format(line, ports)
    else:
        out = "{}\n  {}   {} ESP32 commands{}".format(
            line, ports, esp.commands,
            "   EMERGENCY STOP" if esp.emergency else "")
    if phone_vessel is not None:
        out += "\n  phone vessel at {:.6f}, {:.6f}".format(
            phone_vessel.lat, phone_vessel.lon)
    if camera is not None:
        seen = camera.sight()
        out += "\n  camera: " + (
            "no capsule" if camera.capsule is None else
            "capsule {:.1f} m, {:+.0f} deg from the nose".format(*seen)
            if seen is not None else "capsule out of view")
    return out


def main(argv=None):
    args = arguments(argv)
    try:
        sys.stdout.reconfigure(errors="replace")
    except AttributeError:
        pass
    try:
        rover, servers, camera = build(args)
    except OSError as exc:
        print("error: cannot open a port: {}. Is another copy of the mock "
              "still running?".format(exc), file=sys.stderr)
        return 2
    esp = _device(servers, MockESP32)
    ais = _device(servers, MockAIS)
    vision = VisionSender(args.vision_to) if camera is not None else None
    phone = phone_vessel = rover_link = None
    in_traffic = False
    if args.phone_vessel:
        phone = FixSource(args.phone_port)
        if args.rover_port:
            try:
                rover_link = RoverLink(args.rover_port).start()
            except OSError as exc:
                print("warning: UDP {} is taken ({}): the phone page will "
                      "not show the rover".format(args.rover_port, exc),
                      file=sys.stderr)
                rover_link = None
        # Made now, so the page can show and change it before the first fix.
        phone_vessel = PhoneVessel.following(phone)
        phone.panel = PhonePanel(phone_vessel, rover_link)
        try:
            phone.start()
        except OSError as exc:
            print("error: cannot serve the phone page on port {}: {}".format(
                args.phone_port, exc), file=sys.stderr)
            for server in servers:
                server.close()
            if rover_link is not None:
                rover_link.stop()
            return 2

    print("MOCK HARDWARE - nothing here is real\n")
    for server in servers:
        print("  {}  {:<24}  stands in for the {}".format(
            server.name, server.url, STANDS_FOR[server.name.strip()]))
    if ais.transponder is None:
        print("  no !AIVDO from the mock: run CLDP with --own-ais")
    if phone is not None:
        print("  phone: open one of these on the phone, allow location:")
        for url in phone.urls():
            print("         " + url)
        if rover_link is not None:
            print("         it shows the rover once CLDP runs with "
                  "--host 127.0.0.1:{}".format(rover_link.port))
    if camera is not None:
        print("  camera -> {:<21}  stands in for vision".format(
            ", ".join("{}:{}".format(*d) for d in vision.destinations)))
        if camera.capsule is not None:
            print("  capsule at {:.6f}, {:.6f}".format(*camera.capsule))
    if args.ais_only:
        print("\nRun the main program against it:\n  python3 run_cldp.py "
              "--pixhawk PORT --own-ais --ais {}\n".format(servers[0].url))
    else:
        print("\nRun the main program against it:\n  python3 run_cldp.py "
              "--gps {} --ais {}\n".format(servers[0].url, servers[1].url))

    started = last = time.time()
    next_status = started
    try:
        while True:
            now = time.time()
            rover.step(now - last)
            last = now
            for server in servers:
                server.poll(now)
                server.device.step(now)
                server.send(server.device.drain())
            if camera is not None:
                camera.step(now)
                vision.send(camera.drain())
            if (phone is not None and not in_traffic
                    and phone.latest() is not None):
                # Not before its first fix: at 0, 0 it would be out of
                # range and dropped from the scene at once.
                in_traffic = True
                phone_vessel.step(0.0)
                ais.scene.add(phone_vessel)
                print("phone is reporting: vessel {} is in the traffic".format(
                    phone_vessel.mmsi), flush=True)
            if in_traffic and phone_vessel not in ais.scene.contacts():
                # Simulated right out of range, and dropped like any ship
                # over the horizon. Put it back on the phone.
                phone_vessel.edit({"simulate": False})
                phone_vessel.step(0.0)
                ais.scene.add(phone_vessel)
            if now >= next_status:
                next_status += args.interval
                print(status(rover, servers, esp, camera,
                             phone_vessel if in_traffic else None),
                      flush=True)
            if args.duration is not None and now - started >= args.duration:
                break
            time.sleep(TICK_S)
    except KeyboardInterrupt:
        pass
    finally:
        for server in servers:
            server.close()
        if vision is not None:
            vision.close()
        if phone is not None:
            phone.stop()
        if rover_link is not None:
            rover_link.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
