#!/usr/bin/env python3
"""
The bus - one multiplexed NMEA 0183 stream over UDP.

Everything the subsystem says goes out here on one port, the way AIS and
GPS share one NMEA bus on a real vessel: !AIVDM traffic, !AIVDO own ship,
and the $GP / $HC sentences from the receiver. The map subsystem opens one
socket and sorts the families by their first few characters.

Port 10110 is the NMEA-over-UDP convention; OpenCPN and most chart software
listen there by default, so a demo needs no configuration on the other end.
Broadcast, so anything on the subnet hears it - a teammate's laptop, a phone
running a chart app - rather than one address that has to be typed in. Both
are configurable for when they have to be.

Broadcast does not cross Tailscale, and with no network up at all it does
not even reach the Pi itself. On the rover the stream goes to a list of
addresses instead: 127.0.0.1 for navigation on the same Pi, and the HMI
laptop's Tailscale address. A name is looked up again every RESOLVE_S, so a
laptop that joins late is found, and one that is gone costs one failed
lookup rather than one per sentence.

Watch it from a shell:   nc -lu 10110
or, where there is no netcat:   python -m CLDP.nmea.bus
"""

import socket
import sys
import time

DEFAULT_HOST = "255.255.255.255"
DEFAULT_PORT = 10110
RESOLVE_S = 30.0


class Bus:
    """Send sentences to one or more addresses, and tell anyone who asks
    what went out."""

    def __init__(self, host=DEFAULT_HOST, port=DEFAULT_PORT, source_port=None):
        self.hosts = [host] if isinstance(host, str) else list(host)
        self.host = ",".join(self.hosts)
        self.port = port
        # HOST:PORT sends that copy to its own port, so a second listener
        # on one machine (the phone page beside navigation) can have one.
        self._dests = [self._split(h, port) for h in self.hosts]
        self._ips = {}               # host -> (address or None, looked up at)
        self.sent = 0
        self.errors = 0
        self.last_error = None
        self._taps = []
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Broadcast has to be asked for; a plain socket refuses to send it.
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        # A fixed source port lets a peer behind a stateful filter (a
        # Tailscale ACL that only lets it reach us) open the path first: it
        # sends to us at this port, and our stream back then matches that
        # flow. Not the bus port itself - navigation listens there on the
        # same Pi, and the two would fight over it.
        if source_port is not None:
            self._sock.bind(("", source_port))

    @staticmethod
    def _split(host, port):
        name, sep, tail = host.rpartition(":")
        if sep and name and tail.isdigit():
            return name, int(tail)
        return host, port

    @property
    def address(self):
        return ",".join("{}:{}".format(h, p) for h, p in self._dests)

    def tap(self, callback):
        """Also hand every sentence sent to callback - a log, a status pane."""
        self._taps.append(callback)

    def untap(self, callback):
        if callback in self._taps:
            self._taps.remove(callback)

    def _ip(self, host):
        """host as an address. A failed lookup is tried again after
        RESOLVE_S, a good one refreshed after ten times that."""
        ip, at = self._ips.get(host, (None, None))
        now = time.monotonic()
        stale = RESOLVE_S if ip is None else RESOLVE_S * 10
        if at is None or now - at > stale:
            try:
                ip = socket.gethostbyname(host)
            except OSError as exc:
                self.errors += 1
                self.last_error = exc
                ip = None
            self._ips[host] = (ip, now)
        return ip

    def send(self, sentences):
        """Put sentences on the wire, one datagram each, CRLF-terminated.

        NMEA ends every sentence with CR LF, and receivers that split on it
        will silently merge two sentences that share a datagram without one.
        A network hiccup is counted, not raised: the simulation must not die
        because Wi-Fi blinked.
        """
        for line in sentences:
            data = (line + "\r\n").encode("ascii")
            sent = False
            for host, port in self._dests:
                ip = self._ip(host)
                if ip is None:
                    continue
                try:
                    self._sock.sendto(data, (ip, port))
                    sent = True
                except OSError as exc:
                    self.errors += 1
                    self.last_error = exc
            self.sent += sent
            for callback in self._taps:
                callback(line)

    def close(self):
        self._sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.close()


def listen(port=DEFAULT_PORT, host="", timeout=None):
    """Yield sentences heard on a port - a netcat in Python.

    Binds every interface so that broadcast is heard as well as unicast.
    Each datagram may carry several lines; they are split and stripped so a
    consumer sees one sentence per iteration whichever way it was sent.

    The port is deliberately not marked reusable. Windows lets a second UDP
    socket bind a port another already holds and then hands each datagram to
    only one of them, so a forgotten listener - or this one, started while a
    chart plotter has the port - would silently swallow the stream. An
    honest "address already in use" is far easier to diagnose.
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((host, port))
    sock.settimeout(timeout)
    try:
        while True:
            data, _peer = sock.recvfrom(4096)
            for line in data.decode("ascii", "replace").splitlines():
                if line.strip():
                    yield line.strip()
    finally:
        sock.close()


def main(argv=None):
    """Print whatever arrives on the bus. Ctrl-C to stop."""
    argv = sys.argv[1:] if argv is None else argv
    port = int(argv[0]) if argv else DEFAULT_PORT
    print("listening on udp/{} ...".format(port), file=sys.stderr)
    try:
        for line in listen(port):
            print(line)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
