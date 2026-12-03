#!/usr/bin/env python3
"""
MOCK ONLY - a mock device on a TCP port, the way a serial line presents it.

The main program opens its devices through pyserial, which takes
socket://host:port wherever it takes /dev/ttyUSB0. So a device served here
is read by exactly the code that will read the real one: the same reader,
the same line splitting, the same reconnect when the far end goes away.

Any number of clients may connect. Everything the device says goes to all
of them, and whatever any of them sends is handed to the device, so a
terminal can watch or poke a port while the main program is using it:

    nc 127.0.0.1 5003               then type {"T":130} and Enter

No threads: poll() and send() are called from one loop, and select()
says which sockets have something waiting.
"""

import os
import select
import socket

# How long a send may block on a client that is not reading before that
# client is dropped. A serial line would drop the bytes; this drops the line.
SEND_TIMEOUT_S = 0.5


class PortServer:
    """Serve one device on one TCP port."""

    def __init__(self, device, port, host="127.0.0.1", name="device",
                 newline="\r\n"):
        self.device = device
        self.name = name
        self.newline = newline
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        # Lets a restart take the port straight back on Linux. Not on
        # Windows, where the same flag lets a second process share the
        # port and quietly steal its connections.
        if os.name != "nt":
            self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind((host, port))
        self._listener.listen()
        self.host, self.port = self._listener.getsockname()[:2]
        self._clients = {}              # socket -> bytes not yet a whole line

    @property
    def url(self):
        """What to give the main program: --gps socket://host:port.

        127.0.0.1 rather than localhost: Windows tries IPv6 first for
        localhost, and a refused ::1 costs two seconds on every connect.
        """
        host = "127.0.0.1" if self.host == "0.0.0.0" else self.host
        return "socket://{}:{}".format(host, self.port)

    @property
    def clients(self):
        return len(self._clients)

    def poll(self, now=None):
        """Take new connections, and hand the device every line sent to it."""
        waiting = [self._listener] + list(self._clients)
        readable, _, _ = select.select(waiting, [], [], 0)
        for sock in readable:
            if sock is self._listener:
                client, _addr = self._listener.accept()
                client.settimeout(SEND_TIMEOUT_S)
                client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self._clients[client] = b""
                continue
            try:
                data = sock.recv(4096)
            except OSError:
                data = b""
            if not data:
                self._drop(sock)        # the far end hung up
                continue
            buffered = self._clients[sock] + data
            *lines, self._clients[sock] = buffered.split(b"\n")
            for raw in lines:
                line = raw.decode("ascii", "replace").strip()
                if line:
                    self.device.write(line, now)

    def send(self, lines):
        """Put lines on the wire to every client, each with its line ending."""
        if not lines or not self._clients:
            return
        data = "".join(line + self.newline for line in lines).encode("ascii")
        for sock in list(self._clients):
            try:
                sock.sendall(data)
            except OSError:
                self._drop(sock)

    def _drop(self, sock):
        self._clients.pop(sock, None)
        try:
            sock.close()
        except OSError:
            pass

    def close(self):
        for sock in list(self._clients):
            self._drop(sock)
        self._listener.close()
