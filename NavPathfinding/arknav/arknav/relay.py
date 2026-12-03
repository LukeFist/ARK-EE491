"""L10: NMEA from the ESP32 to CLDP, plus our heading as $HCHDT.

The helm owns the board's serial port, so every NMEA line it reads there
(GPS $GN..., AIS !AIVDM and !AIVDO) is passed to CLDP unchanged, and ten
times a second the helm adds a $HCHDT with its heading in degrees true.
Agreed with Luke on 22 Oct 2026 (INTERFACES.md Q4 and Q5):

    NAV listens on TCP 10111, all interfaces, any number of clients.
    CLDP connects with  python3 run_cldp.py --nmea socket://<nav host>:10111
    Each line goes out as received, ending in \\r\\n.

CLDP's SerialNMEA reconnects every 2 s, so either side can start first.
A client that stops reading is dropped rather than allowed to stall the
helm loop.
"""

import selectors
import socket
import threading

PORT = 10111
HDT_EVERY_S = 0.1        # $HCHDT rate, 10 Hz
MAX_PENDING = 64 * 1024  # bytes queued for one client before it is dropped


def checksum(body):
    c = 0
    for ch in body.encode("ascii"):
        c ^= ch
    return f"{c:02X}"


def hdt(heading_true_deg):
    """$HCHDT for a heading in degrees true. HC as in CLDP's own phone source."""
    body = f"HCHDT,{heading_true_deg % 360.0:.1f},T"
    return f"${body}*{checksum(body)}"


def is_nmea(line):
    """A line off the board that CLDP should see. The board's own replies are
    JSON objects; anything else carrying a $ or ! is passed on, junk and all,
    because CLDP finds the sentence in it itself."""
    return not line.startswith("{") and ("$" in line or "!" in line)


class NmeaRelay:
    """A TCP server that writes every line it is given to every connected client."""

    def __init__(self, port=PORT, host="0.0.0.0"):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host, port))
        self.sock.listen()
        self.port = self.sock.getsockname()[1]
        self.name = f"tcp {host}:{self.port}"
        self.lock = threading.Lock()
        self.clients = {}        # socket -> bytes still to send
        self.sent = 0            # lines handed to send()
        self.hdt_sent = 0
        self.running = True
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while self.running:
            try:
                conn, _ = self.sock.accept()
            except OSError:
                return
            conn.setblocking(False)
            with self.lock:
                self.clients[conn] = b""

    def send(self, line):
        data = (line + "\r\n").encode("ascii", "replace")
        with self.lock:
            self.sent += 1
            for conn in list(self.clients):
                pending = self.clients[conn] + data
                try:
                    n = conn.send(pending)
                except BlockingIOError:
                    n = 0
                except OSError:
                    self._drop(conn)
                    continue
                pending = pending[n:]
                if len(pending) > MAX_PENDING:
                    self._drop(conn)
                else:
                    self.clients[conn] = pending

    def send_hdt(self, heading_true_deg):
        self.hdt_sent += 1
        self.send(hdt(heading_true_deg))

    def _drop(self, conn):
        self.clients.pop(conn, None)
        conn.close()

    def client_count(self):
        with self.lock:
            # A client that hung up shows as readable with nothing to read.
            sel = selectors.DefaultSelector()
            for conn in self.clients:
                sel.register(conn, selectors.EVENT_READ)
            for key, _ in sel.select(0):
                try:
                    if not key.fileobj.recv(4096):
                        self._drop(key.fileobj)
                except BlockingIOError:
                    pass
                except OSError:
                    self._drop(key.fileobj)
            sel.close()
            return len(self.clients)

    def close(self):
        self.running = False
        self.sock.close()
        with self.lock:
            for conn in list(self.clients):
                self._drop(conn)
