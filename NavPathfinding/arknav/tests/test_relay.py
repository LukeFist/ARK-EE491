import json
import socket
import time

import pytest

from arknav.helm import HDT_STALE_S, Helm, Station
from arknav.relay import NmeaRelay, checksum, hdt, is_nmea
from arknav.rover import GyroOdometry, Rover

from tests.test_helm import post, start

RMC = "$GNRMC,123519,A,3802.316,N,08430.234,W,0.1,90.0,221026,,,A*6B"
AIS = "!AIVDM,1,1,,A,15M67FC000G?ufbE`FepT@3n00Sa,0*5C"
FEEDBACK = '{"T":1001,"L":0,"R":0,"gz":0,"odl":0,"odr":0,"v":1210}'


def xor(body):
    c = 0
    for b in body.encode():
        c ^= b
    return c


def test_hdt_sentence_and_checksum():
    s = hdt(87.04)
    assert s.startswith("$HCHDT,87.0,T*")
    assert int(s.split("*")[1], 16) == xor("HCHDT,87.0,T")
    assert checksum("HCHDT,87.0,T") == s[-2:]
    assert hdt(-10).startswith("$HCHDT,350.0,T*")
    assert hdt(360.0).startswith("$HCHDT,0.0,T*")


def test_only_nmea_lines_are_relayed():
    assert is_nmea(RMC) and is_nmea(AIS)
    assert is_nmea("\x00\xffjunk" + RMC)
    assert not is_nmea(FEEDBACK)
    assert not is_nmea("board ready")


class ScriptedLink:
    name = "scripted"

    def __init__(self, batches):
        self.batches = list(batches)

    def send(self, line):
        pass

    def read_lines(self):
        return self.batches.pop(0) if self.batches else []

    def close(self):
        pass


class RecordingRelay:
    def __init__(self):
        self.lines = []

    def send(self, line):
        self.lines.append(line)

    def send_hdt(self, deg):
        self.send(hdt(deg))


def test_station_relays_nmea_unchanged_then_adds_hdt():
    relay = RecordingRelay()
    st = Station(Rover(ScriptedLink([[FEEDBACK, RMC, AIS]])), Helm(start_true_deg=87.0), relay=relay)
    st.tick(0.0, 0.1)
    assert relay.lines[:2] == [RMC, AIS]
    assert relay.lines[2].startswith("$HCHDT,87.0,T*")
    st.tick(0.05, 0.05)                 # under 0.1 s since the last: no second heading
    assert len(relay.lines) == 3
    st.tick(0.1, 0.05)
    assert len(relay.lines) == 4


def test_no_hdt_once_the_measured_heading_goes_stale():
    calib = {"gz_bias": 0, "gz_per_deg": 1.0, "left_is_positive": True}
    sensor = GyroOdometry(calib)
    relay = RecordingRelay()
    st = Station(Rover(ScriptedLink([])), Helm(sensor=sensor), relay=relay)
    st.tick(0.0, 0.1)
    assert relay.lines == []            # never heard the board
    sensor.update(1.0, json.loads(FEEDBACK))
    st.tick(1.0, 0.1)
    assert len(relay.lines) == 1
    st.tick(1.0 + HDT_STALE_S + 0.1, 0.1)
    assert len(relay.lines) == 1


def test_reset_sets_the_true_heading():
    helm = Helm()
    helm.reset(0.0, 87.0)
    assert helm.snapshot(0.0)["heading_true"] == pytest.approx(87.0)
    helm.reset(1.0)                     # no heading given: keeps 87
    assert helm.snapshot(1.0)["heading_true"] == pytest.approx(87.0)


def test_reset_heading_over_the_api():
    st, server, base = start()
    try:
        r = post(base + "/api/reset", {"heading_true": 250}, {"X-Helm-Page": "1"})
        assert r["heading_true"] == pytest.approx(250.0)
        assert st.helm.snapshot(0.0)["heading_true"] == pytest.approx(250.0)
    finally:
        st.running = False
        server.shutdown()


def read_until(conn, count, timeout=2.0):
    conn.settimeout(timeout)
    data = b""
    end = time.monotonic() + timeout
    while data.count(b"\r\n") < count and time.monotonic() < end:
        chunk = conn.recv(4096)
        if not chunk:
            break
        data += chunk
    return data.decode().split("\r\n")[:count]


def wait_for_clients(relay, n):
    end = time.monotonic() + 2.0
    while relay.client_count() != n and time.monotonic() < end:
        time.sleep(0.01)
    assert relay.client_count() == n


def test_relay_sends_every_line_to_every_client():
    relay = NmeaRelay(port=0, host="127.0.0.1")
    a = socket.create_connection(("127.0.0.1", relay.port))
    b = socket.create_connection(("127.0.0.1", relay.port))
    try:
        wait_for_clients(relay, 2)
        relay.send(RMC)
        relay.send_hdt(12.0)
        assert read_until(a, 2) == [RMC, hdt(12.0)]
        assert read_until(b, 2) == [RMC, hdt(12.0)]
        a.close()
        wait_for_clients(relay, 1)      # a client hanging up does not stop the others
        relay.send(AIS)
        assert read_until(b, 1) == [AIS]
    finally:
        b.close()
        relay.close()
