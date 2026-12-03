import json
import math
import threading
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from arknav.rover import DryLink, GyroOdometry, HttpLink, Rover, SerialLink, TurnRateLoop, encode, open_link


def test_drive_is_a_t13_line():
    rover = Rover(DryLink())
    line = rover.drive(0.31234, -0.2)
    assert json.loads(line) == {"T": 13, "X": 0.312, "Z": -0.2}
    assert rover.link.sent == [line]


def test_setup_sets_rasprover_chassis():
    rover = Rover(DryLink())
    assert json.loads(rover.setup()) == {"T": 900, "main": 1, "module": 0}


def test_stop_sends_zero_speed():
    rover = Rover(DryLink())
    assert json.loads(rover.stop()) == {"T": 13, "X": 0.0, "Z": 0.0}


def test_open_link_picks_by_url():
    assert isinstance(open_link("dry"), DryLink)
    assert isinstance(open_link(None), DryLink)
    assert isinstance(open_link("http://192.168.4.1"), HttpLink)
    assert isinstance(open_link("loop://"), SerialLink)


def test_serial_link_round_trip():
    # loop:// echoes what is written, so the rover reads its own command back.
    rover = Rover(open_link("loop://"))
    rover.drive(0.2, 0.1)
    assert rover.poll() == ['{"T":13,"X":0.2,"Z":0.1}']


def test_serial_link_keeps_partial_lines():
    link = open_link("loop://")
    link.port.write(b'{"T":1001,"L":0.1')
    assert link.read_lines() == []
    link.port.write(b',"R":0.1}\n')
    assert link.read_lines() == ['{"T":1001,"L":0.1,"R":0.1}']


def test_poll_keeps_latest_feedback_and_skips_noise():
    rover = Rover(open_link("loop://"))
    rover.link.port.write(b'Device connected!\n{"T":1001,"L":0.1,"R":0.2,"v":11.9}\n{"T":1001,"L":0.3,"R":0.3,"v":11.8}\n')
    rover.poll(now=5.0)
    assert rover.feedback == {"T": 1001, "L": 0.3, "R": 0.3, "v": 11.8}
    assert rover.feedback_at == 5.0


class _Board(BaseHTTPRequestHandler):
    """Stands in for the ESP32 web server: GET /js?json=... answers with feedback."""
    received = []

    def log_message(self, *args):
        pass

    def do_GET(self):
        path, _, query = self.path.partition("?")
        assert path == "/js"
        cmd = urllib.parse.parse_qs(query)["json"][0]
        _Board.received.append(cmd)
        body = encode({"T": 1001, "L": 0.0, "R": 0.0, "v": 12.1}).encode()
        self.send_response(200)
        self.end_headers()
        self.wfile.write(body)


@pytest.fixture
def board():
    _Board.received = []
    server = ThreadingHTTPServer(("127.0.0.1", 0), _Board)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{server.server_address[1]}"
    server.shutdown()


def test_http_link_sends_json_and_reads_reply(board):
    rover = Rover(open_link(board))
    rover.drive(0.25, 0.5)
    assert _Board.received == ['{"T":13,"X":0.25,"Z":0.5}']
    rover.poll(now=1.0)
    assert rover.feedback["v"] == 12.1


def test_dead_link_records_error_without_raising():
    rover = Rover(HttpLink("http://127.0.0.1:9", timeout=0.2))
    rover.drive(0.1, 0.0)
    assert rover.last_error
    assert rover.last_sent == '{"T":13,"X":0.1,"Z":0.0}'


CALIB = {"gz_bias": 10.0, "gz_per_deg": 16.5, "left_is_positive": True}


def feed(odo, seconds, gz, odl_step=0, odr_step=0, hz=20):
    for i in range(round(seconds * hz) + 1):
        odo.update(i / hz, {"gz": gz, "odl": i * odl_step, "odr": i * odr_step})


def test_gyro_odometry_turns_left_on_positive_counts():
    odo = GyroOdometry(CALIB)
    feed(odo, 2.0, gz=10.0 + 16.5 * 45)       # 45 deg/s for 2 s
    assert math.degrees(odo.heading) == pytest.approx(90.0, abs=0.5)
    assert odo.r == pytest.approx(math.radians(45), rel=1e-6)


def test_gyro_odometry_flips_when_left_reads_negative():
    odo = GyroOdometry(dict(CALIB, left_is_positive=False))
    feed(odo, 1.0, gz=10.0 + 16.5 * 30)
    assert math.degrees(odo.heading) == pytest.approx(-30.0, abs=0.5)


def test_gyro_odometry_ignores_bias_and_drives_along_heading():
    odo = GyroOdometry(CALIB, heading=math.pi / 2)  # facing north
    feed(odo, 1.0, gz=10.0, odl_step=1, odr_step=1)  # 1 cm a sample on each side
    assert odo.heading == pytest.approx(math.pi / 2)
    assert odo.x == pytest.approx(0.0, abs=1e-9)
    assert odo.y == pytest.approx(0.20, abs=1e-6)


def test_turn_rate_loop_reaches_the_asked_rate_on_a_weak_rover():
    loop = TurnRateLoop(gain=0.45)
    r_real = 0.0
    for _ in range(100):                     # 10 s at 10 Hz
        z = loop.command(0.2, 0.5, r_real, 0.1)
        r_real = 0.35 * z                    # the rover is weaker than the gain says
    assert r_real == pytest.approx(0.5, rel=0.02)


def test_turn_rate_loop_sends_nothing_at_rest_and_forgets():
    loop = TurnRateLoop()
    loop.command(0.2, 0.5, 0.0, 1.0)
    assert loop.command(0.0, 0.0, 0.3, 0.1) == 0.0
    assert loop.integral == 0.0


def test_turn_rate_loop_holds_straight_against_a_pull():
    loop = TurnRateLoop()
    z = 0.0
    for _ in range(100):
        r_real = 0.45 * z - 0.1              # something drags it to the right
        z = loop.command(0.3, 0.0, r_real, 0.1)
    assert 0.45 * z - 0.1 == pytest.approx(0.0, abs=0.01)


def test_gyro_odometry_speed_survives_bursts():
    # The board's samples are read two at a time, microseconds apart (20 Oct, read 490 m/s).
    odo = GyroOdometry(CALIB)
    for i in range(40):                       # 20 Hz, 1 cm a sample: 0.2 m/s
        t = (i // 2) * 0.1 + (i % 2) * 1e-6
        odo.update(t, {"gz": 10.0, "odl": i, "odr": i})
    assert odo.v == pytest.approx(0.2, rel=0.15)


def test_attitude_odometry_heading_from_source_distance_from_wheels():
    from arknav.rover import AttitudeOdometry
    odo = AttitudeOdometry({"odo_scale": 0.5})
    assert odo.last_t is None
    odo.set_attitude(1.0, 90.0, 1.0, 0.0)                 # pointing east, degrees true
    odo.update(1.0, {"odl": 0, "odr": 0})
    odo.update(1.1, {"odl": 100, "odr": 100})             # 1 m by the encoders, scaled to 0.5 m
    assert abs(odo.x - 0.5) < 1e-9 and abs(odo.y) < 1e-9
    assert odo.last_t == 1.0                              # the older of heading and encoders


def test_attitude_odometry_turn_rate_sign_and_carry():
    from arknav.rover import AttitudeOdometry
    odo = AttitudeOdometry()
    odo.set_attitude(2.0, 0.0, 1.8, 600.0)                # 10 deg/s to starboard, sample 0.2 s old
    assert abs(odo.r + math.radians(10.0)) < 1e-9         # starboard is negative here (left positive)
    assert abs(math.degrees(odo.heading) - (90.0 - 2.0)) < 1e-6   # carried 2 deg to starboard
    odo.set_attitude(3.0, None, None, None)               # source lost: nothing changes, heading_t ages
    assert odo.heading_t == 1.8


def test_attitude_odometry_reset_keeps_heading():
    from arknav.rover import AttitudeOdometry
    odo = AttitudeOdometry()
    odo.set_attitude(1.0, 180.0, 1.0, None)
    odo.update(1.0, {"odl": 0, "odr": 0})
    odo.update(1.1, {"odl": 50, "odr": 50})
    odo.reset(0.0)
    assert odo.x == 0.0 and odo.y == 0.0
    assert abs(math.degrees(odo.heading) - (-90.0)) < 1e-6       # still south
