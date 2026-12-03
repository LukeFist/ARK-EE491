"""19 Nov 2026 demo day: the heartbeat limit switched off, the Vision silence slack, and the full run recording.

Each test names what it guards against.
"""

import argparse
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

import pytest

from arknav import record
from arknav.helm import (HEARTBEAT_OFF_REPORT_S, Helm, Station, heartbeat_arg, seconds_arg, serve,
                         start_recording)
from arknav.rover import DryLink, Rover

ROOT = Path(__file__).resolve().parents[1]


def free_port(kind=socket.SOCK_STREAM):
    s = socket.socket(socket.AF_INET, kind)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def read_lines(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines()]


# Heartbeat limit off ---------------------------------------------------------------------------------------

def test_heartbeat_off_never_latches_a_stop_after_a_lost_link():
    h = Helm()
    h.heartbeat_s = None
    h.heartbeat(0.0)
    h.tick(0.1, 0.1)
    for i in range(1, 100):
        h.tick(10.0 * i, 0.1)
    assert h.latched is None
    hb = h.snapshot(1000.0)["heartbeat"]
    assert hb["limit"] == "off" and hb["timeout_s"] == HEARTBEAT_OFF_REPORT_S and hb["armed"]


def test_heartbeat_on_still_latches_and_reports_its_limit():
    h = Helm()
    h.heartbeat_s = 2.0
    h.heartbeat(0.0)
    h.tick(2.5, 0.1)
    assert h.latched == "heartbeat lost"
    assert h.snapshot(2.5)["heartbeat"]["limit"] == "on"
    assert h.snapshot(2.5)["heartbeat"]["timeout_s"] == 2.0


def test_state_with_heartbeat_off_is_strict_json():
    """The HMI reads /api/state with a strict parser: no Infinity anywhere."""
    st = Station(Rover(DryLink()))
    st.helm.heartbeat_s = None
    st.helm.heartbeat(0.0)
    json.dumps(st.status(5.0)["heartbeat"], allow_nan=False)


def test_heartbeat_and_seconds_arguments():
    assert heartbeat_arg("off") is None and heartbeat_arg("OFF") is None
    assert heartbeat_arg("2.0") == 2.0
    assert seconds_arg("3") == 3.0
    for bad in ("0", "-1", "nan", "inf", "soon"):
        with pytest.raises(argparse.ArgumentTypeError):
            heartbeat_arg(bad)


def test_help_shows_the_flags_the_launcher_looks_for():
    """demo_rover.sh passes --heartbeat-s off only when help shows SECONDS|off, and --vision-silent-s when shown."""
    out = subprocess.run([sys.executable, "-m", "arknav.helm", "--help"], cwd=ROOT, capture_output=True,
                         text=True, timeout=30).stdout
    assert "SECONDS|off" in out and "--vision-silent-s" in out and "--record" in out


# The recorder on its own -----------------------------------------------------------------------------------

def test_recorder_writes_header_and_lines_and_closes_flushed(tmp_path):
    p = tmp_path / "run.jsonl"
    rec = record.Recorder(p, {"kind": "header", "settings": {}})
    for i in range(50):
        rec.put({"kind": "state", "i": i})
    rec.put(json.dumps({"kind": "post", "path": "/api/heartbeat"}))
    rec.close()
    lines = read_lines(p)
    assert lines[0]["kind"] == "header" and len(lines) == 52 and lines[-1]["kind"] == "post"
    assert rec.snapshot()["lines"] == 52 and rec.dropped == 0


def test_recorder_that_cannot_open_its_file_is_off_and_never_raises(tmp_path):
    rec = record.Recorder(tmp_path / "no" / "such" / "dir" / "run.jsonl", {"kind": "header"})
    assert rec.on is False and "FileNotFoundError" in rec.error
    rec.put({"kind": "state"})
    rec.close()


def test_full_queue_drops_and_counts_and_never_blocks(tmp_path, monkeypatch):
    monkeypatch.setattr(record, "QUEUE_LINES", 3)
    rec = record.Recorder(tmp_path / "run.jsonl")
    gate = threading.Event()
    real_write = rec.f.write
    rec.f.write = lambda s: (gate.wait(5), real_write(s))[1]   # the writer is stuck on a slow disk
    t0 = time.monotonic()
    for i in range(100):
        rec.put({"i": i})
    assert time.monotonic() - t0 < 0.5
    assert rec.dropped >= 90
    gate.set()
    rec.close()


def test_twenty_failures_switch_the_recorder_off(tmp_path):
    rec = record.Recorder(tmp_path / "run.jsonl")
    for i in range(record.MAX_FAILURES):
        assert rec.on
        rec.fail(ValueError("x"))
    assert rec.on is False
    rec.close()


def test_a_write_error_switches_the_recorder_off(tmp_path):
    rec = record.Recorder(tmp_path / "run.jsonl")

    def full(s):
        raise OSError(28, "No space left on device")
    rec.f.write = full
    rec.put({"kind": "state"})
    for _ in range(50):
        if not rec.on:
            break
        time.sleep(0.02)
    assert rec.on is False and "No space" in rec.error
    rec.put({"kind": "state"})   # still never raises
    rec.close()


# The recorder in the Station -------------------------------------------------------------------------------

def test_every_tick_writes_the_state_without_the_track(tmp_path):
    st = Station(Rover(DryLink()))
    start_recording(st, tmp_path / "run.jsonl", {"imu": None})
    for i in range(1, 6):
        st.tick(i * 0.1, 0.1)
    snap = st.status(1.0)["recording"]
    assert snap["on"] and snap["error"] is None and snap["dropped"] == 0
    st.recorder.close()
    lines = read_lines(tmp_path / "run.jsonl")
    head = lines[0]
    assert head["kind"] == "header" and isinstance(head["argv"], list)
    for k in ("guidance", "progress", "colregs", "obstacles", "mission", "mission_presets", "capsule_memory",
              "heartbeat", "dodge_kind", "position_source", "imu", "approach"):
        assert k in head["settings"], k
    assert isinstance(head["settings"]["guidance"], dict) and "accept_radius_m" in head["settings"]["guidance"]
    states = [x for x in lines if x["kind"] == "state"]
    assert len(states) == 5 and [s["t"] for s in states] == pytest.approx([0.1, 0.2, 0.3, 0.4, 0.5])
    assert "track" not in states[0]["state"] and "heartbeat" in states[0]["state"] and states[0]["wall"] > 1e9


def test_a_failing_state_build_never_reaches_tick_failed(tmp_path, monkeypatch):
    """A recording fault must not latch a stop: the tick carries on and the fault is counted."""
    st = Station(Rover(DryLink()))
    start_recording(st, tmp_path / "run.jsonl")
    monkeypatch.setattr(st, "_status", lambda now: (_ for _ in ()).throw(RuntimeError("boom")))
    for i in range(1, 30):
        st.tick(i * 0.1, 0.1)
    assert st.helm.latched is None and st.errors == 0
    assert st.recorder.on is False and st.recorder.failures == record.MAX_FAILURES
    assert st.sent == 29
    st.recorder.close()


def test_a_header_setting_that_fails_is_written_as_text(tmp_path):
    st = Station(Rover(DryLink()))

    class Bad:
        def __repr__(self):
            return "Bad()"
    s = st.recording_settings({"odd": Bad()})
    assert s["odd"] == "Bad()"
    json.dumps(s)


def test_every_post_is_recorded_with_its_reply(tmp_path):
    st = Station(Rover(DryLink()))
    start_recording(st, tmp_path / "run.jsonl")
    port = free_port()
    server = serve(st, port, "127.0.0.1", page=False)
    th = threading.Thread(target=server.serve_forever, daemon=True)
    th.start()
    try:
        def post(path, body):
            req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=body.encode(),
                                         headers={"Content-Type": "application/json"})
            try:
                return urllib.request.urlopen(req, timeout=3).status
            except urllib.error.HTTPError as e:
                return e.code
        assert post("/api/heartbeat", "{}") == 200
        assert post("/api/helm", json.dumps({"thrust": 0.3, "steer": -0.1})) == 200
        assert post("/api/helm", "{}") == 400
        assert post("/api/stop", "{}") == 200
    finally:
        st.running = False
        server.shutdown()
        server.server_close()
    st.recorder.close()
    posts = [x for x in read_lines(tmp_path / "run.jsonl") if x["kind"] == "post"]
    assert [p["path"] for p in posts] == ["/api/heartbeat", "/api/helm", "/api/helm", "/api/stop"]
    assert posts[1]["body"] == {"thrust": 0.3, "steer": -0.1} and posts[1]["code"] == 200
    assert posts[2]["code"] == 400 and "error" in posts[2]["reply"]
    assert posts[0]["client"] == "127.0.0.1" and posts[0]["t"] > 0


# The whole helm process, as the launcher starts it ---------------------------------------------------------

def test_helm_process_records_and_takes_the_new_flags(tmp_path):
    port, vport = free_port(), free_port(socket.SOCK_DGRAM)
    env = dict(os.environ, PYTHONPATH=str(ROOT))
    proc = subprocess.Popen([sys.executable, "-u", "-m", "arknav.helm", "--link", "dry", "--api-only",
                             "--port", str(port), "--vision", str(vport), "--log", "--heartbeat-s", "off",
                             "--vision-silent-s", "3.0"], cwd=tmp_path, env=env, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True)
    try:
        first = proc.stdout.readline()
        assert "no heartbeat limit" in first and "silent after 3 s" in first and "record run_" in first
        state = None
        for _ in range(50):
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state", timeout=1) as r:
                    state = json.loads(r.read(), parse_constant=lambda c: pytest.fail("non JSON " + c))
                break
            except OSError:
                time.sleep(0.1)
        assert state["heartbeat"]["limit"] == "off"
        assert state["vision"] is not None
        time.sleep(1.0)
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=10)
    runs = list(tmp_path.glob("run_*.jsonl"))
    csvs = list(tmp_path.glob("helm_*.csv"))
    assert len(runs) == 1 and len(csvs) == 1 and runs[0].stem[4:] == csvs[0].stem[5:]
    lines = read_lines(runs[0])
    assert lines[0]["kind"] == "header" and "--heartbeat-s" in lines[0]["argv"]
    assert lines[0]["settings"]["vision"]["silent_s"] == 3.0
    assert lines[0]["settings"]["heartbeat"]["limit"] == "off"
    assert sum(1 for x in lines if x["kind"] == "state") >= 5
