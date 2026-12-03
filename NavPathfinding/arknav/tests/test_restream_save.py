"""deploy/restream.py --save: raw frames to disk, whether or not anyone watches."""
import importlib.util
import io
import json
import os
import shutil
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest
from PIL import Image

PATH = Path(__file__).resolve().parent.parent / "deploy" / "restream.py"
spec = importlib.util.spec_from_file_location("restream_under_test", PATH)
rs = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rs)


def make_jpeg(i, size=(320, 240)):
    img = Image.effect_noise(size, 40 + i).convert("RGB")
    buf = io.BytesIO()
    img.save(buf, "JPEG", quality=75)
    return buf.getvalue()


class Source(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    rate = 20.0

    def log_message(self, *a):
        pass

    def do_GET(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        i = 0
        try:
            while True:
                jpg = self.server.frames[i % len(self.server.frames)]
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                                 % len(jpg) + jpg + b"\r\n")
                self.wfile.flush()
                i += 1
                time.sleep(1.0 / self.rate)
        except OSError:
            pass


@pytest.fixture
def source():
    srv = ThreadingHTTPServer(("127.0.0.1", 0), Source)
    srv.daemon_threads = True
    srv.frames = [make_jpeg(i) for i in range(5)]
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield srv
    srv.shutdown()
    srv.server_close()


@pytest.fixture(autouse=True)
def clean_globals():
    rs.SAVER[0] = None
    rs.WATCHING.clear()
    yield
    if rs.SAVER[0] is not None:
        rs.SAVER[0].close()
    rs.SAVER[0] = None
    rs.WATCHING.clear()


def run_relay(source, saver, seconds):
    stop = threading.Event()
    rs.SAVER[0] = saver
    url = "http://127.0.0.1:%d/stream" % source.server_address[1]
    t = threading.Thread(target=rs.source_loop, args=(url, stop), daemon=True)
    t.start()
    time.sleep(seconds)
    stop.set()
    t.join(5)
    saver.close()


def files(d):
    mj = sorted(Path(d).glob("camera_*.mjpeg"))
    ix = sorted(Path(d).glob("camera_*.idx"))
    return mj, ix


def test_saves_with_nobody_watching_and_index_matches(source, tmp_path, monkeypatch):
    decoded = []
    monkeypatch.setattr(rs, "shrink", lambda *a: decoded.append(1))
    enc = threading.Thread(target=rs.encode_loop,
                           args=(type("A", (), {"fps": 5, "width": 480, "quality": 40})(),
                                 stop_ev := threading.Event()), daemon=True)
    enc.start()
    saver = rs.FrameSaver(str(tmp_path), 100.0)
    assert saver.start()
    run_relay(source, saver, 1.0)
    stop_ev.set()
    assert not rs.WATCHING.is_set()
    assert decoded == []                       # nothing decoded for nobody
    mj, ix = files(tmp_path)
    assert len(mj) == 1 and len(ix) == 1
    assert mj[0].stem == ix[0].stem
    data = mj[0].read_bytes()
    lines = ix[0].read_text().splitlines()
    assert len(lines) >= 5
    assert saver.frames == len(lines)
    pos = 0
    last_t = 0
    for ln in lines:
        t, off, ln_ = ln.split()
        off, ln_ = int(off), int(ln_)
        assert float(t) >= last_t
        last_t = float(t)
        assert off == pos
        pos += ln_
        piece = data[off:off + ln_]
        assert piece[:2] == b"\xff\xd8" and piece[-2:] == b"\xff\xd9"
        assert piece in source.frames          # byte for byte as sent
    assert pos == len(data) == saver.bytes
    h = saver.health()
    assert h["frames"] == saver.frames and h["stopped"] is False and h["file"] == str(mj[0])


def test_throttled_to_save_fps(source, tmp_path):
    saver = rs.FrameSaver(str(tmp_path), 5.0)
    assert saver.start()
    run_relay(source, saver, 2.0)
    n = saver.frames
    assert 7 <= n <= 12, n                     # about 5 a second for 2 s


def test_refuses_to_start_under_3gb(source, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(shutil, "disk_usage",
                        lambda p: shutil._ntuple_diskusage(100e9, 98e9, 2.0e9))
    saver = rs.FrameSaver(str(tmp_path), 5.0)
    assert saver.start() is False
    run_relay(source, saver, 0.5)
    assert saver.frames == 0
    assert files(tmp_path) == ([], [])
    assert "saving is off" in capsys.readouterr().out
    h = saver.health()
    assert h["file"] is None and h["error"]
    json.dumps(h)


def test_stops_under_1_5gb(source, tmp_path, monkeypatch, capsys):
    free = [10e9]
    monkeypatch.setattr(shutil, "disk_usage",
                        lambda p: shutil._ntuple_diskusage(100e9, 100e9 - free[0], free[0]))
    monkeypatch.setattr(rs, "SAVE_DISK_CHECK_S", 0.2)
    saver = rs.FrameSaver(str(tmp_path), 20.0)
    assert saver.start()
    stop = threading.Event()
    rs.SAVER[0] = saver
    url = "http://127.0.0.1:%d/stream" % source.server_address[1]
    threading.Thread(target=rs.source_loop, args=(url, stop), daemon=True).start()
    time.sleep(0.6)
    before = saver.frames
    assert before > 0 and not saver.stopped
    free[0] = 1.0e9
    time.sleep(0.8)
    after = saver.frames
    time.sleep(0.5)
    stop.set()
    assert saver.stopped and not saver.active
    assert saver.frames == after               # nothing written after the stop
    assert "saving stopped" in capsys.readouterr().out
    assert saver.health()["stopped"] is True


def test_unwritable_dir_leaves_relay_working(source, tmp_path, capsys):
    blocker = tmp_path / "file"
    blocker.write_text("x")
    saver = rs.FrameSaver(str(blocker / "sub"), 5.0)   # a directory cannot be made under a file
    assert saver.start() is False
    run_relay(source, saver, 0.6)
    assert rs.RAW.seq > 0 or rs.IN_METER.total_frames > 0   # the reader kept reading
    h = saver.health()
    assert h["file"] is None and h["error"]
    assert "saving is off" in capsys.readouterr().out


def test_write_error_switches_saving_off(source, tmp_path, capsys):
    saver = rs.FrameSaver(str(tmp_path), 50.0)
    assert saver.start()
    saver._mj.close()                          # the next write raises
    n0 = rs.IN_METER.total_frames
    run_relay(source, saver, 0.6)
    assert rs.IN_METER.total_frames > n0       # relay unaffected
    assert not saver.active and "write failed" in saver.error
    assert saver.health()["file"] is None


def test_offer_never_blocks_when_queue_full(tmp_path):
    saver = rs.FrameSaver(str(tmp_path), 0)    # 0 means no throttle
    saver.active = True                        # no writer thread: the queue fills
    t0 = time.monotonic()
    for _ in range(100):
        saver.offer(b"\xff\xd8x\xff\xd9")
    assert time.monotonic() - t0 < 0.5
    assert saver.q.qsize() == rs.SAVE_QUEUE_MAX
    assert saver.dropped == 100 - rs.SAVE_QUEUE_MAX


def test_health_json_with_and_without_save(source, tmp_path):
    a = type("A", (), dict(source="x", width=480, quality=40, fps=5, port=0,
                           client_timeout=3.0, sndbuf=32768))
    rs.Handler.args = a
    srv = ThreadingHTTPServer(("127.0.0.1", 0), rs.Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    url = "http://127.0.0.1:%d/health" % srv.server_address[1]
    try:
        assert json.load(urllib.request.urlopen(url))["save"] is None
        saver = rs.FrameSaver(str(tmp_path), 5.0)
        saver.start()
        rs.SAVER[0] = saver
        h = json.load(urllib.request.urlopen(url))["save"]
        assert set(h) >= {"file", "frames", "bytes", "free_gb", "stopped", "error"}
        assert h["file"].endswith(".mjpeg")
        saver.close()
    finally:
        srv.shutdown()
        srv.server_close()


def test_help_shows_save():
    import subprocess, sys
    out = subprocess.run([sys.executable, str(PATH), "--help"], capture_output=True, text=True).stdout
    assert "--save" in out and "--save-fps" in out
