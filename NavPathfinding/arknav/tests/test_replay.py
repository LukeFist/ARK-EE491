"""tools/replay_run.py: reading both recording kinds, the rebuilt track, the clock, the server."""

import json
import os
import sys
import threading
import urllib.request

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import replay_run as rr  # noqa: E402


def _state(phase=None, x=0.0, y=0.0, **kw):
    st = {"mode": "auto", "latched": False, "latch_reason": None, "x": x, "y": y,
          "mission": {"phase": phase}, "obstacles": {"action": None}, "ais": {"action": None}}
    st.update(kw)
    return st


def _lines(objs):
    return [json.dumps(o) for o in objs]


def rover_recording():
    """The rover's run_*.jsonl: state lines carry "t" and no track."""
    objs = [{"kind": "header", "wall": 100.0}]
    for i in range(10):
        objs.append({"kind": "state", "wall": 100.0 + i, "t": float(i),
                     "state": _state("transit" if i < 5 else "orbit", x=i * 0.5, y=0.0)})
    objs.append({"kind": "post", "wall": 103.2, "path": "/api/stop", "body": {}, "ok": True,
                 "code": 200, "rtt_s": 0.01, "error": None})
    objs.append({"kind": "post", "wall": 103.3, "path": "/api/heartbeat", "body": {}, "ok": True,
                 "code": 200, "rtt_s": 0.01, "error": None})
    return rr.Recording(_lines(objs))


def hmi_recording():
    """The laptop's hmi_*.jsonl: full replies with their track, a failed GET, a button press."""
    objs = [{"kind": "header", "wall": 50.0, "helm_url": "h", "video_url": "", "env": {}}]
    for i in range(4):
        objs.append({"kind": "state", "wall": 50.0 + i, "rtt_s": 0.02,
                     "state": _state("transit", x=i, track=[[9, 9]],
                                     latched=(i == 2), latch_reason=("stop" if i == 2 else None))})
    objs.append({"kind": "get", "wall": 51.5, "path": "/api/state", "ok": False, "code": None,
                 "rtt_s": 2.0, "error": "timeout"})
    objs.append({"kind": "ui", "wall": 51.9, "text": "Stop journey pressed"})
    return rr.Recording(_lines(objs) + ["not json", ""])


def test_reads_rover_recording():
    rec = rover_recording()
    assert len(rec.states) == 10 and rec.start == 100.0 and rec.length == 9.0
    assert rec.header["kind"] == "header"
    assert [p["path"] for p in rec.posts] == ["/api/stop", "/api/heartbeat"]


def test_reads_hmi_recording():
    rec = hmi_recording()
    assert len(rec.states) == 4 and rec.bad_lines == 1
    assert rec.uis[0]["text"] == "Stop journey pressed"
    # A recorded track is served untouched.
    assert rec.state_at_index(3)["track"] == [[9, 9]]


def test_track_rebuilt_from_x_y():
    rec = rover_recording()
    assert rec.state_at_index(0)["track"] == [[0.0, 0.0]]
    assert rec.state_at_index(3)["track"] == [[0.0, 0.0], [0.5, 0.0], [1.0, 0.0], [1.5, 0.0]]
    assert "track" not in rec.states[3]   # the recording itself is not changed


def test_track_small_moves_skipped_and_capped():
    objs = [{"kind": "state", "wall": float(i), "state": _state(x=i * 0.04)} for i in range(5)]
    rec = rr.Recording(_lines(objs))
    assert rec.state_at_index(4)["track"] == [[0.0, 0.0], [0.12, 0.0]]   # a point every 0.10 m, as helm.py
    objs = [{"kind": "state", "wall": float(i), "state": _state(x=float(i))} for i in range(700)]
    rec = rr.Recording(_lines(objs))
    tr = rec.state_at_index(699)["track"]
    assert len(tr) == rr.TRACK_POINTS and tr[-1] == [699.0, 0.0] and tr[0] == [100.0, 0.0]


def test_index_at_and_moments():
    rec = rover_recording()
    assert rec.index_at(99.0) == 0 and rec.index_at(104.5) == 4 and rec.index_at(500) == 9
    whats = [(round(w - rec.start, 1), what, d) for w, what, d in rec.moments()]
    assert (0.0, "phase", "transit") in whats and (5.0, "phase", "orbit") in whats
    assert (3.2, "POST /api/stop", "") in whats
    assert not any(w[1] == "POST /api/heartbeat" for w in whats)
    m = hmi_recording().moments()
    assert any(what == "latched" and d == "stop" for _, what, d in m)
    assert any(what == "resumed" for _, what, d in m)
    assert any(what == "button" for _, what, d in m)


class FakeTime:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def test_clock_speed_seek_pause_loop():
    ft = FakeTime()
    c = rr.Clock(10.0, start_at=2.0, speed=2.0, now=ft)
    assert c.position() == 2.0
    ft.t = 1.0
    assert c.position() == 4.0
    c.pause(True)
    ft.t = 5.0
    assert c.position() == 4.0
    c.pause(False)
    ft.t = 6.0
    assert c.position() == 6.0
    c.set_speed(1.0)
    ft.t = 7.0
    assert c.position() == 7.0
    ft.t = 100.0
    assert c.position() == 10.0          # held at the end
    c.seek(3.0)
    assert c.position() == 3.0
    c.seek(-5)
    assert c.position() == 0.0
    lc = rr.Clock(10.0, speed=1.0, loop=True, now=ft)
    ft.t += 12.5
    assert lc.position() == pytest.approx(2.5)


@pytest.fixture
def server():
    rec = rover_recording()
    ft = FakeTime()
    replay = rr.Replay(rec, rr.Clock(rec.length, now=ft), quiet=True)
    srv = rr.ThreadingHTTPServer(("127.0.0.1", 0), rr.make_handler(replay))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield "http://127.0.0.1:%d" % srv.server_address[1], ft
    srv.shutdown()
    srv.server_close()


def _get(url):
    with urllib.request.urlopen(url, timeout=3) as r:
        return json.loads(r.read())


def _post(url, body):
    req = urllib.request.Request(url, data=json.dumps(body).encode(), method="POST",
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=3) as r:
        return json.loads(r.read())


def test_server_state_follows_clock(server):
    url, ft = server
    st = _get(url + "/api/state")
    assert st["mission"]["phase"] == "transit" and st["track"] == [[0.0, 0.0]]
    ft.t = 6.0
    assert _get(url + "/api/state")["mission"]["phase"] == "orbit"
    info = _post(url + "/api/replay", {"seek": 1.0})
    assert info["ok"] and info["position_s"] == 1.0
    assert _get(url + "/api/state")["x"] == 0.5
    info = _get(url + "/api/replay")
    assert info["length_s"] == 9.0 and info["speed"] == 1.0 and ":" in info["clock"]
    assert _post(url + "/api/replay", {"pause": True})["paused"] is True
    assert _post(url + "/api/replay", {"speed": 4})["speed"] == 4.0


def test_server_posts_answer_ok(server):
    url, _ = server
    for path in ("/api/heartbeat", "/api/mission", "/api/stop", "/api/resume", "/api/helm",
                 "/api/override_off"):
        assert _post(url + path, {"event": "start"}) == {"ok": True}


def test_camera_follows_clock(tmp_path):
    jpgs = [b"\xff\xd8frame%d\xff\xd9" % i for i in range(3)]
    mj = tmp_path / "camera_x.mjpeg"
    off, rows = 0, []
    with open(mj, "wb") as fh:
        for i, j in enumerate(jpgs):
            fh.write(j)
            rows.append("%.3f %d %d" % (100.0 + i * 2, off, len(j)))
            off += len(j)
    (tmp_path / "camera_x.idx").write_text("\n".join(rows) + "\n")
    cam = rr.Camera(str(mj))
    assert cam.index_at(99.0) is None and cam.index_at(103.0) == 1 and cam.index_at(200) == 2
    with open(mj, "rb") as fh:
        assert cam.frame(fh, 1) == jpgs[1]
