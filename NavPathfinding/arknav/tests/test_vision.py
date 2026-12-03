import json
import socket
import time

import pytest

from arknav.helm import Helm, Station
from arknav.rover import DryLink, Rover
from arknav.vision import Detection, VisionLink, VisionParams, VisionSource, parse_message


class Inbox:
    """A link whose messages are whatever the test puts in."""
    def __init__(self):
        self.items = []

    def put(self, got, t_wall, dets, fid=1):
        self.items.append((got, t_wall, fid, dets))

    def pop(self):
        out, self.items = self.items, []
        return out


def cap(b, r, c=0.9, t=100.0):
    return Detection("capsule", b, r, c, t)


def source(**kw):
    # wall clock 100 s ahead of the helm's: a frame at wall 100.0 was taken at helm time 0
    return VisionSource(Inbox(), VisionParams(**kw), wall=lambda: 100.0 + clock[0],
                        mono=lambda: clock[0])


clock = [0.0]


@pytest.fixture(autouse=True)
def reset_clock():
    clock[0] = 0.0


def test_parse_l1_shape():
    t, fid, dets = parse_message(json.dumps({"timestamp": 5.0, "frame_id": 3, "detections": [
        {"class": "capsule", "bearing_rel_deg": -10, "range_m": 2.5, "confidence": 0.7}]}))
    assert (t, fid) == (5.0, 3)
    assert dets[0] == Detection("capsule", -10.0, 2.5, 0.7, 5.0)


def test_parse_old_capsule_live_shape():
    _, _, dets = parse_message(json.dumps({"timestamp": 5.0, "frame_id": 3, "detections": [
        {"object_class": "capsule", "distance_m": 2.5, "bearing_deg": 10, "confidence": 0.7}]}))
    assert dets[0].bearing_rel_deg == 10.0 and dets[0].range_m == 2.5


def test_parse_edge_box_keeps_bearing_without_range():
    _, _, dets = parse_message(json.dumps({"timestamp": 5.0, "detections": [
        {"class": "capsule", "bearing_rel_deg": 40, "range_m": None, "confidence": 0.7}]}))
    assert dets[0].range_m is None and dets[0].bearing_rel_deg == 40.0


def test_parse_rejects_non_l1():
    with pytest.raises(ValueError):
        parse_message(b'{"fps": 4}')
    with pytest.raises(ValueError):
        parse_message(b'{"detections": []}')     # no timestamp


def test_starboard_bearing_lands_to_starboard():
    v = source()
    v.link.put(0.0, 100.0, [cap(90.0, 2.0)])      # dead to starboard, heading north
    v.read(0.0, 0.0, 0.0, 0.0)
    _, s, _ = v.new[0]
    assert s.x == pytest.approx(2.0) and s.y == pytest.approx(0.0, abs=1e-9)


def test_dead_ahead_heading_east():
    v = source()
    v.link.put(0.0, 100.0, [cap(0.0, 3.0)])
    v.read(0.0, 1.0, 1.0, 90.0)
    _, s, _ = v.new[0]
    assert (s.x, s.y) == (pytest.approx(4.0), pytest.approx(1.0))
    assert s.bearing_true == pytest.approx(90.0)


def test_placed_with_pose_from_frame_time():
    v = source()
    for i in range(6):                            # turning 30 deg per 0.1 s
        clock[0] = i * 0.1
        v.read(clock[0], 0.0, 0.0, i * 30.0)
    clock[0] = 0.5
    v.link.put(0.5, 100.25, [cap(0.0, 2.0, t=100.25)])   # frame taken at helm time 0.25: heading 60
    v.read(0.5, 0.0, 0.0, 150.0)
    _, s, _ = v.new[0]
    assert s.bearing_true == pytest.approx(60.0)


def test_low_confidence_logged_not_tracked():
    v = source(min_confidence=0.5, track_min=1)
    v.link.put(0.0, 100.0, [cap(0.0, 2.0, c=0.3)])
    r = v.read(0.0, 0.0, 0.0, 0.0)
    assert len(v.new) == 1 and r.capsule.n == 0 and r.capsule.x is None


def test_track_is_median_and_needs_enough_agreeing_frames():
    v = source(track_min=3)
    for i, rng in enumerate([2.0, 2.1, 9.0, 2.05]):     # one wild range: it does not count toward the three
        clock[0] = i * 0.1
        v.link.put(clock[0], 100.0 + clock[0], [cap(0.0, rng, t=100.0 + clock[0])])
        r = v.read(clock[0], 0.0, 0.0, 0.0)
        if i < 3:
            assert r.capsule.x is None
    # the 9 m sighting is past the 7.8 m range fit: it counts as seen, not for the position
    assert r.capsule.y == pytest.approx(2.05) and r.capsule.n == 4 and not r.capsule.far


def test_far_sightings_place_a_far_track_until_a_near_one_arrives():
    v = source(track_min=3)
    for i, rng in enumerate([12.0, 12.4, 11.8, 12.2]):
        clock[0] = i * 0.1
        v.link.put(clock[0], 100.0 + clock[0], [cap(0.0, rng, t=100.0 + clock[0])])
        r = v.read(clock[0], 0.0, 0.0, 0.0)
    assert r.capsule.far and r.capsule.y == pytest.approx(12.1)
    clock[0] = 0.5
    v.link.put(clock[0], 100.0 + clock[0], [cap(0.0, 7.0, t=100.0 + clock[0])])
    r = v.read(clock[0], 0.0, 0.0, 0.0)
    assert not r.capsule.far and r.capsule.y == pytest.approx(7.0) and r.capsule.by == pytest.approx(7.0)


def test_persistence_scattered_false_hits_never_form_a_track():
    # like 4 Nov: 8 hits in 20 s at about 5 frames a second, spread out
    v = source()
    for i in range(100):
        clock[0] = i * 0.2
        dets = [cap(31.0, 1.45, t=100.0 + clock[0])] if i % 12 == 0 else []
        v.link.put(clock[0], 100.0 + clock[0], dets)
        assert v.read(clock[0], 0.0, 0.0, 0.0).capsule.x is None


def test_persistence_steady_capsule_forms_in_about_a_second_and_holds_through_gaps():
    v = source()
    formed = None
    for i in range(40):
        clock[0] = i * 0.2
        seen = i < 10 or i % 4 == 0               # steady for 2 s, then only every fourth frame
        v.link.put(clock[0], 100.0 + clock[0], [cap(0.0, 2.0, t=100.0 + clock[0])] if seen else [])
        r = v.read(clock[0], 0.0, 0.0, 0.0)
        if formed is None and r.capsule.x is not None:
            formed = clock[0]
        if formed is not None:
            assert r.capsule.x is not None        # hysteresis: gaps do not drop it
    assert formed == pytest.approx(1.0)           # the sixth frame


def test_persistence_needs_the_sightings_to_agree():
    v = source()
    for i in range(10):                           # a box jumping about the room every frame
        clock[0] = i * 0.2
        v.link.put(clock[0], 100.0 + clock[0], [cap(-40.0 + 9.0 * i, 1.0 + 0.4 * i, t=100.0 + clock[0])])
        assert v.read(clock[0], 0.0, 0.0, 0.0).capsule.x is None


def test_agreement_is_judged_in_the_base_frame_not_the_gps():
    v = source()
    for i in range(8):                            # GPS pose jumps 1 m each frame, odometry still
        clock[0] = i * 0.2
        v.link.put(clock[0], 100.0 + clock[0], [cap(0.0, 2.0, t=100.0 + clock[0])])
        r = v.read(clock[0], (i % 2) * 1.0, 0.0, 0.0, base=(0.0, 0.0, 0.0))
    assert r.capsule.x is not None


def test_obstacles_go_to_obstacle_sightings_not_the_capsule_track():
    v = source()
    v.link.put(0.0, 100.0, [Detection("obstacle", 0.0, 2.0, 0.8, 100.0), Detection("obstacle", 0.0, 2.0, 0.2, 100.0)])
    r = v.read(0.0, 0.0, 0.0, 0.0, base=(5.0, 0.0, 90.0))
    assert r.capsule.n == 0 and len(v.obstacle_sightings) == 1     # the low confidence one is logged only
    s = v.obstacle_sightings[0]
    assert (s.bx, s.by) == (pytest.approx(7.0), pytest.approx(0.0))   # placed with the base pose


def test_status_never_alive_silent():
    v = source(silent_s=1.0)
    assert v.read(0.0, 0, 0, 0).status == "never"
    v.link.put(0.0, 100.0, [])                    # empty list still means alive
    assert v.read(0.0, 0, 0, 0).status == "alive"
    clock[0] = 1.5
    assert v.read(1.5, 0, 0, 0).status == "silent"


def test_capsule_dropped_after_lost_time():
    v = source(track_min=1, lost_s=5.0)
    v.link.put(0.0, 100.0, [cap(0.0, 2.0)])
    assert v.read(0.0, 0, 0, 0).capsule.x is not None
    clock[0] = 6.0
    assert v.read(6.0, 0, 0, 0).capsule.last_t is None


def test_snapshot_range_bearing_from_now():
    v = source(track_min=1)
    v.link.put(0.0, 100.0, [cap(0.0, 4.0)])
    v.read(0.0, 0.0, 0.0, 0.0)
    snap = v.snapshot(0.0, 0.0, 1.0, 90.0)        # moved 1 m north, now facing east
    assert snap["capsule"]["range_m"] == pytest.approx(3.0)
    assert snap["capsule"]["bearing_rel_deg"] == pytest.approx(-90.0)


def test_udp_end_to_end_through_station(tmp_path):
    link = VisionLink(port=0, host="127.0.0.1")
    port = link.sock.getsockname()[1]
    vision = VisionSource(link, VisionParams(track_min=1))
    log = tmp_path / "vision.csv"
    station = Station(Rover(DryLink()), Helm(), vision=vision, vision_log_path=str(log))
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    out.sendto(json.dumps({"timestamp": time.time(), "frame_id": 7, "detections": [
        {"class": "capsule", "bearing_rel_deg": 0.0, "range_m": 2.0, "confidence": 0.9}]}).encode(),
        ("127.0.0.1", port))
    out.sendto(b"not json", ("127.0.0.1", port))
    deadline = time.time() + 2.0
    while time.time() < deadline and (link.received < 1 or link.bad < 1):
        time.sleep(0.02)
    station.tick(time.monotonic(), 0.1)
    s = station.status()["vision"]
    assert s["status"] == "alive" and s["bad"] == 1 and s["frame_id"] == 7
    assert s["capsule"]["n"] == 1
    station.vlog_file.close()
    link.close()
    rows = log.read_text().splitlines()
    assert rows[0].startswith("t,frame_t_wall,frame_id") and ",7,capsule,0.9," in rows[1]


def test_baseline_summary():
    from arknav.vision_baseline import summarise
    msgs = [(10.1, 10.0, i, [cap(5.0, 3.0 + 0.1 * i, c=0.6 + 0.05 * i, t=10.0)]) for i in range(5)]
    msgs.append((10.1, 10.0, 9, []))
    s = summarise(msgs, 2.0, true_range=3.0, true_bearing=0.0)
    assert s["frames"] == 6 and s["frames_with_capsule"] == 5
    assert s["conf_median"] == pytest.approx(0.7) and s["range_median"] == pytest.approx(3.2)
    assert s["range_err_pct"] == pytest.approx(100 * 0.2 / 3) and s["bearing_err_deg"] == pytest.approx(5.0)
    assert s["latency_median_s"] == pytest.approx(0.1)
