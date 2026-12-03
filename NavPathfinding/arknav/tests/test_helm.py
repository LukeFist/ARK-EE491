import csv
import json
import math
import time
import urllib.request

import pytest

from arknav.frames import latlon_to_local
from arknav.helm import DEADMAN_S, HEARTBEAT_S, Helm, Station, serve
from arknav.rover import DryLink, Rover

DT = 0.1


def run(helm, seconds, start=0.0, feed=True):
    """Tick the helm, refreshing the input each tick when feed is set."""
    now = start
    for _ in range(round(seconds / DT)):
        if feed:
            helm.set_input(helm.thrust, helm.steer, now)
        helm.tick(now, DT)
        now += DT
    return now


def test_throttle_speeds_up_gradually():
    helm = Helm()
    helm.set_input(1.0, 0.0, 0.0)
    v1, _ = helm.tick(0.0, DT)
    assert 0 < v1 < 0.5 * helm.params.v_max
    run(helm, 10.0)
    assert helm.state.v == pytest.approx(helm.params.v_max, rel=0.02)


def test_idle_coasts_instead_of_stopping():
    helm = Helm()
    helm.set_input(1.0, 0.0, 0.0)
    now = run(helm, 5.0)
    helm.set_input(0.0, 0.0, now)
    v, _ = helm.tick(now, DT)
    assert v > 0.5 * helm.params.v_max


def test_rudder_at_rest_does_not_turn():
    helm = Helm()
    helm.set_input(0.0, 1.0, 0.0)
    run(helm, 3.0)
    assert helm.state.r == 0.0


def test_left_rudder_turns_left():
    helm = Helm(start_true_deg=0.0)
    helm.set_input(1.0, 1.0, 0.0)
    run(helm, 3.0)
    assert helm.state.r > 0
    assert 180.0 < helm.snapshot(3.0)["heading_true"] < 360.0


def test_deadman_zeroes_input():
    helm = Helm()
    helm.set_input(1.0, 0.5, 0.0)
    helm.tick(DEADMAN_S - 0.05, DT)
    assert helm.command.drive == {"thrust": 1.0, "steer": 0.5}
    helm.tick(DEADMAN_S + 0.05, DT)
    assert helm.command.drive is None and helm.vessel.thrust == 0.0
    assert helm.snapshot(DEADMAN_S + 0.05)["deadman"]


def test_all_stop_zeroes_motion_and_keeps_position():
    helm = Helm()
    helm.set_input(1.0, 0.3, 0.0)
    now = run(helm, 5.0)
    x, y = helm.state.x, helm.state.y
    helm.all_stop(now)
    assert (helm.state.v, helm.state.r) == (0.0, 0.0)
    assert (helm.state.x, helm.state.y) == (x, y)


def test_reset_returns_to_origin_and_clears_track():
    helm = Helm()
    helm.set_input(1.0, 0.3, 0.0)
    run(helm, 5.0)
    helm.set_target(38.04, -84.50)
    helm.reset(5.0)
    assert (helm.state.x, helm.state.y, helm.state.v, helm.state.r) == (0.0, 0.0, 0.0, 0.0)
    assert helm.state.heading == helm.start_heading
    assert helm.track == [(0.0, 0.0)]
    assert helm.mode == "manual" and helm.guidance.target is None


def test_long_stall_is_not_one_big_step():
    helm = Helm()
    helm.set_input(1.0, 0.0, 0.0)
    v, _ = helm.tick(0.0, 5.0)
    assert v < 0.5 * helm.params.v_max


def start(page=True):
    st = Station(Rover(DryLink()))
    server = serve(st, 0, page=page)
    import threading
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return st, server, f"http://127.0.0.1:{server.server_address[1]}"


@pytest.fixture
def station():
    st, server, base = start()
    yield st, base
    st.running = False
    server.shutdown()


@pytest.fixture
def api_only():
    st, server, base = start(page=False)
    yield st, base
    st.running = False
    server.shutdown()


def post(url, body, headers=None):
    req = urllib.request.Request(url, data=json.dumps(body).encode(), method="POST",
                                 headers={"Content-Type": "application/json", **(headers or {})})
    with urllib.request.urlopen(req, timeout=2) as r:
        return json.loads(r.read())


def get(url):
    with urllib.request.urlopen(url, timeout=2) as r:
        return r.read()


def test_server_end_to_end(station):
    st, base = station
    assert b"ARK Helm" in get(base + "/")
    for _ in range(8):                 # keep input live, as the page does
        post(base + "/api/helm", {"thrust": 1.0, "steer": 0.0})
        time.sleep(0.1)
    state = json.loads(get(base + "/api/state"))
    assert state["v"] > 0
    assert state["link"] == "dry"
    sent = st.rover.link.sent
    assert json.loads(sent[0]) == {"T": 900, "main": 1, "module": 0}
    assert json.loads(sent[-1])["T"] == 13 and json.loads(sent[-1])["X"] > 0

    post(base + "/api/stop", {})
    state = json.loads(get(base + "/api/state"))
    assert state["v"] == 0.0
    assert json.loads(st.rover.link.sent[-1]) == {"T": 13, "X": 0.0, "Z": 0.0}


def test_server_rejects_bad_input(station):
    _, base = station
    for body in ({"thrust": "x", "steer": 0}, {"steer": 0}):
        with pytest.raises(urllib.error.HTTPError) as e:
            post(base + "/api/helm", body)
        assert e.value.code == 400


def test_autopilot_drives_until_manual_input_takes_over():
    helm = Helm()
    from arknav.frames import local_to_latlon
    helm.set_target(*local_to_latlon(0.0, 10.0, *helm.origin))
    now = 0.0
    for _ in range(50):                         # no manual input: the deadman must not idle it
        helm.tick(now, DT)
        now += DT
    assert helm.mode == "auto"
    assert helm.vessel.thrust > 0 and helm.state.v > 0
    helm.set_input(0.0, 0.0, now)
    helm.tick(now, DT)
    assert helm.mode == "manual" and helm.thrust == 0.0


def test_station_sails_to_target_with_a_sim_clock():
    from arknav.frames import local_to_latlon
    st = Station(Rover(DryLink()))
    st.helm.set_target(*local_to_latlon(6.0, 6.0, *st.helm.origin))
    now = 0.0
    for _ in range(600):
        st.tick(now, DT)
        now += DT
    snap = st.helm.snapshot(now)
    assert snap["guidance"]["status"] == "arrived"
    assert math.hypot(snap["x"] - 6.0, snap["y"] - 6.0) < 1.0
    assert json.loads(st.rover.link.sent[-1]) == {"T": 13, "X": pytest.approx(0, abs=0.01), "Z": pytest.approx(0, abs=0.01)}


def test_server_target_and_stop(station):
    st, base = station
    reply = post(base + "/api/target", {"east_m": 0.0, "north_m": 5.0})
    assert reply["ok"]
    time.sleep(0.5)
    state = json.loads(get(base + "/api/state"))
    assert state["mode"] == "auto"
    assert state["target_xy"][1] == pytest.approx(5.0, abs=1e-6)
    assert state["guidance"]["status"] == "underway"
    post(base + "/api/stop", {})
    state = json.loads(get(base + "/api/state"))
    assert state["mode"] == "stopped" and state["latched"] and state["latch_reason"] == "stop"
    assert state["target_xy"][1] == pytest.approx(5.0, abs=1e-6)     # kept for resume
    with pytest.raises(urllib.error.HTTPError):
        post(base + "/api/target", {"lat": "nope"})


def test_measured_heading_drives_the_fix_and_the_map():
    from arknav.rover import GyroOdometry
    sensor = GyroOdometry({"gz_bias": 0.0, "gz_per_deg": 1.0, "left_is_positive": True})
    helm = Helm(start_true_deg=0.0, sensor=sensor)
    for i in range(21):                       # the real rover turns 45 deg left; the sim never moved
        sensor.update(i / 20, {"gz": 45.0, "odl": 0, "odr": 0})
    snap = helm.snapshot(0.0)
    assert snap["measured"] is True
    assert snap["heading_true"] == pytest.approx(315.0, abs=1.0)
    assert helm.fix().heading_true == pytest.approx(315.0, abs=1.0)
    assert helm.state.heading == helm.start_heading


def test_reset_puts_the_measured_pose_back_at_the_start():
    from arknav.rover import GyroOdometry
    sensor = GyroOdometry({"gz_bias": 0.0, "gz_per_deg": 1.0, "left_is_positive": True})
    helm = Helm(sensor=sensor)
    for i in range(21):
        sensor.update(i / 20, {"gz": 30.0, "odl": i, "odr": i})
    helm.reset(1.0)
    assert (sensor.x, sensor.y, sensor.heading) == (0.0, 0.0, helm.start_heading)


def test_odo_scale_shortens_the_encoder_distance():
    from arknav.rover import GyroOdometry
    sensor = GyroOdometry({"gz_bias": 0.0, "gz_per_deg": 1.0, "left_is_positive": True, "odo_scale": 0.96})
    for i in range(21):                       # encoders count 1 m straight ahead (east)
        sensor.update(i / 20, {"gz": 0.0, "odl": i * 5, "odr": i * 5})
    assert sensor.x == pytest.approx(0.96)
    assert sensor.y == pytest.approx(0.0)


def target_ahead(helm, north=10.0):
    from arknav.frames import local_to_latlon
    return local_to_latlon(0.0, north, *helm.origin)


def test_stop_latches_until_resume():
    helm = Helm()
    helm.set_input(1.0, 0.5, 0.0)
    now = run(helm, 3.0)
    helm.all_stop(now)
    assert helm.set_input(1.0, 0.0, now) is False
    for _ in range(20):
        v, r = helm.tick(now, DT)
        now += DT
    assert (v, r) == (0.0, 0.0) and helm.mode == "stopped"
    helm.resume(now)
    assert helm.latched is None and helm.mode == "manual" and helm.thrust == 0.0
    assert helm.set_input(1.0, 0.0, now) is True


def test_stop_keeps_the_target_and_resume_sails_to_it():
    helm = Helm()
    helm.set_target(*target_ahead(helm))
    now = run(helm, 2.0, feed=False)
    helm.all_stop(now)
    assert helm.guidance.target is not None
    helm.resume(now)
    assert helm.mode == "auto"
    run(helm, 2.0, start=now, feed=False)
    assert helm.vessel.thrust > 0


def test_target_while_latched_is_stored_without_moving():
    helm = Helm()
    helm.all_stop(0.0)
    helm.set_target(*target_ahead(helm))
    now = run(helm, 2.0, feed=False)
    assert helm.mode == "stopped" and helm.state.v == 0.0
    helm.resume(now)
    assert helm.mode == "auto"


def test_override_off_returns_to_the_same_target():
    helm = Helm()
    tgt = target_ahead(helm)
    helm.set_target(*tgt)
    now = run(helm, 1.0, feed=False)
    helm.set_input(0.0, 0.0, now)
    assert helm.mode == "manual"
    assert helm.override_off() is True
    assert helm.mode == "auto" and helm.guidance.target == tgt


def test_override_off_needs_a_target_and_no_latch():
    helm = Helm()
    assert helm.override_off() is False
    helm.set_target(*target_ahead(helm))
    helm.all_stop(0.0)
    assert helm.override_off() is False and helm.mode == "stopped"


def test_watchdog_unarmed_until_first_heartbeat():
    helm = Helm()
    helm.set_input(1.0, 0.0, 0.0)
    run(helm, 3.0)                                   # no heartbeat ever: the page drives freely
    assert helm.latched is None


def test_lost_heartbeat_latches_and_disarms():
    helm = Helm()
    helm.set_target(*target_ahead(helm))
    helm.heartbeat(0.0)
    now = 0.0
    while now < HEARTBEAT_S - 0.15:
        helm.tick(now, DT)
        now += DT
    assert helm.latched is None
    helm.tick(HEARTBEAT_S + 0.05, DT)
    assert helm.latched == "heartbeat lost" and helm.mode == "stopped"
    assert helm.heartbeat_at is None
    assert helm.guidance.target is not None


def test_heartbeats_keep_it_moving():
    helm = Helm()
    helm.set_target(*target_ahead(helm))
    now = 0.0
    for _ in range(50):
        helm.heartbeat(now)
        helm.tick(now, DT)
        now += DT
    assert helm.latched is None and helm.mode == "auto"


def test_stop_and_reset_disarm_the_watchdog():
    helm = Helm()
    helm.heartbeat(0.0)
    helm.all_stop(0.1)
    assert helm.heartbeat_at is None
    helm.heartbeat(0.2)
    helm.reset(0.3)
    assert helm.heartbeat_at is None and helm.latched is None


def test_station_sends_zero_while_latched():
    st = Station(Rover(DryLink()))
    st.helm.set_input(1.0, 0.0, 0.0)
    now = 0.0
    for _ in range(10):
        st.helm.set_input(1.0, 0.0, now)
        st.tick(now, DT)
        now += DT
    st.helm.all_stop(now)
    st.tick(now, DT)
    assert json.loads(st.rover.link.sent[-1]) == {"T": 13, "X": 0.0, "Z": 0.0}


def test_server_latched_stop_resume_override(station):
    st, base = station
    post(base + "/api/target", {"east_m": 0.0, "north_m": 5.0})
    post(base + "/api/stop", {})
    with pytest.raises(urllib.error.HTTPError) as e:
        post(base + "/api/helm", {"thrust": 1.0, "steer": 0.0})
    assert e.value.code == 409
    with pytest.raises(urllib.error.HTTPError) as e:
        post(base + "/api/override_off", {})
    assert e.value.code == 409
    reply = post(base + "/api/target", {"east_m": 0.0, "north_m": 8.0})
    assert reply["ok"] and reply["latched"]
    time.sleep(0.3)
    assert json.loads(get(base + "/api/state"))["v"] == 0.0
    assert post(base + "/api/resume", {})["mode"] == "auto"
    post(base + "/api/helm", {"thrust": 0.0, "steer": 0.0})
    assert json.loads(get(base + "/api/state"))["mode"] == "manual"
    assert post(base + "/api/override_off", {})["mode"] == "auto"
    state = json.loads(get(base + "/api/state"))
    assert state["target_xy"][1] == pytest.approx(8.0, abs=1e-6)


def test_server_heartbeat_reported_and_lost(station):
    st, base = station
    post(base + "/api/heartbeat", {})
    hb = json.loads(get(base + "/api/state"))["heartbeat"]
    assert hb["armed"] and hb["age_s"] < HEARTBEAT_S and hb["timeout_s"] == HEARTBEAT_S
    time.sleep(HEARTBEAT_S + 0.3)
    state = json.loads(get(base + "/api/state"))
    assert state["latched"] and state["latch_reason"] == "heartbeat lost"
    assert state["heartbeat"]["armed"] is False


def test_server_reset_needs_the_page_header(station):
    _, base = station
    with pytest.raises(urllib.error.HTTPError) as e:
        post(base + "/api/reset", {})
    assert e.value.code == 403
    assert post(base + "/api/reset", {}, {"X-Helm-Page": "1"})["ok"]


def test_api_only_serves_no_page_and_no_reset(api_only):
    _, base = api_only
    for path in ("/", "/index.html"):
        with pytest.raises(urllib.error.HTTPError) as e:
            get(base + path)
        assert e.value.code == 404
    assert json.loads(get(base + "/api/state"))["mode"] == "manual"
    assert post(base + "/api/heartbeat", {})["ok"]
    with pytest.raises(urllib.error.HTTPError) as e:
        post(base + "/api/reset", {}, {"X-Helm-Page": "1"})
    assert e.value.code == 403


def test_ahead_target_is_along_the_current_heading():
    h = Helm(start_true_deg=90.0)             # bow east
    lat, lon = h.ahead(3.0)
    h.set_target(lat, lon)
    x, y = latlon_to_local(lat, lon, *h.origin)
    assert x == pytest.approx(3.0, abs=1e-3) and y == pytest.approx(0.0, abs=1e-3)


def test_server_takes_ahead_m(station):
    st, base = station
    assert post(base + "/api/target", {"ahead_m": 2.0})["ok"]
    state = json.loads(get(base + "/api/state"))
    assert state["target_xy"][1] == pytest.approx(2.0, abs=1e-3)   # start heading is north


def test_station_logs_every_tick(tmp_path):
    path = tmp_path / "helm.csv"
    st = Station(Rover(DryLink()), log_path=path)
    st.helm.set_target(*st.helm.ahead(5.0))
    for i in range(1, 21):
        st.tick(i * 0.1, 0.1)
    st.log_file.close()
    rows = list(csv.reader(open(path)))
    assert rows[0] == Station.LOG_COLUMNS
    assert len(rows) == 21 and rows[-1][1] == "auto"


def test_position_source_toggle_swaps_presets_and_releg():
    from arknav.guidance import ROVER, ROVER_GPS
    from arknav.progress import ROVER as P_ODO, ROVER_GPS as P_GPS
    h = Helm()
    h.set_target(*h.ahead(3.0))
    h.set_position_source(True)
    assert h.use_gnss and h.guidance.params == ROVER_GPS and h.monitor.params == P_GPS
    assert h.position_kind() == "gps"
    h.set_position_source(False)
    assert not h.use_gnss and h.guidance.params == ROVER and h.monitor.params == P_ODO


def test_station_feeds_pixhawk_attitude_to_the_sensor():
    from arknav.gnss import L4Source
    from arknav.helm import Station
    from arknav.rover import AttitudeOdometry, DryLink, Rover, RoverVessel, TurnRateLoop

    class Link:
        def snapshot(self):
            return {"own": {"has_fix": False, "lat": None, "lon": None, "heading_deg": 135.0,
                            "heading_age_s": 0.0, "rot_deg_min": -120.0}}

    sensor = AttitudeOdometry()
    helm = Helm(sensor=sensor, vessel=RoverVessel(TurnRateLoop()))
    st = Station(Rover(DryLink(), odometry=sensor), helm, gnss=L4Source(Link()))
    st.tick(10.0, 0.1)
    assert abs(st.helm.snapshot(10.0)["heading_true"] - 135.0) < 1e-6
    assert abs(sensor.r - math.radians(2.0)) < 1e-9       # 120 deg/min to port is +2 deg/s left
    assert st.helm.fix().t == -math.inf                   # no encoder feedback yet: stale, autopilot will not move


# Additions of 18 Nov 2026 that the HMI builds against -----------------------------------------

def test_log_appends_mission_latch_battery_dodge_and_alert_at_the_end(tmp_path):
    path = tmp_path / "helm.csv"
    st = Station(Rover(DryLink()), log_path=path)
    assert Station.LOG_COLUMNS[:33][-1] == "gps_cog"            # the old columns keep their places
    assert Station.LOG_COLUMNS[33:] == ["mission_phase", "latch_reason", "battery_v", "dodge_action", "last_alert"]
    st.rover.feedback = {"T": 1001, "v": 1047}
    st.helm.monitor.raise_alert("info", "mission", "capsule seen, carrying on\nto the drop point")
    st.helm.set_target(*st.helm.ahead(5.0))
    st.tick(0.1, 0.1)
    st.helm.all_stop(0.2)
    st.tick(0.2, 0.1)
    st.log_file.close()
    rows = list(csv.DictReader(open(path)))
    assert rows[0]["battery_v"] == "10.47" and rows[0]["latch_reason"] == ""
    assert rows[1]["latch_reason"] == "stop"
    assert rows[1]["last_alert"] == "capsule seen  carrying on to the drop point"


def test_heartbeat_timeout_is_settable_and_reported():
    helm = Helm()
    helm.heartbeat_s = 2.5
    helm.heartbeat(0.0)
    helm.tick(2.0, DT)
    assert not helm.latched
    helm.tick(2.6, DT)
    assert helm.latched == "heartbeat lost"
    assert helm.snapshot(2.6)["heartbeat"]["timeout_s"] == 2.5


def test_state_places_obstacles_the_plan_and_the_capsule_memory_on_the_map():
    from arknav.frames import latlon_to_local
    from arknav.scene import Scene
    s = Scene(cones=[(0.0, 5.0)], capsule=(1.0, 12.0), capsule_as_obstacle=False)
    st = s.station
    assert st.status(s.clock[0])["capsule_memory"] is None
    s.helm.set_target(*s.latlon(0.0, 15.0))
    s.run(4.0)
    state = st.status(s.clock[0])
    item = next(o for o in state["obstacle_map"] if o["confirmed"])
    x, y = latlon_to_local(item["lat"], item["lon"], *s.helm.origin)
    assert math.hypot(x - 0.0, y - 5.0) < 0.4                 # the cone, on the map
    assert item["bearing_true"] == pytest.approx(math.degrees(math.atan2(-s.model.x, 5.0 - s.model.y)) % 360, abs=6)
    assert 0.0 <= item["age_s"] < 0.5
    obs = state["obstacles"]
    assert obs["action"] == "around" and "path_xy" not in obs
    path = [latlon_to_local(lat, lon, *s.helm.origin) for lat, lon in obs["path"]]
    assert math.hypot(path[0][0] - s.model.x, path[0][1] - s.model.y) < 1e-6   # from the vessel
    assert abs(path[1][0]) == pytest.approx(0.75, abs=0.15) and path[1][1] == pytest.approx(5.0, abs=0.4)
    mem = state["capsule_memory"]
    cx, cy = latlon_to_local(mem["lat"], mem["lon"], *s.helm.origin)
    assert math.hypot(cx - 1.0, cy - 12.0) < 1.5 and mem["tracked"] and mem["age_s"] < 1.0
    s.camera.capsule = None                                    # out of sight
    s.run(2.0)
    mem = st.status(s.clock[0])["capsule_memory"]
    assert not mem["tracked"] and mem["age_s"] > 1.5 and mem["fresh"]


def test_state_has_no_path_without_a_plan_and_with_legacy():
    from arknav.obstacles import make_dodge
    helm = Helm(dodge=make_dodge("legacy"))
    assert helm.snapshot(0.0)["obstacles"]["path"] is None
    assert Helm().snapshot(0.0)["obstacles"]["path"] is None
