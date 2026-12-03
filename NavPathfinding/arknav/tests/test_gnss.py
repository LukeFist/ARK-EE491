import csv
import json
import math
import urllib.request

import pytest

from arknav.frames import heading_to_true_deg
from arknav.gnss import KNOT, FakeL4, L4Source, Reading, find_cldp
from arknav.guidance import ROVER_GPS, Guidance, range_bearing
from arknav.helm import SIM_ORIGIN, Helm, NoPosition, Station, serve, sim_truth
from arknav.progress import ROVER_GPS as PROGRESS_GPS
from arknav.progress import ProgressMonitor
from arknav.rover import DryLink, Rover

DT = 0.1


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


class Snap:
    """A link whose snapshot is whatever the test sets."""
    def __init__(self, own=None):
        self.own = own

    def snapshot(self):
        return {"own": self.own, "targets": []}


def own(**kw):
    base = {"lat": 38.0, "lon": -84.5, "has_fix": True, "sog_kn": 0.0, "cog_deg": None,
            "heading_deg": 90.0, "heading_age_s": 0.2, "rot_deg_min": None, "accuracy_m": 2.0,
            "fix_utc": None, "fix_age_s": 0.4}
    base.update(kw)
    return base


def test_reading_takes_luke_fields_onto_the_helm_clock():
    src = L4Source(Snap(own(sog_kn=1.0)))
    r = src.read(100.0, 90.0)
    assert r.has_fix and (r.lat, r.lon) == (38.0, -84.5)
    assert r.fix_t == pytest.approx(99.6)
    assert r.heading_t == pytest.approx(99.8)
    assert r.t == pytest.approx(99.6)              # the older of the two
    assert r.sog == pytest.approx(KNOT)
    assert r.heading_true == pytest.approx(90.0)


def test_reading_accepts_an_object_snapshot():
    class Own:
        lat, lon, has_fix, heading_deg, fix_age_s, heading_age_s = 38.0, -84.5, True, 10.0, 0.0, 0.0
        accuracy_m = sog_kn = cog_deg = None

    class Obj:
        def snapshot(self):
            class S:
                own = Own()
            return S()
    r = L4Source(Obj()).read(5.0, 0.0)
    assert r.has_fix and r.heading_true == pytest.approx(10.0)


def test_no_fix_and_no_compass_are_stale_never_zero():
    r = L4Source(Snap(own(has_fix=False, lat=None, lon=None, heading_deg=None))).read(1.0, 0.0)
    assert not r.has_fix and r.lat is None and r.heading_true is None
    assert r.t == -math.inf


def test_a_broken_link_reads_as_no_fix():
    class Broken:
        def snapshot(self):
            raise OSError("socket gone")
    src = L4Source(Broken())
    r = src.read(1.0, 0.0)
    assert not r.has_fix and "OSError" in src.error


def test_lost_fix_keeps_last_position_but_ages_into_stale():
    link = Snap(own(fix_age_s=0.0))
    src = L4Source(link)
    src.read(10.0, 90.0)
    link.own = own(has_fix=False, lat=None, lon=None, fix_age_s=16.0)
    r = src.read(14.0, 90.0)
    assert r.lat == 38.0 and r.fix_t == pytest.approx(10.0)


def test_compass_is_carried_forward_by_the_base_turn_between_readings():
    link = Snap(own(heading_deg=100.0, heading_age_s=0.0))
    src = L4Source(link)
    src.read(0.0, 40.0)                 # compass 100 when the gyro said 40: correction +60
    link.own = own(heading_deg=100.0, heading_age_s=0.1)   # same sample, older
    r = src.read(0.1, 50.0)             # gyro turned 10 deg since
    assert r.heading_true == pytest.approx(110.0)


def test_compass_correction_wraps_through_north():
    link = Snap(own(heading_deg=355.0, heading_age_s=0.0))
    src = L4Source(link)
    r = src.read(0.0, 5.0)
    assert r.heading_true == pytest.approx(355.0)
    link.own = own(heading_deg=355.0, heading_age_s=0.5)
    assert src.read(0.5, 15.0).heading_true == pytest.approx(5.0)


def test_find_cldp_needs_nav_link(tmp_path):
    assert find_cldp(str(tmp_path)) is None
    (tmp_path / "nav").mkdir()
    (tmp_path / "nav" / "link.py").write_text("")
    assert find_cldp(str(tmp_path)) == tmp_path


def gps_helm(seed=1, **fake):
    clock = Clock()
    helm = Helm(guidance=Guidance(ROVER_GPS), monitor=ProgressMonitor(PROGRESS_GPS), use_gnss=True)
    link = FakeL4(lambda: sim_truth(helm), clock=clock, seed=seed, **fake)
    return helm, L4Source(link, "fake"), link, clock


def tick(helm, src, clock, seconds):
    for _ in range(round(seconds / DT)):
        b = heading_to_true_deg(helm.base_pose().heading)
        helm.set_gnss(src.read(clock.now, b))
        helm.tick(clock.now, DT)
        clock.now += DT


def true_range(helm, target):
    lat, lon, _, _ = sim_truth(helm)
    return range_bearing(lat, lon, *target)[0]


def test_no_target_before_the_first_fix():
    helm, src, link, clock = gps_helm()
    link.gps_on = False
    tick(helm, src, clock, 0.5)
    with pytest.raises(NoPosition):
        helm.set_target(38.04, -84.50)
    assert not helm.override_off()


def test_first_fix_becomes_the_origin():
    helm, src, link, clock = gps_helm()
    tick(helm, src, clock, 0.2)
    assert helm.origin == (helm.gnss.lat, helm.gnss.lon)
    assert helm.origin != SIM_ORIGIN


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_gps_target_20_m_out_arrives_and_stops(seed):
    helm, src, link, clock = gps_helm(seed)
    tick(helm, src, clock, 2.0)
    target = helm.ahead(20.0, 60.0)
    helm.set_target(*target)
    tick(helm, src, clock, 150.0)
    assert helm.guidance.status == "arrived"
    assert helm.command.speed_request == "stop"
    # Arrival is judged on GPS, so the true miss is the radius plus the GPS error.
    assert true_range(helm, target) < ROVER_GPS.accept_radius_m + 3 * link.sigma_m


def test_three_waypoints_and_home():
    helm, src, link, clock = gps_helm(4)
    tick(helm, src, clock, 2.0)
    home = (helm.gnss.lat, helm.gnss.lon)
    route = [helm.ahead(20.0, 0.0), helm.ahead(20.0, 60.0), helm.ahead(25.0, 30.0), home]
    helm.set_route(route)
    tick(helm, src, clock, 500.0)
    assert helm.guidance.status == "arrived" and helm.guidance.index == 3


def test_gps_unplugged_stops_within_the_stale_time_and_carries_on_after():
    helm, src, link, clock = gps_helm(5)
    tick(helm, src, clock, 2.0)
    helm.set_target(*helm.ahead(40.0, 0.0))
    tick(helm, src, clock, 10.0)
    assert helm.state.v > 0.1
    link.gps_on = False
    tick(helm, src, clock, PROGRESS_GPS.fix_stale_s + 1.0 + 0.2)   # last fix up to 1 s old already
    assert helm.command.speed_request == "stop"
    assert "fix_stale" in helm.monitor.active
    tick(helm, src, clock, 5.0)
    assert helm.state.v < 0.05
    link.gps_on = True
    tick(helm, src, clock, 10.0)
    assert "fix_stale" not in helm.monitor.active
    assert helm.command.speed_request in ("slow", "cruise") and helm.state.v > 0.1


def test_compass_lost_stops_too():
    helm, src, link, clock = gps_helm(6)
    tick(helm, src, clock, 2.0)
    helm.set_target(*helm.ahead(40.0, 0.0))
    tick(helm, src, clock, 5.0)
    link.compass_on = False
    tick(helm, src, clock, PROGRESS_GPS.fix_stale_s + 0.6)
    assert helm.command.speed_request == "stop"


def test_poor_accuracy_warns_without_stopping():
    helm, src, link, clock = gps_helm(7, accuracy_m=5.0)
    tick(helm, src, clock, 2.0)
    helm.set_target(*helm.ahead(30.0, 0.0))
    tick(helm, src, clock, 3.0)
    assert "gps_accuracy" in helm.monitor.active
    assert helm.command.speed_request in ("slow", "cruise")


def test_log_only_keeps_navigation_on_odometry():
    clock = Clock()
    helm = Helm()                                   # use_gnss False: --l4 without --gps
    link = FakeL4(lambda: sim_truth(helm), clock=clock, seed=8)
    src = L4Source(link)
    tick(helm, src, clock, 1.0)
    assert helm.gnss.has_fix
    assert helm.pose() == helm.base_pose()


def test_station_serves_gnss_and_logs_both(tmp_path):
    clock = Clock()
    helm = Helm(guidance=Guidance(ROVER_GPS), monitor=ProgressMonitor(PROGRESS_GPS), use_gnss=True)
    src = L4Source(FakeL4(lambda: sim_truth(helm), clock=clock, seed=9), "fake")
    log = tmp_path / "helm.csv"
    station = Station(Rover(DryLink()), helm, str(log), gnss=src)
    for _ in range(20):
        station.tick(clock.now, DT)
        clock.now += DT
    out = station.status()
    assert out["gnss"]["has_fix"] and out["gnss"]["fake"] and out["nav_position"] == "gps"
    station.log_file.close()
    rows = list(csv.DictReader(log.open()))
    assert rows[-1]["gps_lat"] and rows[-1]["base_x"] and rows[-1]["compass"]


def post(url, body):
    req = urllib.request.Request(url, json.dumps(body).encode(), {"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=2) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_api_refuses_a_target_without_a_fix_and_toggles_the_fake():
    helm = Helm(use_gnss=True)
    link = FakeL4(lambda: sim_truth(helm), seed=10)
    link.gps_on = False
    station = Station(Rover(DryLink()), helm, gnss=L4Source(link, "fake"))
    server = serve(station, 0)
    import threading
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        code, body = post(base + "/api/target", {"range_m": 10, "bearing_rel_deg": 0})
        assert code == 409 and "fix" in body["error"]
        code, body = post(base + "/api/route", {"waypoints": [{"lat": 38.04, "lon": -84.5}]})
        assert code == 409
        code, body = post(base + "/api/fake_l4", {"gps": True})
        assert code == 200 and body["gps"]
    finally:
        station.running = False
        server.shutdown()


class Kinematic:
    """An ideal rover for the RoverVessel: does exactly the speed and turn rate it is sent."""
    def __init__(self):
        self.reset()

    def reset(self, heading=0.0):
        self.x = self.y = self.v = self.r = 0.0
        self.heading, self.last_t = heading, 0.0


def test_rover_stand_in_turns_once_then_drives_to_a_gps_target():
    from arknav.rover import RoverVessel, TurnRateLoop
    clock, kin = Clock(), Kinematic()
    helm = Helm(guidance=Guidance(ROVER_GPS), monitor=ProgressMonitor(PROGRESS_GPS), use_gnss=True,
                sensor=kin, vessel=RoverVessel(TurnRateLoop()))
    src = L4Source(FakeL4(lambda: sim_truth(helm), clock=clock, seed=3))
    phases = []

    def run(seconds):
        for _ in range(round(seconds / DT)):
            helm.set_gnss(src.read(clock.now, heading_to_true_deg(helm.base_pose().heading)))
            kin.v, kin.r = helm.tick(clock.now, DT)
            kin.heading += kin.r * DT
            kin.x += kin.v * math.cos(kin.heading) * DT
            kin.y += kin.v * math.sin(kin.heading) * DT
            kin.last_t = clock.now
            clock.now += DT
            if helm.mode == "auto" and (not phases or phases[-1] != helm.vessel.phase):
                phases.append(helm.vessel.phase)
    run(2.0)
    helm.set_target(*helm.ahead(20.0, 120.0))
    run(200.0)
    assert helm.guidance.status == "arrived"
    assert phases[:3] == ["turning", "driving", "idle"] and phases.count("turning") == 1


def test_route_trial_triangle_closes_at_home():
    from arknav.route_trial import triangle
    wps = triangle(38.0, -84.5, 0.0, 20.0)
    assert wps[-1] == (38.0, -84.5)
    assert range_bearing(38.0, -84.5, *wps[0]) == pytest.approx((20.0, 0.0), abs=0.01)
    r, b = range_bearing(*wps[0], *wps[1])
    assert r == pytest.approx(20.0, abs=0.01) and b == pytest.approx(120.0, abs=0.1)
    assert range_bearing(*wps[1], 38.0, -84.5)[0] == pytest.approx(20.0, abs=0.01)
