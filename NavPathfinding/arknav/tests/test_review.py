"""Review of the 18 Nov overnight Navigation work: what the real rover would hit that the other tests did not.

Each test names the defect it guards against. Scenes run the whole helm (Station) on the rover model
fitted to 17 Nov (arknav/scene.py); the rest use stand ins for the rover's board, CLDP and Vision.
"""

import http.client
import json
import math
import socket
import subprocess
import sys
import threading
import time
import urllib.request

import pytest

from arknav import mission as missions
from arknav.approach import HANDOFF
from arknav.gnss import L4Source, open_cldp
from arknav.helm import Helm, Station, serve
from arknav.rover import AttitudeOdometry, Rover, RoverVessel, TurnRateLoop
from arknav.scene import TRANSIT_M, Scene

CAPSULE = (0.3, 12.0)


def mission_scene(capsule=CAPSULE, cones=(), seed=1, **kw):
    """Drop point where the vessel sits: it orbits at once and the approach starts from the orbit."""
    s = Scene(cones=list(cones), capsule=capsule, seed=seed, **kw)
    assert s.station.start_mission(s.latlon(0.0, 0.5)) is None
    phases = []

    def note(sc):
        ph = sc.station.mission.phase
        if not phases or phases[-1] != ph:
            phases.append(ph)
    s.on_tick = note
    return s, phases


def codes(s):
    return [a["code"] for a in s.helm.monitor.alerts]


def in_approach(s):
    return s.station.mission.phase == missions.APPROACH


# Question 3: the capsule seen as an "obstacle" -------------------------------------------------------

@pytest.mark.parametrize("seed", [1, 2, 3])
def test_capsule_reported_as_an_obstacle_alone_never_turns_the_approach_aside(seed):
    """Every frame that misses the capsule box still has its "obstacle" box (10% of frames, against 2 of
    583 on 17 Nov). Before the fix the approach planned round the capsule's own phantom; now the
    obstacles on the line to the capsule are the capsule while approaching."""
    s, phases = mission_scene(seed=seed, lone_phantom=1.0)
    dodged = []
    note = s.on_tick
    s.on_tick = lambda sc: (note(sc), dodged.append(sc.helm.dodge.action) if sc.station.approach.state else None)
    s.run(200.0, until=lambda sc: sc.station.mission.phase == missions.HANDOFF)
    s.run(10.0)                                            # and holds still at the capsule
    assert s.station.mission.phase == missions.HANDOFF
    assert dodged and all(a is None for a in dodged)
    end = s.ticks[-1]
    gap = math.hypot(end["x"] - CAPSULE[0], end["y"] - CAPSULE[1])
    assert abs(gap - s.station.approach.params.standoff_m) < 0.4


def test_a_cone_beside_the_approach_line_is_still_gone_round():
    """The capsule corridor is narrow: a cone half way to the capsule and 0.4 m off the line still counts
    (the approach starts with the cone well inside the first half of the range)."""
    s, phases = mission_scene(cones=[(0.0, 5.0)])
    s.run(200.0, until=lambda sc: sc.station.mission.phase == missions.HANDOFF)
    assert s.station.mission.phase == missions.HANDOFF
    assert min(math.hypot(k["x"] - 0.0, k["y"] - 5.0) for k in s.ticks) >= s.helm.dodge.params.clear_m


# Question 2: nothing stale after a stop, a lost heartbeat, manual control, a cancel or a second mission

def run_until_approach(s):
    s.run(120.0, until=lambda sc: in_approach(sc) and sc.model.y > 4.0)
    assert in_approach(s)


@pytest.mark.parametrize("how", ["stop", "heartbeat", "manual"])
def test_interrupting_the_approach_carries_on_to_the_capsule_not_into_a_search(how):
    """Before the fix a stop, a lost heartbeat or manual control ended the approach, and back on the
    autopilot the mission went straight to a search round the capsule (one tick later back to the
    approach if the track held, otherwise an expanding square with the capsule in memory)."""
    s, phases = mission_scene()
    run_until_approach(s)
    h, now = s.helm, s.clock[0]
    if how == "stop":
        h.all_stop(now)
        s.run(3.0)
        h.resume(s.clock[0])
    elif how == "heartbeat":
        h.heartbeat(now)
        s.run(3.0)                                         # 2 s without one: latched
        assert h.latched == "heartbeat lost"
        h.resume(s.clock[0])
    else:
        for _ in range(30):
            h.set_input(0.3, 0.2, s.clock[0])
            s.step()
        assert h.override_off()
    s.run(150.0, until=lambda sc: sc.station.mission.phase == missions.HANDOFF)
    assert s.station.mission.phase == missions.HANDOFF
    assert missions.SEARCH not in phases
    assert "capsule not found" not in " ".join(a["text"] for a in h.monitor.alerts)


def test_stop_and_resume_at_the_capsule_stays_at_the_capsule():
    """A stop while waiting at the capsule (someone reaching for it), then resume: before the fix the
    mission dropped into a search and set the search route."""
    s, phases = mission_scene()
    s.run(200.0, until=lambda sc: sc.station.mission.phase == missions.HANDOFF)
    assert s.station.mission.phase == missions.HANDOFF
    x, y = s.model.x, s.model.y
    s.helm.all_stop(s.clock[0])
    s.run(5.0)
    s.helm.resume(s.clock[0])
    s.run(10.0)
    assert s.station.mission.phase == missions.HANDOFF and missions.SEARCH not in phases
    assert math.hypot(s.model.x - x, s.model.y - y) < 0.3


def pass_scene(seed=1):
    s = Scene([(0.0, 8.0)], seed=seed)
    s.helm.set_target(*s.latlon(0.0, TRANSIT_M))
    s.run(60.0, until=lambda sc: sc.helm.dodge.action == "around" and sc.model.y > 5.0)
    assert s.helm.dodge.action == "around"
    return s


def test_stop_mid_pass_drops_the_plan_and_resume_plans_again_from_where_it_is():
    s = pass_scene()
    s.helm.all_stop(s.clock[0])
    assert s.helm.dodge.plan is None
    s.run(3.0)
    s.helm.resume(s.clock[0])
    s.run(120.0, until=lambda sc: sc.helm.guidance.status == "arrived")
    m = s.measures()
    assert m["arrived_s"] is not None and min(m["closest_m"]) >= s.helm.dodge.params.clear_m


def test_manual_override_mid_pass_leaves_no_stale_plan():
    """Driven 1 to 2 m aside by hand mid pass: the old plan (from where it was) is dropped, and the
    autopilot plans afresh once override is off."""
    s = pass_scene()
    for _ in range(40):
        s.helm.set_input(0.6, -0.5, s.clock[0])           # to starboard, toward and past the cone's side
        s.step()
    assert s.helm.dodge.plan is None
    assert s.helm.override_off()
    s.run(120.0, until=lambda sc: sc.helm.guidance.status == "arrived")
    m = s.measures()
    assert m["arrived_s"] is not None and min(m["closest_m"]) >= s.helm.dodge.params.clear_m


def test_cancel_mid_approach_then_a_second_mission_starts_clean():
    s, phases = mission_scene(cones=[(0.0, 6.0)])
    run_until_approach(s)
    st = s.station
    assert st.mission_event(s.clock[0], "cancel") is None
    s.run(1.0)
    assert st.approach.state is None and s.helm.homing is None and s.helm.dodge.plan is None
    assert s.helm.command.speed_request == "stop"
    s.camera.capsule = None                                # nothing to find this time
    assert st.start_mission(s.latlon(0.0, -6.0)) is None
    assert st.capsule_memory.known is False and st.mission.capsule_at is None
    s.run(6.0)                                             # vision drops the old track after 5 s
    s.run(80.0, until=lambda sc: sc.station.mission.phase == missions.ORBIT)
    assert st.mission.phase == missions.ORBIT              # no look for the first mission's capsule


# Question 5: rover only paths, with stand ins ------------------------------------------------------

class FeedbackLink:
    """The board: hands back one T:1001 a poll (odl, odr in cm, v in hundredths of a volt)."""
    name = "stand-in"

    def __init__(self, v=1047):
        self.cm, self.v, self.sent = 0, v, []

    def send(self, line):
        self.sent.append(line)

    def read_lines(self):
        self.cm += 3
        fb = {"T": 1001, "odl": self.cm, "odr": self.cm}
        if self.v is not None:
            fb["v"] = self.v
        return [json.dumps(fb)]

    def close(self):
        pass


class CldpStandIn:
    """L4Link.snapshot() as objects (attributes, not dicts), with gaps: no fix, no compass, no rate of turn."""

    def __init__(self):
        self.fix = False
        self.compass = None
        self.raise_next = False

    def snapshot(self):
        from types import SimpleNamespace as NS
        if self.raise_next:
            self.raise_next = False
            raise OSError("socket gone")
        own = NS(has_fix=self.fix, lat=38.0375 if self.fix else None, lon=-84.505 if self.fix else None,
                 accuracy_m=1.1 if self.fix else None, fix_age_s=0.4 if self.fix else None,
                 heading_deg=self.compass, heading_age_s=None if self.compass is None else 0.1,
                 sog_kn=None, cog_deg=None, rot_deg_min=None)
        return NS(own=own, targets=[NS(mmsi=1, lat=None, lon=None),
                                    NS(mmsi=2, lat=38.0376, lon=-84.505, sog_kn=None, cog_deg=None,
                                       name="PHONE", stale=False, age_s=None)])


class SilentVision:
    port = 0

    def pop(self):
        return []


def rover_station(tmp_path, link=None, cldp=None):
    from arknav.vision import VisionSource
    sensor = AttitudeOdometry({"odo_scale": 1.0})
    from arknav.guidance import ROVER_GPS, Guidance
    from arknav.progress import ROVER_GPS as PG
    from arknav.progress import ProgressMonitor
    helm = Helm(guidance=Guidance(ROVER_GPS), sensor=sensor, vessel=RoverVessel(TurnRateLoop()),
                monitor=ProgressMonitor(PG), use_gnss=True)
    link = link or FeedbackLink()
    cldp = cldp or CldpStandIn()
    st = Station(Rover(link, odometry=sensor), helm, str(tmp_path / "helm.csv"), gnss=L4Source(cldp),
                 vision=VisionSource(SilentVision()), vision_log_path=str(tmp_path / "vision.csv"))
    return st, cldp, link


def test_startup_with_no_fix_no_compass_and_a_broken_l4_poll_never_raises(tmp_path):
    st, cldp, link = rover_station(tmp_path)
    t = 0.0
    for i in range(30):
        t += 0.1
        cldp.raise_next = i == 5
        st.tick(t, 0.1)
        st.status(t)
    assert st.start_mission((38.0377, -84.505)) == "no GPS fix yet"
    assert st.start_approach(t) is not None
    cldp.fix, cldp.compass = True, 151.0
    for _ in range(10):
        t += 0.1
        st.tick(t, 0.1)
    s = st.status(t)
    assert s["lat"] is not None and abs(s["heading_true"] - 151.0) < 1.0
    assert st.start_mission((38.0377, -84.505)) is None
    for _ in range(10):
        t += 0.1
        st.tick(t, 0.1)
        st.status(t)
    st.log_file.close()
    rows = (tmp_path / "helm.csv").read_text().splitlines()
    head = rows[0].split(",")
    last = dict(zip(head, rows[-1].split(",")))
    assert last["battery_v"] == "10.47" and last["mission_phase"] == "transit"
    assert len(rows) == 51


def test_log_writer_without_battery_in_the_feedback(tmp_path):
    st, cldp, link = rover_station(tmp_path, link=FeedbackLink(v=None))
    for i in range(3):
        st.tick(0.1 * (i + 1), 0.1)
    st.log_file.close()
    rows = (tmp_path / "helm.csv").read_text().splitlines()
    last = dict(zip(rows[0].split(","), rows[-1].split(",")))
    assert last["battery_v"] == ""


def test_open_cldp_reads_lukes_l4link_from_a_folder(tmp_path):
    nav = tmp_path / "CLDP" / "nav"
    nav.mkdir(parents=True)
    (tmp_path / "CLDP" / "__init__.py").write_text("")
    (nav / "__init__.py").write_text("")
    (nav / "link.py").write_text(
        "class L4Link:\n"
        "    def __init__(self, port=10110):\n"
        "        self.port, self.started = port, False\n"
        "    def start(self):\n"
        "        self.started = True\n"
        "    def snapshot(self):\n"
        "        return {'own': {'has_fix': True, 'lat': 38.0, 'lon': -84.5, 'heading_deg': 10.0,\n"
        "                        'heading_age_s': 0.1, 'fix_age_s': 0.2, 'rot_deg_min': 12.0}, 'targets': []}\n")
    sys.modules.pop("CLDP", None)
    sys.modules.pop("CLDP.nav", None)
    sys.modules.pop("CLDP.nav.link", None)
    link = open_cldp(str(tmp_path / "CLDP"), port=10953)
    assert link.started and link.port == 10953
    r = L4Source(link).read(1.0, 0.0)
    assert r.has_fix and r.rot_deg_min == 12.0 and r.heading_true is not None


def test_a_tick_that_raises_stops_the_rover_and_latches_instead_of_killing_the_loop(tmp_path):
    """Before the fix an exception in Station.tick ended the loop thread: /api/state kept answering
    with a frozen state and nothing more was sent to the board."""
    st, cldp, link = rover_station(tmp_path)
    cldp.fix, cldp.compass = True, 90.0
    real = st.read_vision
    calls = {"n": 0}

    def flaky(now):
        calls["n"] += 1
        if calls["n"] == 5:
            raise TypeError("unsupported operand type(s) for -: 'NoneType' and 'float'")
        return real(now)
    st.read_vision = flaky
    th = threading.Thread(target=st.loop, daemon=True)
    th.start()
    time.sleep(1.5)
    st.running = False
    th.join(1.0)
    assert st.errors == 1 and "NoneType" in st.last_tick_error
    assert st.helm.latched == "helm error"
    assert st.sent >= 9                                      # the loop kept ticking after the error
    assert '"X":0.0,"Z":0.0' in link.sent[-1]
    assert any(a["code"] == "helm_error" for a in st.helm.monitor.alerts)


def test_vision_silent_mid_pass_keeps_the_plan_and_the_clearance():
    s = pass_scene()
    plan_before = s.helm.dodge.plan
    frame = s.camera.frame
    s.camera.frame = lambda: None                          # 3 s with no L1 message at all
    s.run(3.0)
    assert s.station.vision.last.status == "silent"
    assert s.helm.dodge.plan is plan_before or s.helm.dodge.action == "around"
    s.camera.frame = frame
    s.run(120.0, until=lambda sc: sc.helm.guidance.status == "arrived")
    m = s.measures()
    assert m["arrived_s"] is not None and min(m["closest_m"]) >= s.helm.dodge.params.clear_m


# The HTTP link: keep alive ---------------------------------------------------------------------------

@pytest.fixture
def helm_server():
    from arknav.rover import DryLink
    st = Station(Rover(DryLink()))
    server = serve(st, 8958, "127.0.0.1", page=False)
    th = threading.Thread(target=server.serve_forever, daemon=True)
    th.start()
    yield st, server
    st.running = False
    server.shutdown()
    server.server_close()


def test_two_requests_on_one_connection_are_both_answered(helm_server):
    st, _ = helm_server
    c = http.client.HTTPConnection("127.0.0.1", 8958, timeout=3)
    for _ in range(3):
        c.request("POST", "/api/heartbeat", body="{}", headers={"Content-Type": "application/json"})
        r = c.getresponse()
        assert r.status == 200 and json.loads(r.read()) == {"ok": True}
    c.request("GET", "/api/state")
    r = c.getresponse()
    assert r.status == 200 and json.loads(r.read())["heartbeat"]["armed"] is True
    c.request("GET", "/nothing")
    r = c.getresponse()
    assert r.status == 404 and r.read()
    c.request("POST", "/api/helm", body="not json")
    r = c.getresponse()
    assert r.status == 400 and r.read()
    c.request("POST", "/api/heartbeat", body="{}")             # still the same connection
    assert c.getresponse().status == 200
    c.close()


def test_http_1_0_clients_still_work(helm_server):
    s = socket.create_connection(("127.0.0.1", 8958), timeout=3)
    s.sendall(b"POST /api/heartbeat HTTP/1.0\r\nContent-Length: 2\r\n\r\n{}")
    data = b""
    while True:
        chunk = s.recv(4096)
        if not chunk:
            break                                             # the server closed it, as HTTP/1.0 expects
        data += chunk
    s.close()
    assert data.startswith(b"HTTP/1.1 200") and data.endswith(b'{"ok": true}')
    with urllib.request.urlopen("http://127.0.0.1:8958/api/state", timeout=3) as r:
        assert json.loads(r.read())["mode"] == "manual"
    try:
        out = subprocess.run(["curl", "-0", "-s", "-m", "3", "-X", "POST", "-d", "{}",
                              "http://127.0.0.1:8958/api/heartbeat"], capture_output=True, text=True, timeout=5)
    except FileNotFoundError:
        pytest.skip("no curl")
    assert json.loads(out.stdout) == {"ok": True}
    out = subprocess.run(["curl", "-s", "-m", "3", "http://127.0.0.1:8958/api/state",
                          "http://127.0.0.1:8958/api/state"], capture_output=True, text=True, timeout=5)
    assert out.stdout.count('"mode"') == 2


def test_a_stalled_client_does_not_hold_up_a_heartbeat(helm_server):
    """A client that opens a connection and sends half a request (a phone browser on a bad link) holds
    only its own thread."""
    stall = socket.create_connection(("127.0.0.1", 8958), timeout=3)
    stall.sendall(b"POST /api/heartbeat HTTP/1.1\r\nContent-Length: 50\r\n\r\n{")
    t0 = time.monotonic()
    c = http.client.HTTPConnection("127.0.0.1", 8958, timeout=3)
    c.request("POST", "/api/heartbeat", body="{}")
    assert c.getresponse().status == 200
    # Held up, it would wait for the stalled read (the handler's 60 s timeout). The bound is loose because
    # the Mac froze these processes for up to 17 s at a time during the overnight build.
    assert time.monotonic() - t0 < 2.9
    stall.close()
    c.close()


# Part C: the switch for the capsule memory ---------------------------------------------------------

def test_capsule_memory_off_searches_as_before_18_nov():
    s, phases = mission_scene()
    s.station.memory_on = False
    run_until_approach(s)
    s.camera.capsule = None
    s.run(60.0, until=lambda sc: sc.station.mission.phase == missions.SEARCH)
    assert s.station.mission.phase == missions.SEARCH
    c = codes(s)
    assert "capsule_recall" not in c and "capsule_look" not in c and "capsule_lost" in c
    assert s.station.capsule_memory_snapshot(s.clock[0]) is None


def test_helm_usage_lists_the_switches():
    out = subprocess.run([sys.executable, "-m", "arknav.helm", "--help"], capture_output=True, text=True,
                         timeout=20).stdout
    for flag in ("--capsule-memory", "--dodge", "--heartbeat-s", "sim"):
        assert flag in out


def test_aboard_forgets_the_capsule_seen_as_an_obstacle():
    """Legacy rehearsal: an obstacle box on the capsule 0.3 m ahead (legacy gating uses ranges under 0.5 m)
    sat under the plain view range, so it stayed 30 s and stopped the rover as blocked for 20 s after aboard."""
    from types import SimpleNamespace
    s, phases = mission_scene()
    s.run(200.0, until=lambda sc: sc.station.mission.phase == missions.HANDOFF)
    st, b = s.station, s.helm.base_pose()
    mx, my = st.capsule_memory.bx, st.capsule_memory.by
    near = SimpleNamespace(id=999, x=b.x + 0.6 * (mx - b.x), y=b.y + 0.6 * (my - b.y), n=9, first_t=0.0,
                           last_t=s.clock[0], _frames=None, w=1.0, range_m=0.3, confirmed=lambda p: True)
    cone = SimpleNamespace(id=998, x=b.x - 2.0, y=b.y - 2.0, n=9, first_t=0.0, last_t=s.clock[0], _frames=None,
                           w=1.0, range_m=2.8, confirmed=lambda p: True)
    st.obstacle_map.obstacles += [near, cone]
    assert st.mission_event(s.clock[0], "aboard") is None
    ids = [o.id for o in st.obstacle_map.obstacles]
    assert 999 not in ids and 998 in ids


def test_the_api_server_listen_backlog_is_not_the_default_five():
    from arknav.helm import HelmServer
    assert HelmServer.request_queue_size >= 32 and HelmServer.daemon_threads


def test_a_client_that_hangs_up_is_one_line_not_a_traceback(capsys):
    from arknav.helm import HelmServer
    srv = HelmServer.__new__(HelmServer)
    try:
        raise BrokenPipeError(32, "Broken pipe")
    except BrokenPipeError:
        srv.handle_error(None, ("127.0.0.1", 5))
    out = capsys.readouterr()
    assert "closed before its answer was sent" in out.out and "Traceback" not in out.err


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_capsule_corridor_off_counts_the_phantom_again(seed):
    """The switch really stops the corridor: with it off, the lone phantom is gone round as before 18 Nov."""
    s, phases = mission_scene(seed=seed, lone_phantom=1.0)
    s.helm.capsule_corridor = False
    dodged = []
    note = s.on_tick
    s.on_tick = lambda sc: (note(sc), dodged.append(sc.helm.dodge.action) if sc.station.approach.state else None)
    s.run(200.0, until=lambda sc: sc.station.mission.phase == missions.HANDOFF)
    assert any(a is not None for a in dodged)


def test_the_simulated_board_reports_a_charged_pack():
    """A rehearsal's battery reads as a charged pack (12.09 and 12.13 V were measured off the
    charger), not 10.6 V: that is under the HMI's 11.2 V fault line, and the HMI's headline
    showed a battery fault for the whole rehearsal instead of what the journey was doing."""
    from arknav.simboard import SimBoardLink
    fb = json.loads(SimBoardLink().read_lines()[0])
    assert fb["v"] == 1210


def test_trail_in_state_is_a_point_every_ten_cm_rounded_to_the_cm():
    """19 Nov 2026: at 0.02 m a point and full precision the trail was about 25 KB of each state reply."""
    from arknav import helm as helm_mod
    h = helm_mod.Helm()
    h.set_input(1.0, 0.0, 0.0)
    for i in range(300):
        h.set_input(1.0, 0.0, i * 0.1)
        h.tick(i * 0.1, 0.1)
    snap = h.snapshot(30.0)
    assert len(h.track) > 5
    steps = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(h.track, h.track[1:])]
    assert min(steps) > helm_mod.TRACK_STEP_M
    assert all(round(x, 2) == x and round(y, 2) == y for x, y in snap["track"])
