import json
import math
import urllib.request

import pytest

from arknav import mission as missions
from arknav.frames import latlon_to_local, local_to_latlon
from arknav.guidance import range_bearing, wrap180
from arknav.helm import Helm, Station, serve
from arknav.rover import DryLink, Rover
from arknav.vision import Detection, VisionParams, VisionSource

DT = 0.1


class Inbox:
    def __init__(self):
        self.items = []

    def put(self, got, dets):
        self.items.append((got, 100.0 + got, 1, dets))

    def pop(self):
        out, self.items = self.items, []
        return out


class World:
    """The sim helm with a camera that sees a capsule placed on the map (40 deg each side, 3 m)."""

    def __init__(self, capsule=None, fov_deg=40.0, range_m=3.0):
        self.clock = [0.0]
        self.inbox = Inbox()
        self.vision = VisionSource(self.inbox, VisionParams(), wall=lambda: 100.0 + self.clock[0],
                                   mono=lambda: self.clock[0])
        self.st = Station(Rover(DryLink()), Helm(), vision=self.vision)
        self.capsule = capsule          # (x, y) metres on the map, or None
        self.fov, self.range = fov_deg, range_m
        self.camera_on = True
        self.phases = []

    def frame(self):
        if not self.camera_on:
            return
        dets = []
        if self.capsule is not None:
            p = self.st.helm.pose()
            dx, dy = self.capsule[0] - p.x, self.capsule[1] - p.y
            rng = math.hypot(dx, dy)
            hdg = math.degrees(math.atan2(math.cos(p.heading), math.sin(p.heading)))
            rel = wrap180(math.degrees(math.atan2(dx, dy)) - hdg)
            if rng <= self.range and abs(rel) <= self.fov:
                dets.append(Detection("capsule", rel, rng, 0.9, 100.0 + self.clock[0]))
        self.inbox.put(self.clock[0], dets)

    def run(self, seconds, until=None):
        for _ in range(round(seconds / DT)):
            self.clock[0] += DT
            self.frame()
            self.st.tick(self.clock[0], DT)
            ph = self.st.mission.phase
            if not self.phases or self.phases[-1] != ph:
                self.phases.append(ph)
            if until and until():
                return True
        return False

    def latlon(self, x, y):
        return local_to_latlon(x, y, *self.st.helm.origin)

    def xy(self):
        p = self.st.helm.pose()
        return p.x, p.y


def test_orbit_route_is_clockwise_round_the_centre():
    c = (38.0, -84.5)
    pts = orbit_pts = missions.orbit_route(c, 10.0, 8, start=(38.0 + 10 / 111320.0, -84.5))
    bearings = [range_bearing(*c, *p)[1] for p in pts]
    assert all(abs(range_bearing(*c, *p)[0] - 10.0) < 0.05 for p in pts)
    assert bearings[0] == pytest.approx(45.0, abs=0.5)      # the next point round from north
    steps = [wrap180(b - a) for a, b in zip(bearings, bearings[1:])]
    assert all(s == pytest.approx(45.0, abs=0.5) for s in steps)
    assert len(orbit_pts) == 8


def test_expanding_square_reaches_the_radius():
    c = (38.0, -84.5)
    pts = missions.expanding_square(c, 2.0, 6.0)
    legs = [range_bearing(*a, *b) for a, b in zip(pts, pts[1:])]
    assert pts[0] == c
    assert [round(d) for d, _ in legs] == [2, 2, 4, 4, 6, 6, 8, 8, 10, 10, 12, 12]   # 6 m out on every side
    assert [round(b) % 360 for _, b in legs] == [0, 90, 180, 270] * 3


def test_whole_mission_on_the_floor_sim():
    w = World()
    drop = w.latlon(0.0, 3.0)
    assert w.st.start_mission(drop) is None
    assert w.run(60, lambda: w.st.mission.phase == missions.ORBIT)
    assert w.run(90, lambda: w.st.mission.laps >= 1)          # at least one full circle
    w.capsule = (1.5, 4.0)                                      # comes down off to one side
    assert w.st.mission_event(w.clock[0], "dropped") is None
    assert w.st.mission.phase == missions.SEARCH
    assert w.run(120, lambda: w.st.mission.phase == missions.HANDOFF)
    x, y = w.xy()
    assert abs(math.hypot(w.capsule[0] - x, w.capsule[1] - y) - w.st.approach.params.standoff_m) < 0.25
    assert w.st.helm.command.speed_request == "stop"
    w.capsule = None                                            # lifted aboard
    assert w.st.mission_event(w.clock[0], "aboard") is None
    assert w.run(60, lambda: w.st.mission.phase == missions.ARRIVED)
    assert math.hypot(*w.xy()) < 0.5
    assert w.phases == [missions.TRANSIT, missions.ORBIT, missions.SEARCH, missions.APPROACH,
                        missions.HANDOFF, missions.RETURN, missions.ARRIVED]
    assert w.st.helm.latched is None


def test_capsule_seen_in_transit_does_not_divert_then_is_looked_for_at_the_drop_point():
    w = World(capsule=(0.5, 1.5))
    w.st.start_mission(w.latlon(0.0, 3.0))
    assert w.run(60, lambda: w.st.mission.phase != missions.TRANSIT)
    texts = [a["text"] for a in w.st.helm.monitor.alerts]
    assert "capsule seen in transit; carrying on to the drop point" in texts
    assert "at the drop point: going to look where the capsule was seen in transit" in texts
    assert w.phases == [missions.TRANSIT, missions.APPROACH]   # the transit reached the drop point first
    assert w.run(60, lambda: w.st.mission.phase == missions.HANDOFF)
    assert missions.ORBIT not in w.phases


def test_capsule_seen_in_transit_but_gone_orbits_after_the_look():
    w = World(capsule=(0.5, 1.5))
    w.st.start_mission(w.latlon(0.0, 3.0))
    assert w.run(60, lambda: w.st.mission.capsule_logged)
    w.capsule = None                                            # taken away before the drop point
    assert w.run(120, lambda: w.st.mission.phase == missions.ORBIT)
    texts = [a["text"] for a in w.st.helm.monitor.alerts]
    assert "at the capsule's last position: looking for it" in texts
    assert "nothing where the capsule was seen in transit: orbiting the drop point" in texts
    assert missions.SEARCH not in w.phases and w.st.helm.latched is None


def test_capsule_seen_while_orbiting_starts_the_approach():
    w = World()
    w.st.start_mission(w.latlon(0.0, 3.0))
    assert w.run(60, lambda: w.st.mission.phase == missions.ORBIT)
    w.capsule = (0.0, 3.0)                                      # in the middle of the circle
    assert w.run(60, lambda: w.st.mission.phase in (missions.APPROACH, missions.HANDOFF))


def test_lost_track_searches_where_it_was_last_seen_without_a_latch():
    w = World(range_m=4.0)
    w.st.start_mission(w.latlon(0.0, 2.0))
    assert w.run(60, lambda: w.st.mission.phase == missions.ORBIT)
    w.capsule = (0.0, 5.5)                                      # outside the circle: a few metres to approach
    assert w.run(90, lambda: w.st.mission.phase == missions.APPROACH)
    w.capsule = None                                            # it drifts out of sight
    assert w.run(15, lambda: w.st.mission.phase == missions.SEARCH)
    assert w.st.helm.latched is None
    c = latlon_to_local(*w.st.mission.search_centre, *w.st.helm.origin)
    assert math.hypot(c[0] - 0.0, c[1] - 5.5) < 0.5


def test_vision_silent_during_the_approach_still_latches():
    w = World()
    w.st.start_mission(w.latlon(0.0, 2.0))
    assert w.run(60, lambda: w.st.mission.phase == missions.ORBIT)
    w.capsule = (0.0, 5.5)
    assert w.run(90, lambda: w.st.mission.phase == missions.APPROACH)
    w.camera_on = False
    w.run(2)
    assert w.st.helm.latched == "vision silent"
    w.camera_on = True
    w.st.helm.resume(w.clock[0])                               # resume picks the mission back up
    assert w.run(120, lambda: w.st.mission.phase in (missions.APPROACH, missions.HANDOFF))


def test_manual_override_pauses_and_override_off_carries_on():
    w = World()
    w.st.start_mission(w.latlon(0.0, 4.0))
    w.run(3)
    w.st.helm.set_input(0.0, 0.0, w.clock[0])
    w.run(3)
    assert w.st.mission.phase == missions.TRANSIT and w.st.helm.mode == "manual"
    assert w.st.helm.override_off()
    assert w.run(60, lambda: w.st.mission.phase == missions.ORBIT)


def test_events_are_checked():
    w = World()
    assert w.st.mission_event(0.0, "dropped") == "no mission running"
    w.st.start_mission(w.latlon(0.0, 3.0))
    assert w.st.mission_event(0.0, "jump") == "event must be dropped, aboard or cancel"
    assert w.st.mission_event(0.0, "aboard") is None
    assert w.st.mission.phase == missions.RETURN
    assert w.st.mission_event(0.0, "dropped") == "capsule already found (return)"
    assert w.st.mission_event(0.0, "cancel") is None
    assert not w.st.mission.active and w.st.helm.guidance.target is None


def test_dropped_with_a_position_searches_there():
    w = World()
    w.st.start_mission(w.latlon(0.0, 3.0))
    where = w.latlon(2.0, 2.0)
    w.st.mission_event(0.0, "dropped", where)
    assert w.st.mission.search_centre == pytest.approx(where)


@pytest.fixture
def server():
    st = Station(Rover(DryLink()), Helm())
    srv = serve(st, 0)
    import threading
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield st, f"http://127.0.0.1:{srv.server_address[1]}"
    st.running = False
    srv.shutdown()


def post(url, body):
    req = urllib.request.Request(url, json.dumps(body).encode(), {"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=2) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_api_mission(server):
    st, base = server
    lat, lon = st.helm.fix().lat, st.helm.fix().lon
    assert post(base + "/api/mission", {"event": "start"})[0] == 400
    assert post(base + "/api/mission", {"event": "aboard"}) == (409, {"error": "no mission running"})
    code, body = post(base + "/api/mission", {"event": "start", "drop": {"lat": lat + 3e-5, "lon": lon}})
    assert code == 200 and body["phase"] == "transit"
    assert post(base + "/api/mission", {"event": "dropped", "lat": "x"})[0] == 400
    assert post(base + "/api/mission", {"event": "dropped"}) == (200, {"ok": True, "phase": "search"})
    with urllib.request.urlopen(base + "/api/state", timeout=2) as r:
        s = json.loads(r.read())
    assert s["mission"]["phase"] == "search" and s["ais"]["targets"] == []
    assert post(base + "/api/mission", {"event": "cancel"}) == (200, {"ok": True, "phase": None})
