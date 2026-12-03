import math

from arknav.approach import FLOOR_MEMORY, HANDOFF, ROVER_MEMORY, Approach, ApproachParams, CapsuleMemory, standoff_point
from arknav.guidance import AUTO, CRUISE, SLOW, STOP, NavCommand
from arknav.helm import Helm, Station
from arknav.rover import DryLink, Rover, RoverVessel
from arknav.vision import Capsule, Detection, Sighting, VisionParams, VisionSource


class Inbox:
    def __init__(self):
        self.items = []

    def put(self, got, dets):
        self.items.append((got, 100.0 + got, 1, dets))

    def pop(self):
        out, self.items = self.items, []
        return out


def test_standoff_point_on_the_line():
    assert standoff_point(0, 0, 0, 2.0, 0.5) == (0.0, 1.5)
    assert standoff_point(0, 0, 0, 0.4, 0.5) is None


def capsule_at(x, y, now, rng, brg):
    s = Sighting(now, x, y, rng, brg, 0.9)
    return Capsule(x=x, y=y, n=5, spread_m=0.0, last_t=now, last=s, best_confidence=0.9)


def test_heading_is_camera_bearing_not_map_point():
    a = Approach(ApproachParams(standoff_m=0.5))
    a.start()
    # map track straight ahead, but the camera sees it 10 deg to starboard right now
    heading, speed = a.steer(10.0, 0, 0, capsule_at(0.0, 3.0, 10.0, 3.0, 10.0))
    assert heading == 10.0 and speed == CRUISE


def test_slow_then_handoff_then_rearm():
    a = Approach(ApproachParams(standoff_m=0.5, slow_m=0.6, rearm_m=0.3))
    a.start()
    assert a.steer(0, 0, 0, capsule_at(0, 1.0, 0, 1.0, 0))[1] == SLOW
    assert a.steer(0, 0, 0, capsule_at(0, 0.45, 0, 0.45, 0)) == (0, STOP) and a.state == HANDOFF
    assert a.steer(0, 0, 0, capsule_at(0, 0.7, 0, 0.7, 0))[1] == STOP          # inside the rearm band
    assert a.steer(0, 0, 0, capsule_at(0, 0.9, 0, 0.9, 0))[1] == SLOW and a.state == "approach"


def test_stale_sighting_uses_the_track():
    a = Approach()
    a.start()
    c = capsule_at(3.0, 0.0, 0.0, 9.0, 123.0)      # newest sighting is 2 s old
    heading, _ = a.steer(2.0, 0, 0, c)
    assert abs(heading - 90.0) < 1e-9


def test_rover_faces_heading_while_stopped():
    v = RoverVessel()

    class F:
        yaw_rate = 0.0
    out_v, out_r = v.follow(NavCommand(AUTO, STOP, 30.0, 30.0), F(), 0.1)
    assert out_v == 0.0 and v.phase == "facing" and out_r != 0.0
    assert v.follow(NavCommand(AUTO, STOP), F(), 0.1) == (0.0, 0.0)            # no heading: idle


def make_station():
    clock = [0.0]
    inbox = Inbox()
    vision = VisionSource(inbox, VisionParams(track_min=1), wall=lambda: 100.0 + clock[0],
                          mono=lambda: clock[0])
    return Station(Rover(DryLink()), Helm(), vision=vision), inbox, clock


def see(inbox, clock, rng, brg=0.0):
    inbox.put(clock[0], [Detection("capsule", brg, rng, 0.9, 100.0 + clock[0])])


def see_fixed(st, inbox, clock, cx, cy):
    p = st.helm.pose()
    rng = math.hypot(cx - p.x, cy - p.y)
    brg = math.degrees(math.atan2(cx - p.x, cy - p.y))
    hdg = math.degrees(math.atan2(math.cos(p.heading), math.sin(p.heading)))
    see(inbox, clock, rng, (brg - hdg + 180) % 360 - 180)


def test_drives_to_standoff_facing_it():
    st, inbox, clock = make_station()
    see(inbox, clock, 2.0, 20.0)
    st.tick(clock[0], 0.1)
    c = st.vision.last.capsule
    cx, cy = c.x, c.y
    assert st.start_approach(clock[0], 0.5) is None
    for _ in range(600):
        clock[0] += 0.1
        see_fixed(st, inbox, clock, cx, cy)
        st.tick(clock[0], 0.1)
        if st.approach.state == HANDOFF:
            break
    assert st.approach.state == HANDOFF
    p = st.helm.pose()
    assert abs(math.hypot(cx - p.x, cy - p.y) - 0.5) < 0.2
    assert st.helm.command.speed_request == STOP


def test_capsule_lost_stops_only_after_looking_where_it_was():
    st, inbox, clock = make_station()
    see(inbox, clock, 8.0)
    st.tick(clock[0], 0.1)
    st.start_approach(clock[0])
    for _ in range(600):
        clock[0] += 0.1
        inbox.put(clock[0], [])
        st.tick(clock[0], 0.1)
        if st.helm.latched:
            break
    assert st.helm.latched == "capsule lost" and st.approach.state is None
    codes = [a["code"] for a in st.helm.monitor.alerts]
    assert codes.index("capsule_recall") < codes.index("capsule_look") < codes.index("capsule_lost")
    p = st.helm.pose()
    assert math.hypot(p.x, p.y - 8.0) <= FLOOR_MEMORY.look_m + 0.3     # it went and looked from close by


def test_out_of_sight_heads_for_the_spot_and_looks():
    a = Approach()
    a.start()
    mem = ROVER_MEMORY
    assert a.recall(0.0, 12.0, 30.0, 0.0, mem) == (30.0, CRUISE) and a.mode == "recall"
    assert a.recall(1.0, 4.0, 30.0, 0.0, mem) == (30.0, STOP) and a.mode == "look"   # turning to face it
    assert a.look_since is None
    assert a.recall(2.0, 4.0, 30.0, 25.0, mem) == (30.0, STOP) and a.look_since == 2.0
    assert a.recall(2.0 + mem.look_s - 0.1, 4.0, 30.0, 30.0, mem) == (30.0, STOP)
    assert a.recall(2.0 + mem.look_s, 4.0, 30.0, 30.0, mem) is None                 # looked, nothing: lost
    assert a.in_sight() and a.mode is None


def test_memory_ages_and_freshness():
    m = CapsuleMemory(ROVER_MEMORY)
    assert not m.known and not m.fresh(0.0) and m.age(0.0) is None
    m.update(None)
    assert not m.known
    c = capsule_at(1.0, 2.0, 10.0, 2.2, 27.0)
    c.bx, c.by = 1.0, 2.0
    m.update(c)
    assert m.seen(10.5) and m.fresh(10.5) and m.age(10.5) == 0.5
    assert not m.seen(11.5) and m.fresh(11.5)
    assert m.fresh(10.0 + ROVER_MEMORY.keep_s) and not m.fresh(10.1 + ROVER_MEMORY.keep_s)
    assert ROVER_MEMORY.keep_s >= 60.0
    m.update(None)                                    # no track this tick: the memory stays
    assert m.known and m.range_bearing(1.0, 0.0) == (2.0, 0.0)
    m.clear()
    assert not m.known


def test_vision_silent_stops():
    st, inbox, clock = make_station()
    see(inbox, clock, 2.0)
    st.tick(clock[0], 0.1)
    st.start_approach(clock[0])
    for _ in range(15):
        clock[0] += 0.1
        st.tick(clock[0], 0.1)
    assert st.helm.latched == "vision silent" and st.helm.homing is None


def test_manual_input_ends_approach():
    st, inbox, clock = make_station()
    see(inbox, clock, 2.0)
    st.tick(clock[0], 0.1)
    st.start_approach(clock[0])
    st.helm.set_input(0.0, 0.0, clock[0])
    clock[0] += 0.1
    see(inbox, clock, 2.0)
    st.tick(clock[0], 0.1)
    assert st.approach.state is None and st.approach.reason == "manual" and st.helm.homing is None


def test_needs_a_track():
    st, inbox, clock = make_station()
    inbox.put(clock[0], [])
    st.tick(clock[0], 0.1)
    assert st.start_approach(clock[0]) == "no capsule track"


def test_standoff_kept_between_approaches():
    st, inbox, clock = make_station()
    see(inbox, clock, 2.0)
    st.tick(clock[0], 0.1)
    st.start_approach(clock[0], 0.0)
    st.start_approach(clock[0])
    assert st.approach.params.standoff_m == 0.0
