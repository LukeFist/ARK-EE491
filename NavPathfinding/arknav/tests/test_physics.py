from arknav.physics import CommandPacket, VesselParams, VesselState, step

DT = 0.1


def test_coast_down():
    params = VesselParams()
    state = VesselState()
    for i in range(round(10.0 / DT)):
        state = step(state, CommandPacket(seq=i, t=i * DT, thrust=1.0, steer=0.0), DT, params)
    assert state.v > 0

    speeds = [state.v]
    for i in range(round(30.0 / DT)):
        state = step(state, CommandPacket(seq=i, t=i * DT, thrust=0.0, steer=0.0), DT, params)
        speeds.append(state.v)

    assert speeds[1] > 0, "speed dropped to zero in one step"
    assert all(v >= 0 for v in speeds), "speed went negative"
    assert all(b < a for a, b in zip(speeds, speeds[1:])), "speed did not decay monotonically"
    assert speeds[-1] < 0.01 * speeds[0], "speed did not decay toward zero"


def test_steer_at_zero_speed_does_not_turn():
    params = VesselParams()
    state = VesselState()
    for i in range(100):
        state = step(state, CommandPacket(seq=i, t=i * DT, thrust=0.0, steer=1.0), DT, params)
    assert state.r == 0.0
    assert state.heading == 0.0
    assert (state.x, state.y) == (0.0, 0.0)


def test_packet_values_are_clamped():
    high = CommandPacket(seq=1, t=0.0, thrust=5.0, steer=3.0)
    assert (high.thrust, high.steer) == (1.0, 1.0)

    low = CommandPacket(seq=2, t=0.0, thrust=-2.0, steer=-4.0)
    assert (low.thrust, low.steer) == (-1.0, -1.0)

    ok = CommandPacket(seq=3, t=0.0, thrust=0.4, steer=-0.25)
    assert (ok.thrust, ok.steer) == (0.4, -0.25)


def test_clamped_packet_drives_like_the_limit():
    params = VesselParams()
    start = VesselState(v=1.0)
    over = step(start, CommandPacket(seq=1, t=0.0, thrust=9.0, steer=9.0), DT, params)
    limit = step(start, CommandPacket(seq=1, t=0.0, thrust=1.0, steer=1.0), DT, params)
    assert over == limit


def test_astern_thrust_moves_backwards():
    params = VesselParams()
    state = VesselState()
    for i in range(100):
        state = step(state, CommandPacket(seq=i, t=i * DT, thrust=-1.0, steer=0.0), DT, params)
    assert state.v < 0.0 and state.x < 0.0
