"""Water physics model for the ARK vessel.

Used both as the simulator and as the rover's physics layer, so it stays pure:
step() takes dt from the caller and keeps no clock, no sleeps, no threads.
Nothing in here may import the rover driver.

Units are SI: metres, seconds, radians. The frame is local and flat, with +x
east and +y north, so heading is radians counterclockwise from east and a
positive yaw rate turns left. frames.py converts to the compass degrees and
lat/lon the rest of ARK uses.
"""

import math
from dataclasses import dataclass


def _clamp(value, lo, hi):
    return max(lo, min(hi, value))


@dataclass
class VesselState:
    x: float = 0.0        # metres east of the origin
    y: float = 0.0        # metres north of the origin
    heading: float = 0.0  # radians, counterclockwise from east, unwrapped
    v: float = 0.0        # forward speed, m/s
    r: float = 0.0        # yaw rate, rad/s, positive turning left


@dataclass
class CommandPacket:
    seq: int
    t: float
    thrust: float  # -1..1, negative is astern
    steer: float   # -1..1, positive turns counterclockwise

    def __post_init__(self):
        self.thrust = _clamp(float(self.thrust), -1.0, 1.0)
        self.steer = _clamp(float(self.steer), -1.0, 1.0)


@dataclass
class VesselParams:
    mass: float = 2.0      # kg, UNCONFIRMED, see OPEN_ITEMS.md
    drag: float = 2.0      # N per m/s, UNCONFIRMED, see OPEN_ITEMS.md
    k_thrust: float = 1.0  # N at full thrust, UNCONFIRMED, see OPEN_ITEMS.md
    T: float = 1.5         # s, UNCONFIRMED, see OPEN_ITEMS.md
    K: float = 0.8         # rad/s at full steer and v_max, UNCONFIRMED, see OPEN_ITEMS.md
    v_max: float = 0.5     # m/s, UNCONFIRMED, see OPEN_ITEMS.md


def step(state: VesselState, cmd: CommandPacket, dt: float, params: VesselParams) -> VesselState:
    """Advance the vessel by dt seconds with forward Euler.

    Surge:  dv/dt = (k_thrust*thrust - drag*v) / mass
    Yaw:    T*dr/dt + r = K*steer*(v/v_max)   (first order Nomoto)
    """
    if dt <= 0:
        raise ValueError("dt must be positive")

    dv = (params.k_thrust * cmd.thrust - params.drag * state.v) / params.mass
    dr = (params.K * cmd.steer * (state.v / params.v_max) - state.r) / params.T

    return VesselState(
        x=state.x + state.v * math.cos(state.heading) * dt,
        y=state.y + state.v * math.sin(state.heading) * dt,
        heading=state.heading + state.r * dt,
        v=state.v + dv * dt,
        r=state.r + dr * dt,
    )
