"""The vessel side: turns a NavCommand into motion.

Not Navigation. On the boat this is the partner team's job, and nothing in
arknav is ever sent there except the NavCommand. In this project two
stand ins fill the role: SimVessel here, which follows heading commands with
the physics.py hull, and RoverVessel in rover.py. Both return the forward
speed (m/s) and yaw rate (rad/s, positive left) for this tick.

What SLOW and CRUISE mean as numbers lives here and in rover.py, never in
the NavCommand.
"""

import math
from dataclasses import dataclass

from arknav.guidance import CRUISE, MANUAL, SLOW, STOPPED
from arknav.physics import CommandPacket, VesselParams, VesselState, step


@dataclass
class HelmParams:
    """How the simulated helmsman steers. Every number UNCONFIRMED, see OPEN_ITEMS.md."""
    cruise_thrust: float = 1.0
    slow_thrust: float = 0.3
    turn_thrust: float = 0.4     # while the heading error is past turn_error_deg
    turn_error_deg: float = 60.0
    kp: float = 1.5              # steer per radian of heading error
    kd: float = 1.0              # steer per rad/s of yaw rate, damps overshoot


class SimVessel:
    """A simulated boat: a helmsman holding the commanded heading, on the physics.py hull."""

    kind = "sim"

    def __init__(self, params=None, helm=None, heading=0.0):
        self.params = params or VesselParams()
        self.helm = helm or HelmParams()
        self.phase = "idle"
        self.thrust = 0.0
        self.steer = 0.0
        self.seq = 0
        self.reset(heading)

    def reset(self, heading=0.0):
        self.state = VesselState(heading=heading)

    def halt(self):
        """Safety stop: halts at once, not like a boat, and keeps position."""
        s = self.state
        self.state = VesselState(x=s.x, y=s.y, heading=s.heading)

    def follow(self, cmd, fix, dt):
        h = self.helm
        if cmd.mode == STOPPED:
            self.halt()
            thrust = steer = 0.0
            self.phase = "stopped"
        elif cmd.mode == MANUAL:
            d = cmd.drive or {"thrust": 0.0, "steer": 0.0}
            thrust, steer = d["thrust"], d["steer"]
            self.phase = "manual"
        elif cmd.speed_request not in (SLOW, CRUISE) or cmd.heading_error_deg is None:
            thrust = steer = 0.0
            self.phase = "idle"
        else:
            err = cmd.heading_error_deg
            # Heading error is clockwise, steer is counterclockwise: flip the sign.
            # The yaw rate term eases off while the boat is already swinging.
            steer = h.kp * math.radians(-err) - h.kd * self.state.r
            if abs(err) > h.turn_error_deg:
                thrust = h.turn_thrust
            else:
                thrust = h.slow_thrust if cmd.speed_request == SLOW else h.cruise_thrust
            self.phase = "steering"
        packet = CommandPacket(seq=self.seq, t=0.0, thrust=thrust, steer=steer)   # clamps
        self.thrust, self.steer = packet.thrust, packet.steer
        self.seq += 1
        if cmd.mode != STOPPED:
            self.state = step(self.state, packet, dt, self.params)
        return self.state.v, self.state.r
