"""
models.py - Data structures representing the boat's state.
These get populated by the comms layer and consumed by the GUI.
"""

from dataclasses import dataclass, field
from datetime import datetime
from typing import List, Optional
from enum import Enum


class AlertLevel(Enum):
    INFO = "INFO"
    WARNING = "WARNING"
    CRITICAL = "CRITICAL"


class SystemStatus(Enum):
    DISCONNECTED = "Disconnected"
    CONNECTED = "Connected"
    MANUAL_OVERRIDE = "Manual Override"
    AUTONOMOUS = "Autonomous"


@dataclass
class GPSCoordinate:
    latitude: float = 0.0
    longitude: float = 0.0

    def __str__(self):
        return f"{self.latitude:.6f}, {self.longitude:.6f}"


@dataclass
class MapEntry:
    """One entry from CLDP's merged obstacle_map (AIS + vision + injected)."""
    source: str          # "ais" | "vision" | "injected" | "beacon"
    object_class: str    # "vessel" | "obstacle" | "capsule"
    latitude: float
    longitude: float
    heading: float = 0.0
    speed_kts: float = 0.0
    mmsi: str = ""
    last_updated: Optional[datetime] = None


@dataclass
class BoatState:
    # Navigation
    position: GPSCoordinate = field(default_factory=GPSCoordinate)
    heading: float = 0.0            # degrees (0-360), where the bow points
    course: float = 0.0             # degrees (0-360), course over ground (L4's cog_deg) — tracked, not yet shown in the UI
    speed: float = 0.0              # knots (as provided by CLDP)
    target: Optional[GPSCoordinate] = None

    # System
    battery: float = 100.0         # percent (hardware telemetry — not yet wired)
    status: SystemStatus = SystemStatus.DISCONNECTED
    manual_override: bool = False
    active_mode: str = "unknown"    # CLDP active_mode string

    # Safety flags
    obstacle_detected: bool = False
    route_deviation: bool = False
    capsule_detected: bool = False
    gps_valid: bool = True       # position/speed/course — needs a GPS fix
    heading_valid: bool = True   # heading comes from the compass, not the GPS fix

    # Helm link (NavPathfinding/arknav/API.md /api/state) — the real,
    # server-reported latch state. Not a locally-guessed toggle: the helm
    # can latch on its own (e.g. "heartbeat lost"), so the GUI must follow
    # this rather than track stop/resume itself.
    helm_latched: bool = False
    helm_latch_reason: Optional[str] = None

    # Nav feedback — populated from nav_feedback.json written by NavPathfinding
    mission_phase: str = "unknown"
    cross_track_error_m: float = 0.0
    nav_connected: bool = False   # True when nav_feedback.json is fresh (<3 s old)

    # Nav overlay context for map rendering (orbit circle, track arc, handoff zone)
    point_nemo: Optional[GPSCoordinate] = None
    orbit_radius_m: float = 0.0
    search_radius_m: Optional[float] = None   # non-None only when phase == SEARCH
    handoff_dist_m: float = 50.0
    nav_target_gps: Optional[GPSCoordinate] = None

    # Merged obstacle map from CLDP (AIS + vision + operator-injected vessels)
    obstacle_map: List[MapEntry] = field(default_factory=list)
    ais_status: str = "none"

    # Planner output from CLDP: waypoints from own_position to the active
    # target, routed around obstacle safety circles. Drawn as a polyline.
    planned_path: List[GPSCoordinate] = field(default_factory=list)
