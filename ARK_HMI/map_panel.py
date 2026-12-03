"""
map_panel.py — Tactical map for the ARK HMI.

A lightweight QPainter-based widget. No external tiles, no QtWebEngine — just
a radar-style top-down view centered on the boat, with:

  - own vessel         (yellow triangle, pointing along heading)
  - KRUPS target       (yellow star)
  - AIS vessels        (cyan circle)
  - Vision obstacles   (red X)
  - Injected vessels   (magenta ring — operator-placed via mouse click)
  - Range rings every 100 m, compass N/E/S/W

Interaction:
  - Left-click anywhere         → inject a simulated AIS vessel at that lat/lon
  - Right-click / "Clear" btn   → remove all injections (handled in gui.py)
  - Mouse wheel                 → zoom in/out (changes metres-per-pixel)
"""

from __future__ import annotations

import math
from datetime import datetime, timezone
from typing import List

from PyQt5.QtCore    import Qt, QPointF, QSize
from PyQt5.QtGui     import QPainter, QPainterPath, QPen, QBrush, QColor, QFont, QFontDatabase, QPolygonF, QPixmap
from PyQt5.QtWidgets import QWidget, QSizePolicy

from models import BoatState, MapEntry


_MONO_FAMILY: str | None = None


def _mono_family() -> str:
    """First available monospace family. Cached — QFontDatabase() is cheap
    but not free, and this is called on every paint."""
    global _MONO_FAMILY
    if _MONO_FAMILY is not None:
        return _MONO_FAMILY
    available = set(QFontDatabase().families())
    for fam in ("JetBrains Mono", "Menlo", "Consolas",
                "DejaVu Sans Mono", "Liberation Mono", "Courier New"):
        if fam in available:
            _MONO_FAMILY = fam
            return fam
    _MONO_FAMILY = "monospace"
    return _MONO_FAMILY


# Approximate metres per degree latitude. Good to ~0.3% across the globe —
# sufficient for a tactical map that spans hundreds of metres, not thousands
# of km. For a mission radius of a few km this is indistinguishable from a
# full geodesic calculation.
_METRES_PER_DEG_LAT = 111_320.0


class MapPanel(QWidget):

    # --- Visual constants ---
    _BG          = QColor(15, 20, 25)
    _GRID        = QColor(40, 70, 50)
    _GRID_MAJOR  = QColor(60, 110, 80)
    _TEXT        = QColor(160, 200, 180)
    _OWN         = QColor(255, 235, 80)
    _TARGET      = QColor(255, 200, 60)
    _AIS         = QColor(80, 200, 230)
    _VISION      = QColor(240, 80, 80)
    _INJECTED    = QColor(220, 80, 220)
    _CAPSULE     = QColor(120, 240, 120)
    _PATH        = QColor(120, 240, 160)
    # Nav overlay colours (match nav_main.py curses palette intent)
    _NEMO        = QColor(100, 220, 245)  # bright cyan  — Point Nemo ⊕ marker
    _ORBIT_RING  = QColor(50,  100, 140)  # dim steel-blue — orbit circle
    _SEARCH_RING = QColor(50,  140,  90)  # dim green — expanding search spiral
    _HANDOFF_ZN  = QColor(180, 160,  50)  # dim amber — handoff approach zone
    _TRACK       = QColor(225, 130,  40)  # orange — intended track arc / line

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMinimumSize(360, 280)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.ClickFocus)

        self._state: BoatState | None = None

        # View: metres per pixel. Starts at 2.0 → ~1 km across a 500-px wide map.
        self._mpp = 2.0

        # Last cursor position, used for the "click → lat/lon" preview label.
        self._cursor_lat: float | None = None
        self._cursor_lon: float | None = None

        # Background layer cache — grid, range rings, compass labels. These
        # only change on resize or zoom, so we render them into a pixmap
        # and blit it on every repaint instead of redrawing ~50+ primitives
        # with antialiasing on from scratch.
        self._bg_pixmap: QPixmap | None = None
        self._bg_mpp: float | None = None
        self._bg_size: QSize | None = None

    # ------------------------------------------------------------------
    # External API
    # ------------------------------------------------------------------

    def set_state(self, state: BoatState) -> None:
        self._state = state
        self.update()  # schedule a repaint

    # ------------------------------------------------------------------
    # Geodesy helpers
    # ------------------------------------------------------------------

    def _metres_per_deg_lon(self, lat_deg: float) -> float:
        return _METRES_PER_DEG_LAT * math.cos(math.radians(lat_deg))

    def _latlon_to_pixel(self, lat: float, lon: float) -> QPointF:
        """Project a lat/lon to screen pixels, centred on the own vessel."""
        assert self._state is not None
        own = self._state.position
        dy_m = (lat - own.latitude)  * _METRES_PER_DEG_LAT
        dx_m = (lon - own.longitude) * self._metres_per_deg_lon(own.latitude)
        cx = self.width()  / 2.0
        cy = self.height() / 2.0
        return QPointF(cx + dx_m / self._mpp, cy - dy_m / self._mpp)

    def _pixel_to_latlon(self, px: float, py: float) -> tuple[float, float]:
        own = (self._state.position if self._state is not None
               else type("P", (), {"latitude": 0.0, "longitude": 0.0})())
        cx = self.width()  / 2.0
        cy = self.height() / 2.0
        dx_m =  (px - cx) * self._mpp
        dy_m = -(py - cy) * self._mpp
        lat = own.latitude  + dy_m / _METRES_PER_DEG_LAT
        lon = own.longitude + dx_m / self._metres_per_deg_lon(own.latitude)
        return lat, lon

    # ------------------------------------------------------------------
    # Input handling
    # ------------------------------------------------------------------

    def mouseMoveEvent(self, ev):
        if self._state is not None and self._state.position.latitude != 0.0:
            self._cursor_lat, self._cursor_lon = self._pixel_to_latlon(ev.x(), ev.y())
            self.update()
        super().mouseMoveEvent(ev)

    def wheelEvent(self, ev):
        # Zoom: positive delta = zoom in (fewer metres per pixel).
        factor = 0.85 if ev.angleDelta().y() > 0 else 1.18
        self._mpp = max(0.2, min(50.0, self._mpp * factor))
        self._bg_pixmap = None  # invalidate cached background
        self.update()

    def resizeEvent(self, ev):
        self._bg_pixmap = None
        super().resizeEvent(ev)

    # ------------------------------------------------------------------
    # Rendering
    # ------------------------------------------------------------------

    def paintEvent(self, _ev):
        p = QPainter(self)

        # Background
        p.fillRect(self.rect(), self._BG)

        if self._state is None or self._state.position.latitude == 0.0:
            p.setRenderHint(QPainter.Antialiasing, True)
            self._draw_idle_text(p)
            return

        # World-space grid: position-dependent, drawn every frame.
        p.setRenderHint(QPainter.Antialiasing, False)
        self._draw_grid(p)

        # Cached range rings + compass (only invalidated on zoom/resize).
        self._ensure_background_cache()
        if self._bg_pixmap is not None:
            p.drawPixmap(0, 0, self._bg_pixmap)

        # Dynamic overlays need antialiasing to look crisp at small sizes.
        p.setRenderHint(QPainter.Antialiasing, True)
        self._draw_nav_overlays(p)   # orbit circle, track arc, handoff zone (below everything)
        self._draw_planned_path(p)
        self._draw_target(p)
        self._draw_obstacles(p)
        self._draw_own(p)
        self._draw_hud(p)

    def _ensure_background_cache(self) -> None:
        size = self.size()
        if (
            self._bg_pixmap is not None
            and self._bg_size == size
            and self._bg_mpp == self._mpp
        ):
            return
        pm = QPixmap(size)
        pm.fill(Qt.transparent)
        bp = QPainter(pm)
        bp.setRenderHint(QPainter.Antialiasing, False)
        self._draw_range_rings(bp)
        self._draw_compass(bp)
        bp.end()
        self._bg_pixmap = pm
        self._bg_size = size
        self._bg_mpp = self._mpp

    # ---- grid & rings ----

    def _draw_grid(self, p: QPainter) -> None:
        """World-space grid: lines at fixed lat/lon intervals projected to screen.
        The boat stays centred; lines scroll past as it moves."""
        if self._state is None or self._state.position.latitude == 0.0:
            return
        w, h = self.width(), self.height()
        own_lat = self._state.position.latitude
        own_lon = self._state.position.longitude
        cx, cy = w / 2.0, h / 2.0

        m_per_deg_lat = _METRES_PER_DEG_LAT
        m_per_deg_lon = self._metres_per_deg_lon(own_lat)

        # Grid spacing: same nice-step algorithm as range rings
        max_m = max(w, h) * self._mpp / 2.0
        grid_m = self._nice_step(max_m / 4.0)
        if grid_m <= 0 or m_per_deg_lon <= 0:
            return

        grid_dlat = grid_m / m_per_deg_lat
        grid_dlon = grid_m / m_per_deg_lon

        pen = QPen(self._GRID, 1, Qt.SolidLine)
        p.setPen(pen)

        # Latitude range visible on screen (with one extra step as margin)
        lat_half = (h / 2.0) * self._mpp / m_per_deg_lat + grid_dlat
        lat_first = math.floor((own_lat - lat_half) / grid_dlat) * grid_dlat
        lat = lat_first
        for _ in range(60):  # safety cap
            dy_m = (lat - own_lat) * m_per_deg_lat
            y = cy - dy_m / self._mpp
            if y > h + 1:
                break
            if y >= -1:
                p.drawLine(QPointF(0.0, y), QPointF(float(w), y))
            lat += grid_dlat

        # Longitude range visible on screen
        lon_half = (w / 2.0) * self._mpp / m_per_deg_lon + grid_dlon
        lon_first = math.floor((own_lon - lon_half) / grid_dlon) * grid_dlon
        lon = lon_first
        for _ in range(60):  # safety cap
            dx_m = (lon - own_lon) * m_per_deg_lon
            x = cx + dx_m / self._mpp
            if x > w + 1:
                break
            if x >= -1:
                p.drawLine(QPointF(x, 0.0), QPointF(x, float(h)))
            lon += grid_dlon

    def _draw_range_rings(self, p: QPainter) -> None:
        cx, cy = self.width() / 2.0, self.height() / 2.0
        pen = QPen(self._GRID_MAJOR, 1, Qt.DashLine)
        p.setPen(pen)

        # Pick a ring step that keeps the map uncluttered.
        max_radius_px = max(self.width(), self.height()) / 2.0
        ring_m = self._nice_step(max_radius_px * self._mpp / 4.0)
        if ring_m <= 0:
            return

        p.setFont(QFont(_mono_family(), 9))
        for k in range(1, 12):
            r_m = ring_m * k
            r_px = r_m / self._mpp
            if r_px > max_radius_px * 1.2:
                break
            p.drawEllipse(QPointF(cx, cy), r_px, r_px)
            label = f"{int(r_m)} m" if r_m < 1000 else f"{r_m/1000:.1f} km"
            p.setPen(QPen(self._TEXT))
            p.drawText(QPointF(cx + r_px + 2, cy - 2), label)
            p.setPen(pen)

    @staticmethod
    def _nice_step(raw: float) -> float:
        """Round an arbitrary metres value to a clean 1-2-5 step."""
        if raw <= 0:
            return 0.0
        exp = 10 ** math.floor(math.log10(raw))
        frac = raw / exp
        if   frac < 1.5: nice = 1
        elif frac < 3.5: nice = 2
        elif frac < 7.5: nice = 5
        else:            nice = 10
        return nice * exp

    def _draw_compass(self, p: QPainter) -> None:
        p.setPen(QPen(self._TEXT))
        p.setFont(QFont(_mono_family(), 10, QFont.Bold))
        margin = 6
        p.drawText(self.width() // 2 - 4, margin + 12, "N")
        p.drawText(self.width() // 2 - 4, self.height() - margin, "S")
        p.drawText(margin, self.height() // 2 + 4, "W")
        p.drawText(self.width() - margin - 10, self.height() // 2 + 4, "E")

    # ---- overlays ----

    def _draw_own(self, p: QPainter) -> None:
        cx, cy = self.width() / 2.0, self.height() / 2.0
        # Boat as a triangle pointing along heading (0 = north, clockwise).
        hdg = math.radians(self._state.heading)
        size = 10.0
        nose  = QPointF(cx + size * math.sin(hdg),        cy - size * math.cos(hdg))
        left  = QPointF(cx + size * math.sin(hdg + 2.4),  cy - size * math.cos(hdg + 2.4))
        right = QPointF(cx + size * math.sin(hdg - 2.4),  cy - size * math.cos(hdg - 2.4))

        p.setBrush(QBrush(self._OWN))
        p.setPen(QPen(self._OWN.darker(150), 1))
        p.drawPolygon(QPolygonF([nose, left, right]))

        # Heading ray
        ray_end = QPointF(cx + 40 * math.sin(hdg), cy - 40 * math.cos(hdg))
        p.setPen(QPen(self._OWN, 1, Qt.DashLine))
        p.drawLine(QPointF(cx, cy), ray_end)

    def _draw_planned_path(self, p: QPainter) -> None:
        path = getattr(self._state, "planned_path", None) or []
        if len(path) < 2:
            return
        pts = [self._latlon_to_pixel(wp.latitude, wp.longitude) for wp in path]

        p.setPen(QPen(self._PATH, 2, Qt.DashLine))
        p.setBrush(Qt.NoBrush)

        if len(pts) < 3:
            p.drawLine(pts[0], pts[1])
        else:
            # Centripetal Catmull-Rom (α=0.5) → cubic Bézier.
            # Phantom endpoints duplicate first/last so the curve passes through
            # every real waypoint. Centripetal parameterisation scales each tangent
            # by √(chord_length), preventing the loops/cusps that occur with uniform
            # Catmull-Rom when consecutive waypoints have very unequal spacing.
            ctrl = [pts[0]] + pts + [pts[-1]]

            def _chord(a: QPointF, b: QPointF) -> float:
                return max(math.hypot(b.x() - a.x(), b.y() - a.y()) ** 0.5, 1e-4)

            qp = QPainterPath(ctrl[1])
            for i in range(1, len(ctrl) - 2):
                p0, p1, p2, p3 = ctrl[i - 1], ctrl[i], ctrl[i + 1], ctrl[i + 2]
                d01 = _chord(p0, p1)
                d12 = _chord(p1, p2)
                d23 = _chord(p2, p3)
                cp1x = p1.x() + (p2.x() - p0.x()) * d12 / (6.0 * (d01 + d12))
                cp1y = p1.y() + (p2.y() - p0.y()) * d12 / (6.0 * (d01 + d12))
                cp2x = p2.x() - (p3.x() - p1.x()) * d12 / (6.0 * (d12 + d23))
                cp2y = p2.y() - (p3.y() - p1.y()) * d12 / (6.0 * (d12 + d23))
                qp.cubicTo(cp1x, cp1y, cp2x, cp2y, p2.x(), p2.y())
            p.drawPath(qp)

        # Waypoint dots (skip origin — that's the boat itself; skip last —
        # that's the target, which has its own marker).
        p.setBrush(QBrush(self._PATH))
        p.setPen(QPen(self._PATH.darker(160), 1))
        for pt in pts[1:-1]:
            p.drawEllipse(pt, 3, 3)

    def _draw_target(self, p: QPainter) -> None:
        if self._state.target is None:
            return
        pt = self._latlon_to_pixel(self._state.target.latitude,
                                   self._state.target.longitude)
        if not self._in_view(pt):
            self._draw_edge_marker(p, pt, self._TARGET)
            return
        p.setPen(QPen(self._TARGET, 2))
        p.setBrush(Qt.NoBrush)
        # Eight-point star made of two crossed lines + ring
        r = 7
        p.drawLine(QPointF(pt.x() - r, pt.y()), QPointF(pt.x() + r, pt.y()))
        p.drawLine(QPointF(pt.x(), pt.y() - r), QPointF(pt.x(), pt.y() + r))
        p.drawEllipse(pt, r - 2, r - 2)
        p.setPen(QPen(self._TEXT))
        p.drawText(QPointF(pt.x() + 10, pt.y() - 6), "TARGET")

    _KNOTS_TO_MPS = 0.514444

    def _dead_reckon(self, e: MapEntry) -> tuple:
        if e.last_updated is None or e.speed_kts <= 0.0 or math.isnan(e.heading):
            return e.latitude, e.longitude
        elapsed = (datetime.now(timezone.utc) - e.last_updated).total_seconds()
        elapsed = max(0.0, min(elapsed, 5.0))
        dist_m = e.speed_kts * self._KNOTS_TO_MPS * elapsed
        hdg = math.radians(e.heading)
        dlat = (dist_m * math.cos(hdg)) / 111_320.0
        dlon = (dist_m * math.sin(hdg)) / (111_320.0 * math.cos(math.radians(e.latitude)))
        return e.latitude + dlat, e.longitude + dlon

    def _draw_obstacles(self, p: QPainter) -> None:
        entries: List[MapEntry] = self._state.obstacle_map
        for e in entries:
            lat, lon = self._dead_reckon(e)
            pt = self._latlon_to_pixel(lat, lon)
            if not self._in_view(pt):
                continue

            if   e.source == "injected":              colour = self._INJECTED
            elif e.source in ("vision", "nav"):       colour = self._VISION
            elif e.object_class == "capsule":          colour = self._CAPSULE
            else:                                      colour = self._AIS

            # Shape by class
            if e.object_class == "capsule":
                p.setBrush(QBrush(colour))
                p.setPen(QPen(colour.darker(150), 1))
                p.drawEllipse(pt, 7, 7)
            elif e.object_class == "vessel":
                p.setBrush(QBrush(colour.darker(200)))
                p.setPen(QPen(colour, 2))
                p.drawEllipse(pt, 6, 6)
                # Heading stick, if known
                if not math.isnan(e.heading):
                    hdg = math.radians(e.heading)
                    tip = QPointF(pt.x() + 12 * math.sin(hdg),
                                  pt.y() - 12 * math.cos(hdg))
                    p.drawLine(pt, tip)
            else:  # generic obstacle / vision X-mark
                p.setPen(QPen(colour, 2))
                p.drawLine(QPointF(pt.x() - 5, pt.y() - 5), QPointF(pt.x() + 5, pt.y() + 5))
                p.drawLine(QPointF(pt.x() - 5, pt.y() + 5), QPointF(pt.x() + 5, pt.y() - 5))

            # MMSI label for AIS/injected contacts
            if e.mmsi:
                p.setPen(QPen(self._TEXT))
                p.setFont(QFont(_mono_family(), 8))
                p.drawText(QPointF(pt.x() + 8, pt.y() + 12), e.mmsi[-4:])

    def _draw_edge_marker(self, p: QPainter, pt: QPointF, colour: QColor) -> None:
        """Clamp an off-screen point to the edge of the widget so the operator
        still sees a direction indicator."""
        cx, cy = self.width() / 2.0, self.height() / 2.0
        dx, dy = pt.x() - cx, pt.y() - cy
        # Scale so the larger axis hits the wall.
        margin = 12
        sx = (self.width() / 2 - margin) / max(abs(dx), 1e-6)
        sy = (self.height() / 2 - margin) / max(abs(dy), 1e-6)
        s = min(sx, sy)
        edge = QPointF(cx + dx * s, cy + dy * s)
        p.setPen(QPen(colour, 2))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(edge, 5, 5)

    def _in_view(self, pt: QPointF) -> bool:
        return 0 <= pt.x() <= self.width() and 0 <= pt.y() <= self.height()

    # ---- nav overlays ----

    _ORBIT_PHASES = {"ORBIT", "TIMED_WAIT", "SEARCH"}

    def _draw_nav_overlays(self, p: QPainter) -> None:
        """
        Draw mission-context overlays received from NavPathfinding via nav_feedback.json:
          - Orbit circle (and optional expanding search circle)
          - Point Nemo ⊕ marker + label
          - Intended track arc (120° ahead on orbit) or straight line to nav target
          - Handoff approach zone around capsule target
        Matches the visual logic in NavPathfinding/nav_main.py _draw_map().
        """
        state = self._state
        if (state is None
                or not state.nav_connected
                or state.point_nemo is None
                or state.orbit_radius_m <= 0):
            return

        nemo_px = self._latlon_to_pixel(state.point_nemo.latitude,
                                        state.point_nemo.longitude)
        orbit_r_px = state.orbit_radius_m / self._mpp
        phase = state.mission_phase

        p.setBrush(Qt.NoBrush)

        # ── Orbit circle ────────────────────────────────────────────────
        pen = QPen(self._ORBIT_RING, 1, Qt.DashLine)
        p.setPen(pen)
        p.drawEllipse(nemo_px, orbit_r_px, orbit_r_px)

        # ── Expanding search circle (SEARCH phase only) ──────────────────
        if phase == "SEARCH" and state.search_radius_m is not None:
            search_r_px = state.search_radius_m / self._mpp
            p.setPen(QPen(self._SEARCH_RING, 1, Qt.DashLine))
            p.drawEllipse(nemo_px, search_r_px, search_r_px)

        # ── Point Nemo ⊕ marker ──────────────────────────────────────────
        p.setPen(QPen(self._NEMO, 2))
        r = 5
        p.drawLine(QPointF(nemo_px.x() - r, nemo_px.y()),
                   QPointF(nemo_px.x() + r, nemo_px.y()))
        p.drawLine(QPointF(nemo_px.x(), nemo_px.y() - r),
                   QPointF(nemo_px.x(), nemo_px.y() + r))
        p.drawEllipse(nemo_px, r, r)
        p.setFont(QFont(_mono_family(), 8))
        p.drawText(QPointF(nemo_px.x() + r + 3, nemo_px.y() - r), "Nemo")

        # Off-screen edge marker for Nemo so operator can always find it
        if not self._in_view(nemo_px):
            self._draw_edge_marker(p, nemo_px, self._NEMO)

        # ── Track arc (orbit phases) or line to target (transit/approach) ─
        cx, cy = self.width() / 2.0, self.height() / 2.0

        if phase in self._ORBIT_PHASES:
            arc_r_px = (
                (state.search_radius_m / self._mpp)
                if (phase == "SEARCH" and state.search_radius_m is not None)
                else orbit_r_px
            )
            self._draw_orbit_track_arc(p, nemo_px, arc_r_px, cx, cy)
        elif state.nav_target_gps is not None:
            tgt_px = self._latlon_to_pixel(state.nav_target_gps.latitude,
                                           state.nav_target_gps.longitude)
            p.setPen(QPen(self._TRACK, 1, Qt.DotLine))
            p.drawLine(QPointF(cx, cy), tgt_px)

        # ── Handoff approach zone around capsule target ───────────────────
        if (phase in ("CAPSULE_APPROACH", "HANDOFF")
                and state.nav_target_gps is not None
                and state.handoff_dist_m > 0):
            tgt_px = self._latlon_to_pixel(state.nav_target_gps.latitude,
                                           state.nav_target_gps.longitude)
            handoff_r_px = state.handoff_dist_m / self._mpp
            p.setPen(QPen(self._HANDOFF_ZN, 1, Qt.DashLine))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(tgt_px, handoff_r_px, handoff_r_px)

    def _draw_orbit_track_arc(
        self,
        p: QPainter,
        nemo_px: QPointF,
        orbit_r_px: float,
        cx: float,
        cy: float,
    ) -> None:
        """
        Draw 120° of orbit arc ahead of the vessel's angular position.

        Vessel is always at screen centre (cx, cy). The arc uses the same
        direction convention as nav_main.py _draw_map(): vessel_angle computed
        with atan2(east, north) relative to Nemo, then subtract 2° per step.
        """
        dx = cx - nemo_px.x()       # east offset in screen pixels
        dy = nemo_px.y() - cy        # north offset (y axis inverted in screen space)
        vessel_angle = math.atan2(dx, dy)  # bearing Nemo→vessel (N=0, CW+)

        path = QPainterPath()
        for i in range(61):          # 120° arc at 2° steps
            a = vessel_angle - math.radians(i * 2.0)
            x = nemo_px.x() + orbit_r_px * math.sin(a)
            y = nemo_px.y() - orbit_r_px * math.cos(a)
            if i == 0:
                path.moveTo(x, y)
            else:
                path.lineTo(x, y)

        p.setPen(QPen(self._TRACK, 2))
        p.setBrush(Qt.NoBrush)
        p.drawPath(path)

    # ---- HUD ----

    def _draw_hud(self, p: QPainter) -> None:
        p.setPen(QPen(self._TEXT))
        p.setFont(QFont(_mono_family(), 9))
        lines = [
            f"scale  {self._mpp:.1f} m/px",
            f"own    {self._state.position.latitude:.5f}, {self._state.position.longitude:.5f}",
            f"hdg    {self._state.heading:5.1f}°",
            f"contacts  {len(self._state.obstacle_map)}",
            f"ais_status  {self._state.ais_status}",
        ]
        if self._cursor_lat is not None:
            lines.append(f"cursor {self._cursor_lat:.5f}, {self._cursor_lon:.5f}")
        y = 14
        for line in lines:
            p.drawText(6, y, line)
            y += 12

        p.setPen(QPen(self._TEXT.darker(150)))
        p.drawText(6, self.height() - 6, "wheel: zoom")

    def _draw_idle_text(self, p: QPainter) -> None:
        p.setPen(QPen(self._TEXT))
        p.setFont(QFont(_mono_family(), 11))
        p.drawText(self.rect(), Qt.AlignCenter,
                   "Waiting for GPS fix from CLDP…")
