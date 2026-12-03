"""
gui.py - Main window and all GUI panels for the ARK HMI.

Layout:
    ┌──────────────────────────────────────────────────────────────┐
    │  Title bar · mode tabs · clock                               │
    ├───────────────────────────┬──────────────────────────────────┤
    │   Live Video Feed         │   Telemetry                      │
    ├───────────────────────────┤──────────────────────────────────┤
    │                           │   Alerts                         │
    │   Tactical Map            ├──────────────────────────────────┤
    │                           │   Operator Controls              │
    └───────────────────────────┴──────────────────────────────────┘
    [ Status Bar ]

Visual language: neutral near-black base, cyan-teal accent, monospace
telemetry values, flat 1 px panels, uppercase letter-spaced section labels.
"""

from datetime import datetime

from PyQt5.QtWidgets import (
    QMainWindow, QWidget, QHBoxLayout, QVBoxLayout, QFrame,
    QLabel, QPushButton, QListWidget, QListWidgetItem,
    QGridLayout, QProgressBar, QStatusBar, QSizePolicy, QSlider, QSplitter,
)
from PyQt5.QtCore import Qt, QTimer, pyqtSlot, QPointF, QRectF
from PyQt5.QtGui import (
    QFont, QColor, QPixmap, QImage, QFontDatabase, QPainter, QPen, QIcon,
    QPainterPath,
)

from comms import DataBridge
from map_panel import MapPanel
from models import BoatState, AlertLevel, SystemStatus


# ----------------------------------------------------------------------
# Design tokens
# ----------------------------------------------------------------------
BG         = "#0d1117"
PANEL      = "#161b22"
PANEL_HEAD = "#1a212b"
BORDER     = "#262d38"
BORDER_HI  = "#30384a"
TEXT       = "#e6edf3"
TEXT_DIM   = "#8b949e"
LABEL      = "#6b7480"
ACCENT     = "#4ec9b0"   # cyan-teal — system/active
ACCENT_B   = "#58a6ff"   # info blue
OK         = "#3fb950"
WARN       = "#d29922"
CRIT       = "#f85149"


def _mono_family() -> str:
    """Pick the best available monospace family for telemetry values."""
    for fam in ("JetBrains Mono", "Menlo", "Consolas", "DejaVu Sans Mono",
                "Liberation Mono", "Courier New"):
        if fam in QFontDatabase().families():
            return fam
    return "monospace"


_COMPASS_16 = [
    "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
    "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW",
]


def compass_point_16(degrees: float) -> str:
    """16-point compass label for a heading in degrees (0-360)."""
    idx = int((degrees % 360.0) / 22.5 + 0.5) % 16
    return _COMPASS_16[idx]


def _pin_icon(color: str, size: int = 15) -> QIcon:
    """Simple map-pin glyph for the Mission buttons — drawn directly with
    QPainter rather than loading an SVG, so there's no extra asset file or
    QtSvg dependency to ship."""
    pix = QPixmap(size, size)
    pix.fill(Qt.transparent)
    p = QPainter(pix)
    p.setRenderHint(QPainter.Antialiasing)
    p.setPen(QPen(QColor(color), 1.6))
    p.setBrush(Qt.NoBrush)
    path = QPainterPath()
    cx, top, r = size / 2, size * 0.12, size * 0.34
    path.moveTo(cx, size * 0.95)
    path.cubicTo(cx - r * 1.3, size * 0.55, cx - r, top, cx, top)
    path.cubicTo(cx + r, top, cx + r * 1.3, size * 0.55, cx, size * 0.95)
    p.drawPath(path)
    p.drawEllipse(QPointF(cx, top + r * 0.65), r * 0.38, r * 0.38)
    p.end()
    return QIcon(pix)


def _house_icon(color: str, size: int = 15) -> QIcon:
    """Simple house glyph for the Mission "go home" button, same approach
    as _pin_icon."""
    pix = QPixmap(size, size)
    pix.fill(Qt.transparent)
    p = QPainter(pix)
    p.setRenderHint(QPainter.Antialiasing)
    p.setPen(QPen(QColor(color), 1.6))
    p.setBrush(Qt.NoBrush)
    m = size * 0.12
    w = size - 2 * m
    roof_y = m
    wall_y = size * 0.42
    base_y = size - m
    path = QPainterPath()
    path.moveTo(m, wall_y)
    path.lineTo(size / 2, roof_y)
    path.lineTo(size - m, wall_y)
    p.drawPath(path)
    p.drawRect(QRectF(m + w * 0.12, wall_y, w * 0.76, base_y - wall_y))
    p.end()
    return QIcon(pix)


# ----------------------------------------------------------------------
# Small reusable widgets
# ----------------------------------------------------------------------
class SectionPanel(QFrame):
    """
    Flat bordered panel with a header strip.
    Replaces QGroupBox for a cleaner, more professional appearance.
    """

    def __init__(self, title: str, parent=None):
        super().__init__(parent)
        self.setObjectName("SectionPanel")

        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        # Header strip
        self._head = QFrame()
        self._head.setObjectName("PanelHead")
        head_layout = QHBoxLayout(self._head)
        head_layout.setContentsMargins(12, 7, 10, 7)
        head_layout.setSpacing(8)

        self._title_label = QLabel(title.upper())
        self._title_label.setObjectName("PanelTitle")
        head_layout.addWidget(self._title_label)

        head_layout.addStretch(1)

        self._pill = QLabel("")
        self._pill.setObjectName("PanelPill")
        self._pill.setVisible(False)
        head_layout.addWidget(self._pill)

        self._tag = QLabel("")
        self._tag.setObjectName("PanelTag")
        self._tag.setVisible(False)
        head_layout.addWidget(self._tag)

        outer.addWidget(self._head)

        # Body container
        self.body = QWidget()
        self.body.setObjectName("PanelBody")
        self._body_layout = QVBoxLayout(self.body)
        self._body_layout.setContentsMargins(12, 12, 12, 12)
        self._body_layout.setSpacing(10)
        outer.addWidget(self.body, stretch=1)

    def body_layout(self) -> QVBoxLayout:
        return self._body_layout

    def set_pill(self, text: str, kind: str = "accent"):
        """kind: 'accent' | 'warn' | 'crit' | 'off'"""
        if not text:
            if self._pill.isVisible():
                self._pill.setVisible(False)
            return
        new_text = text.upper()
        last_text = getattr(self, "_pill_text", None)
        last_kind = getattr(self, "_pill_kind", None)
        if new_text == last_text and kind == last_kind:
            if not self._pill.isVisible():
                self._pill.setVisible(True)
            return
        self._pill.setText(new_text)
        if kind != last_kind:
            self._pill.setProperty("kind", kind)
            self._pill.style().unpolish(self._pill)
            self._pill.style().polish(self._pill)
        self._pill_text = new_text
        self._pill_kind = kind
        if not self._pill.isVisible():
            self._pill.setVisible(True)

    def set_tag(self, text: str):
        if not text:
            self._tag.setVisible(False)
            return
        self._tag.setText(text)
        self._tag.setVisible(True)


class TelemetryCell(QFrame):
    """One key/value tile in the telemetry grid."""

    def __init__(self, label: str, unit: str = "", parent=None):
        super().__init__(parent)
        self.setObjectName("TelemCell")
        self._unit = unit

        lay = QVBoxLayout(self)
        lay.setContentsMargins(11, 9, 11, 9)
        lay.setSpacing(2)

        self.key = QLabel(label.upper())
        self.key.setObjectName("TelemKey")
        lay.addWidget(self.key)

        value_row = QHBoxLayout()
        value_row.setContentsMargins(0, 0, 0, 0)
        value_row.setSpacing(6)

        self.value = QLabel("—")
        self.value.setObjectName("TelemValue")
        value_row.addWidget(self.value)
        value_row.addStretch(1)

        self.sub = QLabel("")
        self.sub.setObjectName("TelemSub")
        self.sub.setVisible(False)
        value_row.addWidget(self.sub)

        lay.addLayout(value_row)

    def set_sub(self, text: str):
        """Secondary label next to the value (e.g. 16-point compass for Heading)."""
        if not text:
            self.sub.setVisible(False)
            return
        self.sub.setText(text)
        self.sub.setVisible(True)

    def set_value(self, text: str, state: str = ""):
        """state: '' | 'ok' | 'warn' | 'crit' | 'dim'"""
        if (self._unit and text and text not in ("—", "Unknown")
                and not text.endswith(self._unit)):
            text = f"{text}{self._unit}"
        last_text = getattr(self, "_last_text", None)
        last_state = getattr(self, "_last_state", None)
        if text != last_text:
            self.value.setText(text)
            self._last_text = text
        if state != last_state:
            self.value.setProperty("state", state)
            self.value.style().unpolish(self.value)
            self.value.style().polish(self.value)
            self._last_state = state


# ----------------------------------------------------------------------
# Main window
# ----------------------------------------------------------------------
class MainWindow(QMainWindow):

    def __init__(self):
        super().__init__()
        self.setWindowTitle("ARK — Ground Control Station")
        self.setMinimumSize(1280, 820)
        self.resize(1440, 920)

        self._manual_throttle = 0.0
        self._manual_steering = 0.0
        self._keys_held: set = set()
        self._max_speed_fraction = 1.0   # set by the Max Speed slider, 0.0-1.0

        # Drives the actual throttle/steering ramp at a fixed rate — see
        # _drive_tick(). 100 ms keeps it within the helm API's recommended
        # 0.1-0.2 s send rate for manual commands.
        self._drive_timer = QTimer(self)
        self._drive_timer.timeout.connect(self._drive_tick)
        self._drive_timer.start(100)

        self._alert_count = 0
        self._video_live = False

        self.bridge = DataBridge()
        self.bridge.state_updated.connect(self.on_state_update)
        self.bridge.alert_triggered.connect(self.on_alert)
        self.bridge.video_frame_ready.connect(self._on_video_frame)

        self._build_ui()
        self._apply_stylesheet()

        # Backstop so the window itself holds keyboard focus on startup,
        # rather than whichever child widget Qt happens to auto-pick (that's
        # exactly how the drive keys ended up getting eaten by a child
        # control twice already). setFocusPolicy makes it eligible; setFocus
        # claims it now.
        self.setFocusPolicy(Qt.StrongFocus)
        self.setFocus()

        # Clock for the title bar
        self._clock_timer = QTimer(self)
        self._clock_timer.timeout.connect(self._tick_clock)
        self._clock_timer.start(1000)
        self._tick_clock()

    # ------------------------------------------------------------------
    # Layout construction
    # ------------------------------------------------------------------
    def _build_ui(self):
        central = QWidget()
        central.setObjectName("Central")
        self.setCentralWidget(central)

        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # Title bar
        root.addWidget(self._build_titlebar())

        # Body
        body = QWidget()
        body.setObjectName("Body")
        body_layout = QHBoxLayout(body)
        body_layout.setContentsMargins(12, 12, 12, 12)
        body_layout.setSpacing(12)

        # Left column: video + tactical map — a splitter instead of a fixed
        # stack, so any panel can be dragged bigger at the other's expense.
        left_split = QSplitter(Qt.Vertical)
        left_split.setObjectName("ColSplitter")
        left_split.setChildrenCollapsible(False)
        video_panel = self._build_video_panel()
        map_panel   = self._build_map_panel()
        video_panel.setMinimumHeight(160)
        map_panel.setMinimumHeight(120)
        left_split.addWidget(video_panel)
        left_split.addWidget(map_panel)
        left_split.setStretchFactor(0, 3)
        left_split.setStretchFactor(1, 2)
        left_split.setSizes([480, 320])
        body_layout.addWidget(left_split, stretch=1)

        # Right column — same splitter pattern.
        right_split = QSplitter(Qt.Vertical)
        right_split.setObjectName("ColSplitter")
        right_split.setChildrenCollapsible(False)
        telemetry_panel = self._build_telemetry_panel()
        alert_panel     = self._build_alert_panel()
        control_panel   = self._build_control_panel()
        telemetry_panel.setMinimumHeight(140)
        alert_panel.setMinimumHeight(100)
        # Operator Controls needs real room now that it holds the Max Speed
        # slider, Override, and the Mission button row — its natural
        # content height is ~260px, well above the old 180px floor that
        # was set back when it only held two controls. Below this it
        # visibly overlaps rather than just showing less.
        control_panel.setMinimumHeight(260)
        right_split.addWidget(telemetry_panel)
        right_split.addWidget(alert_panel)
        right_split.addWidget(control_panel)
        right_split.setStretchFactor(0, 2)
        right_split.setStretchFactor(1, 2)
        right_split.setStretchFactor(2, 0)
        right_split.setSizes([280, 260, 280])
        body_layout.addWidget(right_split, stretch=1)

        root.addWidget(body, stretch=1)

        # Status bar
        self.status_bar = QStatusBar()
        self.status_bar.setObjectName("StatusBar")
        self.status_bar.setSizeGripEnabled(False)
        self.setStatusBar(self.status_bar)
        self.status_bar.showMessage("  DISCONNECTED")

    # -- Title bar -----------------------------------------------------
    def _build_titlebar(self) -> QWidget:
        bar = QFrame()
        bar.setObjectName("TitleBar")
        bar.setFixedHeight(38)
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(14, 0, 14, 0)
        lay.setSpacing(10)

        # Connection indicator dot
        self._conn_dot = QLabel()
        self._conn_dot.setObjectName("ConnDot")
        self._conn_dot.setFixedSize(10, 10)
        self._conn_dot.setProperty("state", "off")
        lay.addWidget(self._conn_dot)

        title = QLabel("ARK")
        title.setObjectName("TBTitle")
        lay.addWidget(title)

        sub = QLabel("Ground Control Station")
        sub.setObjectName("TBSub")
        lay.addWidget(sub)

        lay.addWidget(self._tb_sep())

        self._conn_label = QLabel("Link: offline")
        self._conn_label.setObjectName("TBMuted")
        lay.addWidget(self._conn_label)

        lay.addWidget(self._tb_sep())

        # Stop/Resume — the one control that trumps everything else, manual
        # driving and the mission both. Kept in the title bar on purpose,
        # away from the Operator Controls panel, so it's always in the same
        # place regardless of what else is going on down there. A toggle,
        # not two buttons, driven off the real server latch state (not a
        # local guess) — same reasoning as the Override button.
        self.stop_btn = QPushButton("Stop Movement")
        self.stop_btn.setObjectName("StopBtn")
        self.stop_btn.setCursor(Qt.PointingHandCursor)
        self.stop_btn.clicked.connect(self._on_toggle_stop)
        lay.addWidget(self.stop_btn)

        lay.addStretch(1)

        self._clock_label = QLabel("--:--:-- UTC")
        self._clock_label.setObjectName("TBMuted")
        lay.addWidget(self._clock_label)

        return bar

    def _tb_sep(self) -> QFrame:
        sep = QFrame()
        sep.setFrameShape(QFrame.VLine)
        sep.setObjectName("TBSep")
        sep.setFixedHeight(16)
        return sep

    # -- Video ---------------------------------------------------------
    def _build_video_panel(self) -> QWidget:
        panel = SectionPanel("Live Video Feed")
        panel.set_pill("AWAITING STREAM", "off")
        panel.set_tag("Vision pipeline · YOLOv8n")
        self._video_panel = panel

        panel.body_layout().setContentsMargins(8, 8, 8, 8)

        self.video_label = QLabel("No video signal\nVision pipeline is not running")
        self.video_label.setObjectName("VideoSurface")
        self.video_label.setAlignment(Qt.AlignCenter)
        self.video_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        # Without this, the label's sizeHint tracks whatever pixmap is set on
        # it, so each scaled-to-fit frame can nudge the layout slightly
        # bigger, which gets read as a larger target next frame — a feedback
        # loop that makes the panel visibly grow over the first several
        # seconds instead of sizing to the layout immediately.
        self.video_label.setMinimumSize(1, 1)
        panel.body_layout().addWidget(self.video_label)

        return panel

    # -- Map -----------------------------------------------------------
    def _build_map_panel(self) -> QWidget:
        panel = SectionPanel("Tactical Map")
        panel.set_pill("AIS · VISION", "accent")
        panel.set_tag("wheel: zoom")
        self._map_panel_widget = panel

        panel.body_layout().setContentsMargins(8, 8, 8, 8)

        self.map_widget = MapPanel()
        panel.body_layout().addWidget(self.map_widget, stretch=1)

        # Legend row
        bottom = QHBoxLayout()
        bottom.setSpacing(14)

        legend = QLabel(
            "  ".join([
                "<span style='color:#e8d048;'>▲</span> Self",
                "<span style='color:#4ec9b0;'>●</span> AIS",
                "<span style='color:#f85149;'>✕</span> Vision",
                "<span style='color:#f0cf82;'>★</span> Target",
            ])
        )
        legend.setObjectName("MapLegend")
        legend.setTextFormat(Qt.RichText)
        bottom.addWidget(legend)
        bottom.addStretch(1)

        panel.body_layout().addLayout(bottom)

        return panel

    # -- Telemetry ------------------------------------------------------
    def _build_telemetry_panel(self) -> QWidget:
        panel = SectionPanel("Telemetry")
        panel.set_pill("LINK WAITING", "off")
        panel.set_tag("CLDP · 1 Hz")
        self._telem_panel = panel

        # 2-column key/value grid
        grid_host = QFrame()
        grid_host.setObjectName("TelemGrid")
        grid = QGridLayout(grid_host)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(1)
        grid.setVerticalSpacing(1)

        fields = [
            ("Latitude",       "°"),
            ("Longitude",      "°"),
            ("Heading",        "°"),
            ("Speed",          " kts"),
            ("Status",         ""),
            ("AIS",            ""),
            ("Mission",        ""),
            ("Cross-Track",    " m"),
        ]

        self.telem: dict[str, TelemetryCell] = {}
        for idx, (name, unit) in enumerate(fields):
            cell = TelemetryCell(name, unit)
            r, c = divmod(idx, 2)
            grid.addWidget(cell, r, c)
            self.telem[name] = cell

        panel.body_layout().addWidget(grid_host)

        # Battery block
        batt_box = QFrame()
        batt_box.setObjectName("BattBox")
        batt_lay = QVBoxLayout(batt_box)
        batt_lay.setContentsMargins(0, 6, 0, 0)
        batt_lay.setSpacing(6)

        batt_top = QHBoxLayout()
        batt_label = QLabel("BATTERY")
        batt_label.setObjectName("TelemKey")
        batt_top.addWidget(batt_label)
        batt_top.addStretch(1)
        self._battery_readout = QLabel("--%")
        self._battery_readout.setObjectName("BattReadout")
        batt_top.addWidget(self._battery_readout)
        batt_lay.addLayout(batt_top)

        self.battery_bar = QProgressBar()
        self.battery_bar.setObjectName("BattBar")
        self.battery_bar.setRange(0, 100)
        self.battery_bar.setValue(100)
        self.battery_bar.setTextVisible(False)
        self.battery_bar.setFixedHeight(6)
        batt_lay.addWidget(self.battery_bar)

        panel.body_layout().addWidget(batt_box)
        panel.body_layout().addStretch(1)

        return panel

    # -- Alerts --------------------------------------------------------
    def _build_alert_panel(self) -> QWidget:
        panel = SectionPanel("Alerts")
        panel.set_pill("0 EVENTS", "off")
        self._alert_panel = panel

        self.alert_list = QListWidget()
        self.alert_list.setObjectName("AlertList")
        self.alert_list.setWordWrap(True)
        self.alert_list.setFrameShape(QFrame.NoFrame)
        # QListWidget uses Up/Down itself to move its selection, and — worse —
        # it's the widget Qt hands default keyboard focus to on startup since
        # it's the first strongly-focusable control it finds. Either way that
        # swallows the drive keys before they reach the window. Read-only log,
        # never needs keyboard focus.
        self.alert_list.setFocusPolicy(Qt.NoFocus)
        panel.body_layout().addWidget(self.alert_list, stretch=1)

        row = QHBoxLayout()
        row.addStretch(1)
        clear_btn = QPushButton("Clear Alerts")
        clear_btn.setObjectName("GhostBtn")
        clear_btn.setCursor(Qt.PointingHandCursor)
        clear_btn.clicked.connect(self._on_clear_alerts)
        row.addWidget(clear_btn)
        panel.body_layout().addLayout(row)

        return panel

    def _on_clear_alerts(self):
        self.alert_list.clear()
        self._alert_count = 0
        self._alert_panel.set_pill("0 EVENTS", "off")

    # -- Controls ------------------------------------------------------
    def _build_control_panel(self) -> QWidget:
        panel = SectionPanel("Operator Controls")
        panel.set_pill("AUTO", "off")
        self._ctrl_panel = panel

        panel.body_layout().setSpacing(12)

        # --- Max speed ---
        speed_label = QLabel("MAX SPEED")
        speed_label.setObjectName("FormLabel")
        panel.body_layout().addWidget(speed_label)

        speed_row = QHBoxLayout()
        speed_row.setSpacing(10)
        self.max_speed_slider = QSlider(Qt.Horizontal)
        self.max_speed_slider.setRange(0, 100)
        self.max_speed_slider.setValue(100)
        self.max_speed_slider.setObjectName("SpeedSlider")
        self.max_speed_slider.setCursor(Qt.PointingHandCursor)
        # QSlider normally handles arrow keys itself (nudges its own value)
        # when it has focus — that would steal the same keys the window uses
        # to drive. Mouse-only on purpose: it never takes keyboard focus, so
        # arrow keys always reach keyPressEvent regardless of what was
        # clicked last.
        self.max_speed_slider.setFocusPolicy(Qt.NoFocus)
        self.max_speed_slider.valueChanged.connect(self._on_max_speed_changed)
        self._max_speed_readout = QLabel("100%")
        self._max_speed_readout.setObjectName("SpeedReadout")
        self._max_speed_readout.setFixedWidth(42)
        self._max_speed_readout.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        speed_row.addWidget(self.max_speed_slider, 1)
        speed_row.addWidget(self._max_speed_readout)
        panel.body_layout().addLayout(speed_row)

        # --- Manual override ---
        ov_label = QLabel("MANUAL OVERRIDE")
        ov_label.setObjectName("FormLabel")
        panel.body_layout().addWidget(ov_label)

        self.override_btn = QPushButton("Enable Manual Override")
        self.override_btn.setObjectName("OverrideBtn")
        self.override_btn.setCursor(Qt.PointingHandCursor)
        self.override_btn.setCheckable(True)
        self.override_btn.clicked.connect(self._on_toggle_override)
        panel.body_layout().addWidget(self.override_btn)

        self._key_hint = QLabel(
            "<span style='color:#e6edf3;font-family:monospace;background:#0e131a;"
            "border:1px solid #262d38;border-radius:3px;padding:1px 5px;'>&uarr;</span>"
            " <span style='color:#e6edf3;font-family:monospace;background:#0e131a;"
            "border:1px solid #262d38;border-radius:3px;padding:1px 5px;'>&darr;</span>"
            " <span style='color:#e6edf3;font-family:monospace;background:#0e131a;"
            "border:1px solid #262d38;border-radius:3px;padding:1px 5px;'>&larr;</span>"
            " <span style='color:#e6edf3;font-family:monospace;background:#0e131a;"
            "border:1px solid #262d38;border-radius:3px;padding:1px 5px;'>&rarr;</span>"
        )
        self._key_hint.setTextFormat(Qt.RichText)
        self._key_hint.setAlignment(Qt.AlignCenter)
        self._key_hint.setObjectName("KeyHint")
        self._key_hint.setVisible(False)
        panel.body_layout().addWidget(self._key_hint)

        # --- Mission ---
        # Coordinates come from mission_config.json (set once before launch,
        # per test location), never typed in this GUI — see comms.py.
        mission_div = QFrame()
        mission_div.setFrameShape(QFrame.HLine)
        mission_div.setObjectName("CtrlDivider")
        panel.body_layout().addWidget(mission_div)

        mission_label = QLabel("MISSION")
        mission_label.setObjectName("FormLabel")
        panel.body_layout().addWidget(mission_label)

        # Two operator steps — Dropped left out on purpose: orbit also
        # advances to approach automatically once a capsule track is
        # picked up, which is the expected path.
        mission_row = QHBoxLayout()
        mission_row.setSpacing(8)
        self.mission_go_btn = QPushButton(" Go to Drop Spot")
        self.mission_go_btn.setObjectName("MissionGoBtn")
        self.mission_go_btn.setIcon(_pin_icon(ACCENT))
        self.mission_go_btn.setCursor(Qt.PointingHandCursor)
        self.mission_go_btn.clicked.connect(self._on_mission_go)
        if self.bridge.mission_drop_point is None:
            self.mission_go_btn.setEnabled(False)
            self.mission_go_btn.setToolTip("No drop point set in mission_config.json")
        self.mission_home_btn = QPushButton(" Capsule Secured — Go Home")
        self.mission_home_btn.setObjectName("MissionHomeBtn")
        self.mission_home_btn.setIcon(_house_icon(ACCENT_B))
        self.mission_home_btn.setCursor(Qt.PointingHandCursor)
        self.mission_home_btn.clicked.connect(self._on_mission_home)
        mission_row.addWidget(self.mission_go_btn, 1)
        mission_row.addWidget(self.mission_home_btn, 1)
        panel.body_layout().addLayout(mission_row)

        panel.body_layout().addStretch(1)

        return panel

    # ------------------------------------------------------------------
    # Signal handlers
    # ------------------------------------------------------------------
    @pyqtSlot(object)
    def on_state_update(self, state: BoatState):
        # One signal drives all of this: operator_stopped. It ignores
        # "heartbeat lost" specifically — that clears itself in under a
        # second via comms.py's own auto-resume, so nothing here should
        # flicker over a sub-second blip. A real operator stop (or the
        # mission's own "vision silent"/"capsule lost" latches) is what
        # actually disables things, and needs the deliberate Resume click.
        operator_stopped = state.helm_latched and state.helm_latch_reason != "heartbeat lost"

        # Override drops straight back to its startup default the moment
        # a real stop happens — it does not re-engage on its own once the
        # latch clears. Guarded so this only fires once per stop.
        if operator_stopped and self.override_btn.isChecked():
            self.override_btn.setChecked(False)
            self.override_btn.setText("Enable Manual Override")
            self.override_btn.setProperty("state", "")
            self.override_btn.style().unpolish(self.override_btn)
            self.override_btn.style().polish(self.override_btn)
            self._manual_throttle = 0.0
            self._manual_steering = 0.0
            self._keys_held.clear()
            self._key_hint.setVisible(False)

        if operator_stopped != getattr(self, "_last_operator_stopped", None):
            self._last_operator_stopped = operator_stopped
            if operator_stopped:
                self.stop_btn.setText("Resume Movement")
                self.stop_btn.setProperty("state", "latched")
            else:
                self.stop_btn.setText("Stop Movement")
                self.stop_btn.setProperty("state", "")
            self.stop_btn.style().unpolish(self.stop_btn)
            self.stop_btn.style().polish(self.stop_btn)

            # Stop Movement trumps manual driving and the mission both —
            # every button that would send a command while latched gets
            # disabled rather than sending something the server just
            # rejects anyway. Mission Go still respects its own config
            # gating on the way back, same as at startup.
            self.override_btn.setEnabled(not operator_stopped)
            self.mission_home_btn.setEnabled(not operator_stopped)
            self.mission_go_btn.setEnabled(
                not operator_stopped and self.bridge.mission_drop_point is not None)

        self.map_widget.set_state(state)

        # Position/speed need a GPS fix; heading comes from the compass and
        # can be real even with no fix at all (e.g. sitting with no sky
        # view), so it's gated on its own signal instead of riding along
        # with gps_valid. Each goes to "Unknown" independently rather than
        # quietly showing the last value we happened to have.
        if state.gps_valid:
            self.telem["Latitude"].set_value(f"{state.position.latitude:.6f}", "")
            self.telem["Longitude"].set_value(f"{state.position.longitude:.6f}", "")
            self.telem["Speed"].set_value(f"{state.speed:.2f}")
        else:
            self.telem["Latitude"].set_value("Unknown", "crit")
            self.telem["Longitude"].set_value("Unknown", "crit")
            self.telem["Speed"].set_value("Unknown", "crit")

        if state.heading_valid:
            self.telem["Heading"].set_value(f"{state.heading:05.1f}")
            self.telem["Heading"].set_sub(compass_point_16(state.heading))
        else:
            self.telem["Heading"].set_value("Unknown", "crit")
            self.telem["Heading"].set_sub("")

        # Status cell — colour-coded
        status_state = ""
        if state.status == SystemStatus.AUTONOMOUS:
            status_state = "ok"
        elif state.status == SystemStatus.MANUAL_OVERRIDE:
            status_state = "warn"
        elif state.status == SystemStatus.DISCONNECTED:
            status_state = "crit"
        self.telem["Status"].set_value(state.status.value, status_state)

        ais = state.ais_status or "none"
        ais_state = "warn" if ais == "give_way" else ("ok" if ais == "stand_on" else "dim")
        self.telem["AIS"].set_value(ais.upper(), ais_state)

        nav_label = state.mission_phase if state.nav_connected else f"{state.mission_phase} (offline)"
        self.telem["Mission"].set_value(nav_label, "dim" if not state.nav_connected else "")

        xte = state.cross_track_error_m
        xte_state = ""
        if abs(xte) > 50.0:
            xte_state = "crit"
        elif abs(xte) > 20.0:
            xte_state = "warn"
        self.telem["Cross-Track"].set_value(f"{xte:+.1f}", xte_state)

        # Battery
        battery = int(state.battery)
        if battery != getattr(self, "_last_battery", None):
            self.battery_bar.setValue(battery)
            self._battery_readout.setText(f"{battery}%")
            self._last_battery = battery
        # Bucket the stylesheet changes — only restyle on threshold crossing.
        batt_bucket = "ok" if battery > 50 else ("warn" if battery > 20 else "crit")
        if batt_bucket != getattr(self, "_last_batt_bucket", None):
            colour = {"ok": "#3fb950", "warn": "#d29922", "crit": "#f85149"}[batt_bucket]
            self.battery_bar.setStyleSheet(
                f"QProgressBar::chunk {{ background: {colour}; border-radius: 2px; }}"
            )
            self._last_batt_bucket = batt_bucket

        # Title-bar link indicator
        connected = state.status != SystemStatus.DISCONNECTED
        self._set_conn_state(connected, state.status.value)

        # Panel pills reflect live state
        if connected:
            self._telem_panel.set_pill("LINK OK", "accent")
        else:
            self._telem_panel.set_pill("LINK WAITING", "off")

        if state.manual_override:
            self._ctrl_panel.set_pill("MANUAL", "warn")
        else:
            self._ctrl_panel.set_pill("AUTO", "off")

        # Video panel pill — driven by whether a live frame has arrived this session
        if self._video_live:
            self._video_panel.set_pill("LIVE", "accent")
        else:
            self._video_panel.set_pill("AWAITING STREAM", "off")

        # Status-bar tint — only swap stylesheet when the bucket changes.
        if state.status == SystemStatus.MANUAL_OVERRIDE:
            tint = "manual"
        elif state.obstacle_detected:
            tint = "obstacle"
        else:
            tint = "normal"
        if tint != getattr(self, "_last_status_tint", None):
            if tint == "manual":
                self.status_bar.setStyleSheet(
                    "QStatusBar { background: #3a2a10; color: #f0cf82; border-top: 1px solid #5a4218; }"
                )
            elif tint == "obstacle":
                self.status_bar.setStyleSheet(
                    "QStatusBar { background: #2e1414; color: #fca5a1; border-top: 1px solid #5a1e1c; }"
                )
            else:
                self.status_bar.setStyleSheet("")
            self._last_status_tint = tint

        nav_str = f"Nav: {state.mission_phase}" if state.nav_connected else "Nav: offline"
        xte_bar = f"   │   XTE: {xte:+.0f} m" if state.nav_connected else ""
        self.status_bar.showMessage(
            f"  {state.status.value.upper()}   │   "
            f"Mode: {state.active_mode}   │   {nav_str}{xte_bar}   │   "
            f"Pos: {state.position}   │   "
            f"Hdg: {state.heading:.1f}°   │   "
            f"Spd: {state.speed:.2f} kts"
        )

    @pyqtSlot(str, str)
    def on_alert(self, message: str, level: str):
        ts = datetime.now().strftime("%H:%M:%S")
        item = QListWidgetItem(f"  {ts}    {level:<8}   {message}")
        item.setFont(QFont(_mono_family(), 10))
        if level == AlertLevel.CRITICAL.value:
            item.setForeground(QColor(CRIT))
        elif level == AlertLevel.WARNING.value:
            item.setForeground(QColor(WARN))
        else:
            item.setForeground(QColor(ACCENT))
        self.alert_list.insertItem(0, item)

        self._alert_count += 1
        # Pill reflects highest current level in a simple way
        if level == AlertLevel.CRITICAL.value:
            self._alert_panel.set_pill(f"{self._alert_count} EVENTS · CRIT", "crit")
        elif level == AlertLevel.WARNING.value:
            self._alert_panel.set_pill(f"{self._alert_count} EVENTS · WARN", "warn")
        else:
            self._alert_panel.set_pill(f"{self._alert_count} EVENTS", "accent")

    # ------------------------------------------------------------------
    # User actions
    # ------------------------------------------------------------------
    def _on_max_speed_changed(self, value: int):
        self._max_speed_fraction = value / 100.0
        self._max_speed_readout.setText(f"{value}%")
        # If the cap just dropped below the current throttle, pull it down
        # immediately rather than waiting for the next ramp tick to notice.
        self._manual_throttle = max(-self._max_speed_fraction,
                                     min(self._max_speed_fraction, self._manual_throttle))

    def _on_toggle_stop(self):
        if self.bridge.state.helm_latched:
            self.bridge.send_resume()
        else:
            self.bridge.send_stop()

    def _on_toggle_override(self, checked: bool):
        self.bridge.send_override_command(checked)
        self._keys_held.clear()
        if checked:
            self.override_btn.setText("Disable Manual Override")
            self.override_btn.setProperty("state", "on")
            self.override_btn.style().unpolish(self.override_btn)
            self.override_btn.style().polish(self.override_btn)
            self._manual_throttle = 0.0
            self._manual_steering = 0.0
            self._key_hint.setVisible(True)
        else:
            self.override_btn.setText("Enable Manual Override")
            self.override_btn.setProperty("state", "")
            self.override_btn.style().unpolish(self.override_btn)
            self.override_btn.style().polish(self.override_btn)
            self._manual_throttle = 0.0
            self._manual_steering = 0.0
            self._key_hint.setVisible(False)
            # The zero-drive command is sent as part of send_override_command's
            # own sequence now (zero, then override_off, same thread, in
            # order) — a separate call here used to race with it.

    def _on_mission_go(self):
        self.bridge.send_mission_start()

    def _on_mission_home(self):
        self.bridge.send_mission_aboard()

    @pyqtSlot(object)
    def _on_video_frame(self, frame):
        if not self._video_live:
            self._video_live = True
            self._video_panel.set_pill("LIVE", "accent")
        import cv2
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        img = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888)
        pm = QPixmap.fromImage(img)
        # SmoothTransformation is ~3× cost of FastTransformation. Only pay
        # that cost when the target label size has changed (i.e. window
        # resize) — for steady-state frames, fast transform looks identical.
        target = self.video_label.size()
        last_target = getattr(self, "_last_video_target", None)
        mode = Qt.SmoothTransformation if target != last_target else Qt.FastTransformation
        self._last_video_target = target
        self.video_label.setPixmap(
            pm.scaled(target, Qt.KeepAspectRatio, mode)
        )

    def closeEvent(self, event):
        self.bridge.shutdown()
        super().closeEvent(event)

    _DRIVE_KEYS = (Qt.Key_Up, Qt.Key_Down, Qt.Key_Left, Qt.Key_Right)

    def keyPressEvent(self, event):
        key = event.key()

        if not (self.bridge.state.manual_override or self.override_btn.isChecked()):
            super().keyPressEvent(event)
            return

        if key in self._DRIVE_KEYS:
            # Just record that it's held — isAutoRepeat() ignored on purpose:
            # Qt's own key-repeat timing is what made this feel jumpy before.
            # _drive_tick() now owns the actual ramp, at a fixed rate.
            if not event.isAutoRepeat():
                self._keys_held.add(key)
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        # isAutoRepeat() release events are synthetic (Qt sends a release+
        # press pair for every OS repeat) — ignore them, or a held key would
        # look like it's being tapped on and off instead of held down.
        if event.isAutoRepeat():
            return
        self._keys_held.discard(event.key())
        super().keyReleaseEvent(event)

    def _drive_tick(self):
        """Runs on a fixed timer (not on keypresses) so the ramp rate is
        real and consistent, not at the mercy of the OS's key-repeat timing.
        Ramps toward full deflection while a key is held, decays toward zero
        — faster than the ramp-up — the moment it's released."""
        if not (self.bridge.state.manual_override or self.override_btn.isChecked()):
            return

        up    = Qt.Key_Up    in self._keys_held
        down  = Qt.Key_Down  in self._keys_held
        left  = Qt.Key_Left  in self._keys_held
        right = Qt.Key_Right in self._keys_held

        # Throttle ramps toward the Max Speed slider's cap, not always 1.0 —
        # steering is unaffected, the slider is a speed limit, not a
        # sensitivity setting.
        self._manual_throttle = self._ramp(self._manual_throttle, up, down,
                                            self._RAMP_STEP, self._DECAY_STEP,
                                            limit=self._max_speed_fraction)
        self._manual_steering = self._ramp(self._manual_steering, right, left,
                                            self._RAMP_STEP, self._DECAY_STEP)

        # Right increases _manual_steering internally (intuitive: right = positive
        # on this side of the boundary), but the helm API defines positive steer
        # as turning LEFT — so the one necessary sign flip happens right here,
        # at the point where it crosses into the rover's convention, not in the
        # internal ramp logic above. Unverified against real hardware as of
        # 2026-11-12 — flip this back if testing shows it's wrong.
        self.bridge.send_manual_command(self._manual_throttle, -self._manual_steering)

    _RAMP_STEP  = 0.08   # per tick toward full deflection — ~1.25 s to max, held continuously
    _DECAY_STEP = 0.20   # per tick toward zero on release — ~0.5 s to stop, faster than the ramp-up

    @staticmethod
    def _ramp(value: float, toward_positive: bool, toward_negative: bool,
              ramp_step: float, decay_step: float, limit: float = 1.0) -> float:
        if toward_positive and not toward_negative:
            return min(limit, round(value + ramp_step, 3))
        if toward_negative and not toward_positive:
            return max(-limit, round(value - ramp_step, 3))
        # Neither held, or both held at once (cancel out) — decay toward 0.
        if value > 0:
            return max(0.0, round(value - decay_step, 3))
        if value < 0:
            return min(0.0, round(value + decay_step, 3))
        return 0.0

    # ------------------------------------------------------------------
    # Chrome helpers
    # ------------------------------------------------------------------
    def _tick_clock(self):
        now = datetime.utcnow().strftime("%H:%M:%S UTC")
        self._clock_label.setText(now)

    def _set_conn_state(self, connected: bool, label: str):
        new_state = "ok" if connected else "off"
        if new_state != getattr(self, "_last_conn_state", None):
            self._conn_dot.setProperty("state", new_state)
            self._conn_dot.style().unpolish(self._conn_dot)
            self._conn_dot.style().polish(self._conn_dot)
            self._conn_label.setText(f"Link: {'online' if connected else 'offline'}")
            self._last_conn_state = new_state

    # ------------------------------------------------------------------
    # Styling
    # ------------------------------------------------------------------
    def _apply_stylesheet(self):
        apply_stylesheet(self)


def apply_stylesheet(widget):
    """Shared dark theme QSS — used by MainWindow and any outline/skeleton
    windows so they stay visually identical without duplicating this block."""
    mono = _mono_family()
    widget.setStyleSheet(f"""
            /* --- Base --- */
            QMainWindow {{
                background: {BG};
            }}
            QWidget#Central, QWidget#Body {{
                background: {BG};
                color: {TEXT};
            }}
            QWidget {{
                color: {TEXT};
                font-family: 'Inter', 'Segoe UI', 'Helvetica Neue', Arial, sans-serif;
                font-size: 12px;
            }}
            QToolTip {{
                background: {PANEL};
                color: {TEXT};
                border: 1px solid {BORDER};
                padding: 4px 6px;
            }}

            /* --- Title bar --- */
            QFrame#TitleBar {{
                background: qlineargradient(x1:0,y1:0,x2:0,y2:1,
                    stop:0 #12171e, stop:1 {BG});
                border-bottom: 1px solid #1e242d;
            }}
            QLabel#TBTitle {{
                color: {TEXT};
                font-size: 13px;
                font-weight: 700;
                letter-spacing: 2px;
            }}
            QLabel#TBSub {{
                color: {TEXT_DIM};
                font-size: 12px;
                letter-spacing: 1px;
            }}
            QLabel#TBMuted {{
                color: {LABEL};
                font-family: "{mono}";
                font-size: 11px;
            }}
            QFrame#TBSep {{
                color: #1e242d;
                background: #1e242d;
                max-width: 1px;
            }}
            QPushButton#StopBtn {{
                background: rgba(248, 81, 73, 0.14);
                border: 1px solid rgba(248, 81, 73, 0.6);
                color: {CRIT};
                padding: 4px 16px;
                font-weight: 700;
                font-size: 11px;
                letter-spacing: 0.8px;
                border-radius: 4px;
            }}
            QPushButton#StopBtn:hover {{ background: rgba(248, 81, 73, 0.24); }}
            QPushButton#StopBtn:pressed {{
                background: rgba(248, 81, 73, 0.4);
                padding: 5px 16px 3px 18px;
            }}
            QPushButton#StopBtn[state="latched"] {{
                background: rgba(210, 153, 34, 0.18);
                border: 1px solid rgba(210, 153, 34, 0.65);
                color: {WARN};
            }}
            QPushButton#StopBtn[state="latched"]:hover {{ background: rgba(210, 153, 34, 0.28); }}
            QLabel#ConnDot {{
                border-radius: 5px;
                background: #222a33;
            }}
            QLabel#ConnDot[state="ok"] {{
                background: {OK};
            }}
            QLabel#ConnDot[state="off"] {{
                background: #2a313c;
            }}

            /* --- Section panels --- */
            QFrame#SectionPanel {{
                background: {PANEL};
                border: 1px solid {BORDER};
                border-radius: 6px;
            }}
            QFrame#PanelHead {{
                background: qlineargradient(x1:0,y1:0,x2:0,y2:1,
                    stop:0 {PANEL_HEAD}, stop:1 {PANEL});
                border-top-left-radius: 6px;
                border-top-right-radius: 6px;
                border-bottom: 1px solid {BORDER};
            }}
            QLabel#PanelTitle {{
                color: {TEXT_DIM};
                font-size: 10px;
                font-weight: 700;
                letter-spacing: 2.5px;
            }}
            QLabel#PanelPill {{
                color: {ACCENT};
                background: rgba(78, 201, 176, 0.12);
                border: 1px solid rgba(78, 201, 176, 0.32);
                border-radius: 9px;
                padding: 1px 8px;
                font-size: 9.5px;
                font-weight: 600;
                letter-spacing: 1.5px;
            }}
            QLabel#PanelPill[kind="warn"] {{
                color: {WARN};
                background: rgba(210, 153, 34, 0.14);
                border: 1px solid rgba(210, 153, 34, 0.4);
            }}
            QLabel#PanelPill[kind="crit"] {{
                color: {CRIT};
                background: rgba(248, 81, 73, 0.14);
                border: 1px solid rgba(248, 81, 73, 0.45);
            }}
            QLabel#PanelPill[kind="off"] {{
                color: {LABEL};
                background: transparent;
                border: 1px solid {BORDER_HI};
            }}
            QLabel#PanelTag {{
                color: {LABEL};
                font-family: "{mono}";
                font-size: 10.5px;
            }}
            QWidget#PanelBody {{
                background: {PANEL};
            }}

            /* --- Video --- */
            QLabel#VideoSurface {{
                background: #0a0d12;
                color: #4b5260;
                border: 1px solid {BORDER};
                border-radius: 4px;
                font-family: "{mono}";
                font-size: 11px;
            }}

            /* --- Map legend --- */
            QLabel#MapLegend {{
                color: {TEXT_DIM};
                font-size: 11px;
            }}

            /* --- Telemetry --- */
            QFrame#TelemGrid {{
                background: {BORDER};
                border: 1px solid {BORDER};
                border-radius: 4px;
            }}
            QFrame#TelemCell {{
                background: {PANEL};
            }}
            QLabel#TelemKey {{
                color: {LABEL};
                font-size: 9.5px;
                font-weight: 600;
                letter-spacing: 1.6px;
            }}
            QLabel#TelemValue {{
                color: {TEXT};
                font-family: "{mono}";
                font-size: 14px;
                font-weight: 500;
            }}
            QLabel#TelemValue[state="ok"]   {{ color: {OK}; }}
            QLabel#TelemValue[state="warn"] {{ color: {WARN}; }}
            QLabel#TelemValue[state="crit"] {{ color: {CRIT}; }}
            QLabel#TelemValue[state="dim"]  {{ color: {TEXT_DIM}; }}

            QLabel#TelemSub {{
                color: {TEXT_DIM};
                font-family: "{mono}";
                font-size: 11px;
                font-weight: 500;
            }}

            QLabel#BattReadout {{
                color: {TEXT};
                font-family: "{mono}";
                font-size: 12px;
                font-weight: 600;
            }}
            QProgressBar#BattBar {{
                background: #0c1016;
                border: 1px solid {BORDER};
                border-radius: 3px;
            }}
            QProgressBar#BattBar::chunk {{
                background: {OK};
                border-radius: 2px;
            }}

            /* --- Alerts --- */
            QListWidget#AlertList {{
                background: #0e1319;
                border: 1px solid {BORDER};
                border-radius: 4px;
                padding: 4px;
                outline: 0;
            }}
            QListWidget#AlertList::item {{
                padding: 3px 4px;
                border-radius: 2px;
            }}
            QListWidget#AlertList::item:selected {{
                background: #1c242f;
                color: {TEXT};
            }}

            /* --- Controls --- */
            QLabel#FormLabel {{
                color: {LABEL};
                font-size: 9.5px;
                font-weight: 600;
                letter-spacing: 1.6px;
            }}
            QLineEdit#FormInput {{
                background: #0e131a;
                border: 1px solid {BORDER};
                border-radius: 4px;
                padding: 6px 9px;
                color: {TEXT};
                font-family: "{mono}";
                font-size: 12px;
                selection-background-color: #1d3a4a;
            }}
            QLineEdit#FormInput:focus {{
                border: 1px solid {ACCENT};
            }}
            QSlider#SpeedSlider::groove:horizontal {{
                height: 4px;
                background: {BORDER};
                border-radius: 2px;
            }}
            QSlider#SpeedSlider::sub-page:horizontal {{
                height: 4px;
                background: {ACCENT};
                border-radius: 2px;
            }}
            QSlider#SpeedSlider::handle:horizontal {{
                width: 14px;
                height: 14px;
                margin: -5px 0;
                background: {TEXT};
                border: 2px solid {ACCENT};
                border-radius: 7px;
            }}
            QLabel#SpeedReadout {{
                color: {TEXT};
                font-family: "{mono}";
                font-size: 12px;
                font-weight: 600;
            }}
            QLabel#KeyHint {{
                color: {TEXT_DIM};
                font-size: 11px;
                padding-top: 2px;
            }}
            QFrame#CtrlDivider {{
                color: {BORDER};
                background: {BORDER};
                max-height: 1px;
                border: none;
                margin: 2px 0 4px;
            }}

            QSplitter#ColSplitter::handle {{
                background: {BORDER};
                height: 4px;
                margin: 4px 0;
                border-radius: 2px;
            }}
            QSplitter#ColSplitter::handle:hover {{ background: {ACCENT}; }}

            /* --- Buttons --- */
            QPushButton {{
                background: #1f2731;
                border: 1px solid {BORDER_HI};
                border-radius: 4px;
                color: {TEXT};
                padding: 6px 12px;
                font-weight: 500;
            }}
            QPushButton:hover   {{ background: #262f3b; border-color: #3b465a; }}
            QPushButton:pressed {{ background: #151b23; }}
            QPushButton:disabled {{ color: {LABEL}; background: #161b22; }}

            QPushButton#GhostBtn {{
                background: transparent;
                color: {TEXT_DIM};
                border: 1px solid {BORDER};
            }}
            QPushButton#GhostBtn:hover {{
                background: #1c232c;
                color: {TEXT};
            }}

            QPushButton#PrimaryBtn {{
                background: rgba(78, 201, 176, 0.14);
                border: 1px solid rgba(78, 201, 176, 0.4);
                color: {ACCENT};
                font-weight: 600;
            }}
            QPushButton#PrimaryBtn:hover {{
                background: rgba(78, 201, 176, 0.22);
            }}
            QPushButton#PrimaryBtn[state="pending"] {{
                background: rgba(210, 153, 34, 0.18);
                border: 1px solid rgba(210, 153, 34, 0.5);
                color: {WARN};
            }}
            QPushButton#PrimaryBtn[state="confirmed"] {{
                background: rgba(63, 185, 80, 0.18);
                border: 1px solid rgba(63, 185, 80, 0.5);
                color: {OK};
            }}

            QPushButton#OverrideBtn {{
                background: #1f2731;
                border: 1px solid {BORDER_HI};
                color: {TEXT};
                padding: 8px 12px;
                font-weight: 600;
                letter-spacing: 0.5px;
            }}
            QPushButton#OverrideBtn:hover {{ background: #262f3b; }}
            QPushButton#OverrideBtn[state="on"] {{
                background: rgba(210, 153, 34, 0.2);
                border: 1px solid rgba(210, 153, 34, 0.55);
                color: {WARN};
            }}

            QPushButton#MissionGoBtn {{
                background: rgba(78, 201, 176, 0.12);
                border: 1px solid rgba(78, 201, 176, 0.45);
                color: {ACCENT};
                padding: 8px 6px;
                font-weight: 600;
            }}
            QPushButton#MissionGoBtn:hover {{ background: rgba(78, 201, 176, 0.2); }}
            QPushButton#MissionGoBtn:pressed {{
                background: rgba(78, 201, 176, 0.32);
                border: 1px solid {ACCENT};
                padding: 9px 6px 7px 8px;
            }}
            QPushButton#MissionGoBtn:disabled {{
                background: {PANEL_HEAD};
                border: 1px solid {BORDER};
                color: {TEXT_DIM};
            }}

            QPushButton#MissionHomeBtn {{
                background: #1f2731;
                border: 1px solid {ACCENT_B};
                color: {ACCENT_B};
                padding: 8px 6px;
                font-weight: 600;
            }}
            QPushButton#MissionHomeBtn:hover {{ background: #262f3b; }}
            QPushButton#MissionHomeBtn:pressed {{
                background: #2e3a4a;
                border: 1px solid {ACCENT_B};
                padding: 9px 6px 7px 8px;
            }}
            QPushButton#MissionHomeBtn:disabled {{
                background: {PANEL_HEAD};
                border: 1px solid {BORDER};
                color: {TEXT_DIM};
            }}

            /* --- Status bar --- */
            QStatusBar#StatusBar {{
                background: #0a0e13;
                color: {TEXT_DIM};
                border-top: 1px solid #1e242d;
                font-family: "{mono}";
                font-size: 11px;
                padding: 2px 8px;
            }}
            QStatusBar#StatusBar::item {{
                border: none;
            }}

            /* --- Scrollbars (dark, minimal) --- */
            QScrollBar:vertical {{
                background: transparent;
                width: 10px;
                margin: 2px;
            }}
            QScrollBar::handle:vertical {{
                background: #2a313c;
                border-radius: 4px;
                min-height: 24px;
            }}
            QScrollBar::handle:vertical:hover {{ background: #3b465a; }}
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
                height: 0; background: none;
            }}
            QScrollBar:horizontal {{
                background: transparent;
                height: 10px;
                margin: 2px;
            }}
            QScrollBar::handle:horizontal {{
                background: #2a313c;
                border-radius: 4px;
                min-width: 24px;
            }}
            QScrollBar::handle:horizontal:hover {{ background: #3b465a; }}
            QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal {{
                width: 0; background: none;
            }}
        """)
