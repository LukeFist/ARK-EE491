"""
gui_outline.py - Structure-only version of the ARK HMI.

Same panel layout and visual language as gui.py (title bar, video, tactical
map, telemetry, alerts, operator controls, status bar) but with no data
wired in — no DataBridge, no CLDP/Vision connection. Every value is a
placeholder ("—" / "AWAITING STREAM" / "0 EVENTS" / etc).

Purpose: let the layout be reviewed and tweaked (panel sizes, fields,
styling) independently of the live pipeline. Once real data is ready,
wire a DataBridge into this window the same way MainWindow does in gui.py
(see on_state_update there for the field-by-field mapping).
"""

from PyQt5.QtWidgets import (
    QMainWindow, QWidget, QHBoxLayout, QVBoxLayout, QFrame,
    QLabel, QPushButton, QLineEdit, QListWidget,
    QGridLayout, QProgressBar, QStatusBar, QSizePolicy,
)
from PyQt5.QtCore import Qt, QTimer
from datetime import datetime

from gui import SectionPanel, TelemetryCell, apply_stylesheet
from map_panel import MapPanel


class OutlineWindow(QMainWindow):
    """Static wireframe of the ARK HMI — layout only, no live data."""

    def __init__(self):
        super().__init__()
        self.setWindowTitle("ARK — Ground Control Station (Outline)")
        self.setMinimumSize(1280, 780)
        self.resize(1440, 860)

        self._build_ui()
        apply_stylesheet(self)

        self._clock_timer = QTimer(self)
        self._clock_timer.timeout.connect(self._tick_clock)
        self._clock_timer.start(1000)
        self._tick_clock()

    # ------------------------------------------------------------------
    # Layout construction — mirrors gui.py's MainWindow._build_ui
    # ------------------------------------------------------------------
    def _build_ui(self):
        central = QWidget()
        central.setObjectName("Central")
        self.setCentralWidget(central)

        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        root.addWidget(self._build_titlebar())

        body = QWidget()
        body.setObjectName("Body")
        body_layout = QHBoxLayout(body)
        body_layout.setContentsMargins(12, 12, 12, 12)
        body_layout.setSpacing(12)

        left_col = QVBoxLayout()
        left_col.setSpacing(12)
        left_col.addWidget(self._build_video_panel(), stretch=3)
        left_col.addWidget(self._build_map_panel(),   stretch=4)
        left_widget = QWidget()
        left_widget.setLayout(left_col)
        body_layout.addWidget(left_widget, stretch=3)

        right_col = QVBoxLayout()
        right_col.setSpacing(12)
        right_col.addWidget(self._build_telemetry_panel(), stretch=2)
        right_col.addWidget(self._build_alert_panel(),     stretch=2)
        right_col.addWidget(self._build_control_panel(),   stretch=1)
        right_widget = QWidget()
        right_widget.setLayout(right_col)
        body_layout.addWidget(right_widget, stretch=2)

        root.addWidget(body, stretch=1)

        self.status_bar = QStatusBar()
        self.status_bar.setObjectName("StatusBar")
        self.status_bar.setSizeGripEnabled(False)
        self.setStatusBar(self.status_bar)
        self.status_bar.showMessage("  DISCONNECTED   │   No data source connected")

    # -- Title bar -----------------------------------------------------
    def _build_titlebar(self) -> QWidget:
        bar = QFrame()
        bar.setObjectName("TitleBar")
        bar.setFixedHeight(38)
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(14, 0, 14, 0)
        lay.setSpacing(10)

        conn_dot = QLabel()
        conn_dot.setObjectName("ConnDot")
        conn_dot.setFixedSize(10, 10)
        conn_dot.setProperty("state", "off")
        lay.addWidget(conn_dot)

        title = QLabel("ARK")
        title.setObjectName("TBTitle")
        lay.addWidget(title)

        sub = QLabel("Ground Control Station — Outline")
        sub.setObjectName("TBSub")
        lay.addWidget(sub)

        lay.addWidget(self._tb_sep())

        conn_label = QLabel("Link: offline")
        conn_label.setObjectName("TBMuted")
        lay.addWidget(conn_label)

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

        panel.body_layout().setContentsMargins(8, 8, 8, 8)

        video_label = QLabel("No video signal\nVision pipeline is not connected")
        video_label.setObjectName("VideoSurface")
        video_label.setAlignment(Qt.AlignCenter)
        video_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        panel.body_layout().addWidget(video_label)

        return panel

    # -- Map -----------------------------------------------------------
    def _build_map_panel(self) -> QWidget:
        panel = SectionPanel("Tactical Map")
        panel.set_pill("AIS · VISION", "off")
        panel.set_tag("wheel: zoom")

        panel.body_layout().setContentsMargins(8, 8, 8, 8)

        # MapPanel draws its grid/rings/self-marker with no state set — an
        # empty tactical map is exactly the "outline" look we want here.
        map_widget = MapPanel()
        panel.body_layout().addWidget(map_widget, stretch=1)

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

    # -- Telemetry -------------------------------------------------------
    def _build_telemetry_panel(self) -> QWidget:
        panel = SectionPanel("Telemetry")
        panel.set_pill("LINK WAITING", "off")
        panel.set_tag("CLDP · 1 Hz")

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
            ("Mission",        ""),
            ("Cross-Track",    " m"),
        ]
        for idx, (name, unit) in enumerate(fields):
            cell = TelemetryCell(name, unit)
            if name == "Heading":
                # Reserved slot for the 16-point compass label (v2) — still a
                # placeholder here since the outline has no live heading value.
                cell.set_sub("—")
            r, c = divmod(idx, 2)
            grid.addWidget(cell, r, c)

        panel.body_layout().addWidget(grid_host)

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
        battery_readout = QLabel("--%")
        battery_readout.setObjectName("BattReadout")
        batt_top.addWidget(battery_readout)
        batt_lay.addLayout(batt_top)

        battery_bar = QProgressBar()
        battery_bar.setObjectName("BattBar")
        battery_bar.setRange(0, 100)
        battery_bar.setValue(0)
        battery_bar.setTextVisible(False)
        battery_bar.setFixedHeight(6)
        batt_lay.addWidget(battery_bar)

        panel.body_layout().addWidget(batt_box)
        panel.body_layout().addStretch(1)

        return panel

    # -- Alerts ----------------------------------------------------------
    def _build_alert_panel(self) -> QWidget:
        panel = SectionPanel("Alerts")
        panel.set_pill("0 EVENTS", "off")

        alert_list = QListWidget()
        alert_list.setObjectName("AlertList")
        alert_list.setWordWrap(True)
        alert_list.setFrameShape(QFrame.NoFrame)
        panel.body_layout().addWidget(alert_list, stretch=1)

        row = QHBoxLayout()
        row.addStretch(1)
        clear_btn = QPushButton("Clear Alerts")
        clear_btn.setObjectName("GhostBtn")
        clear_btn.setEnabled(False)
        row.addWidget(clear_btn)
        panel.body_layout().addLayout(row)

        return panel

    # -- Controls ---------------------------------------------------------
    def _build_control_panel(self) -> QWidget:
        panel = SectionPanel("Operator Controls")
        panel.set_pill("AUTO", "off")

        panel.body_layout().setSpacing(12)

        gps_label = QLabel("GPS TARGET")
        gps_label.setObjectName("FormLabel")
        panel.body_layout().addWidget(gps_label)

        gps_row = QHBoxLayout()
        gps_row.setSpacing(6)
        lat_input = QLineEdit()
        lat_input.setPlaceholderText("Latitude")
        lat_input.setObjectName("FormInput")
        lat_input.setEnabled(False)
        lon_input = QLineEdit()
        lon_input.setPlaceholderText("Longitude")
        lon_input.setObjectName("FormInput")
        lon_input.setEnabled(False)
        send_btn = QPushButton("Send")
        send_btn.setObjectName("PrimaryBtn")
        send_btn.setEnabled(False)
        gps_row.addWidget(lat_input, 1)
        gps_row.addWidget(lon_input, 1)
        gps_row.addWidget(send_btn)
        panel.body_layout().addLayout(gps_row)

        ov_label = QLabel("MANUAL OVERRIDE")
        ov_label.setObjectName("FormLabel")
        panel.body_layout().addWidget(ov_label)

        override_btn = QPushButton("Enable Manual Override")
        override_btn.setObjectName("OverrideBtn")
        override_btn.setCheckable(True)
        override_btn.setEnabled(False)
        panel.body_layout().addWidget(override_btn)

        panel.body_layout().addStretch(1)

        return panel

    # ------------------------------------------------------------------
    def _tick_clock(self):
        now = datetime.utcnow().strftime("%H:%M:%S UTC")
        self._clock_label.setText(now)
