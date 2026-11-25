"""Native CSC16 viewer for the shared compact binary protocol.

MQTT callbacks only enqueue bounded events. Widgets are touched by Qt's main
thread. Assessment commands are diagnostic-only; opt-in bench driving requires
the separate test firmware and local physical permission.
"""
import argparse
import os
import queue
import sys
import threading
import time
from pathlib import Path
from PySide6.QtCore import QEvent, QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QFontDatabase, QPainter, QPen
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QFileDialog,
    QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMenu,
    QMessageBox, QPlainTextEdit, QPushButton, QScrollArea, QSpinBox,
    QSizePolicy, QSplitter, QTabWidget, QToolButton, QVBoxLayout, QWidget)
from serial.tools import list_ports
from common import Settings, TelemetryState, decode, encode_command, fault_labels, new_client, wire, debug_wire
from provision_robot import encode_profile, transact
from credential_store import forget_passwords, load_passwords, profile_identity, save_passwords
from manual_controls import MANUAL_WHEEL_TARGETS, ManualSession, readiness_message, manual_result_message
from sensor_logging import DebugLogStore
from debug_log_panel import DebugLogPanel
from obstacle_view import ObstacleView as ScanPlot
from dashboard_theme import STYLESHEET
from drive_pad import DrivePad
from sonar_profile import bench_edge_scan, coarse_scan, edge_follow_up, scan_position_total, sweep_result, sweep_running
from operator_requests import StoppedScanRequest, scan_blocker
from bypass_status import BypassStatus, CARD_FIELDS as BYPASS_FIELDS
from width_probe_status import WidthProbeStatus, REASONS as WIDTH_PROBE_REASONS
from obstacle_bypass_status import ObstacleBypassStatus
from sensor_readouts import ImuReadouts, IMU_READOUTS, SensorReadouts, SENSOR_READOUTS, SENSOR_RULES
from sensor_workflows import (AutoScanPanel, CalibrationDialog, AUTO_SCAN_STATES,
    CALIBRATION_STATES, SERVO_PWM_STATES, label_enum)

NAV_STATES = tuple(name.replace("_", " ") for name in wire.NAV_STATES)
LINE_STATES = tuple(name.replace("_", " ") for name in wire.LINE_STATES)
HUMP_STATES = tuple(name.replace("_", " ") for name in wire.HUMP_STATES)
MOTION_EVENTS = tuple(name.replace("_", " ") for name in wire.MOTION_EVENTS)
SCAN_STATUS = ("IDLE • click Scan while stopped", "QUEUED", "SCANNING • keep robot still", "COMPLETE",
               "PARTIAL • some rays/boundaries unavailable", "NO VALID RETURNS", "DISABLED", "ABORTED")
SCAN_PHASES = ("FORWARD", "COARSE", "FINE", "FULL")


def configure_font(app):
    # Offscreen Windows processes may not discover installed fonts by family.
    # Load the existing OS font explicitly; no font download/install is needed.
    candidates = (Path(os.environ.get("WINDIR", "C:/Windows"))/"Fonts"/"segoeui.ttf",
                  Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"))
    for candidate in candidates:
        if candidate.is_file():
            identifier = QFontDatabase.addApplicationFont(str(candidate))
            families = QFontDatabase.applicationFontFamilies(identifier) if identifier >= 0 else []
            if families:
                app.setFont(QFont(families[0], 9))
                return


class Dashboard(QMainWindow):
    def __init__(self, settings=None, profile_path=None):
        super().__init__()
        self.setWindowTitle("CSC16 • RoboCar telemetry")
        self.resize(1366, 900)
        self.setMinimumSize(760, 600)
        self.setStyleSheet(STYLESHEET)
        self.client = None
        self.generation = 0
        self.events = queue.Queue(maxsize=256)
        self.state = TelemetryState()
        self.settings = settings or Settings()
        self.inputs = {}
        self.values = {}
        self.usb_busy = False
        self.closed = False
        self.event_drops = 0
        self.manual = ManualSession()
        self.debug_logs = DebugLogStore()
        self._body_scan_snapshot = None
        self._last_robot_status = None
        self._last_manual_operation = None
        self._manual_arm_started = None
        self._manual_arm_accepted = False
        self._manual_intent_at = None
        self._manual_intent_accepted = False
        self._stop_pending = False
        self._stop_request = None
        self._manual_error = None
        self._last_arm_sequence = None
        self._last_profile_analysis = None
        self.calibration_dialog = None
        self._feature_commands = {}
        self._manual_command_sequences = {}
        self._manual_result_key = None
        self._manual_stop_report_key = None
        self._robot_stop_detail = None
        self._manual_arm_uptime = None
        self._network_snapshot = None
        self._edge_scan_snapshot = None
        self._wheel_snapshot = None
        self.scan_request = StoppedScanRequest()
        self.bypass = BypassStatus()
        self.width_probe = WidthProbeStatus()
        self.obstacle_bypass = ObstacleBypassStatus()
        self.imu_readouts = ImuReadouts()
        self.sensor_readouts = SensorReadouts()
        self._subscription_results = {}
        root = QWidget()
        root.setObjectName("dashboardRoot")
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        layout.setContentsMargins(18, 12, 18, 12)
        layout.setSpacing(8)
        heading = QHBoxLayout()
        title = QLabel("RoboCar telemetry")
        title.setObjectName("pageTitle")
        heading.addWidget(title)
        heading.addStretch()
        self.source = QLabel("NO ROBOT DATA")
        heading.addWidget(self.source)
        self.setup_toggle = QToolButton()
        self.setup_toggle.setText("Connection settings")
        self.setup_toggle.setCheckable(True)
        heading.addWidget(self.setup_toggle)
        layout.addLayout(heading)
        subtitle = QLabel("Pico W + Robo Pico   /   live sensor telemetry and MQTT bench diagnostics")
        subtitle.setObjectName("subtitle")
        subtitle.setWordWrap(True)
        layout.addWidget(subtitle)
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.status.setStyleSheet("padding: 9px 12px; background: #e1eaf3; border-radius: 7px; color: #31526e;")
        layout.addWidget(self.status)
        self.workspace_split = QSplitter(Qt.Orientation.Vertical)
        layout.addWidget(self.workspace_split, 1)
        self.main_tabs = QTabWidget()
        self.main_tabs.setUsesScrollButtons(True)
        self.workspace_split.addWidget(self.main_tabs)
        self.value_mirrors = {}
        overview, overview_layout = self._scroll_page("overview")
        self.main_tabs.addTab(overview, "All sensors overview")
        overview_grid = QGridLayout()
        overview_grid.setSpacing(12)
        overview_layout.addLayout(overview_grid)
        mission_fields = (("state", "Navigation"), ("act", "Current action"), ("line_state", "Line state"),
            ("line_left", "Left IR"), ("line_right", "Right IR"), ("barcode", "Last barcode"),
            ("safety_stop", "Safety hold"), ("motor_stopped", "Motors stopped"),
            ("line_readout_status", "IR readout status"), ("line_age_ms", "Line reading age"), ("barcode_dropped_edges", "Barcode dropped edges"),
            ("start_blockers", "Local start readiness"))
        wheel_fields = (("left_speed", "Left speed"), ("right_speed", "Right speed"),
            ("left_distance_mm", "Left travel"), ("right_distance_mm", "Right travel"),
            ("left_count", "Left encoder"), ("right_count", "Right encoder"),
            ("valid", "Last encoder report"), ("motion_readout_status", "Wheel readout status"), ("motion_busy", "Motion request"),
            ("left_target", "Left target"), ("right_target", "Right target"),
            ("left_invalid", "Left invalid encoder transitions"), ("right_invalid", "Right invalid encoder transitions"),
            ("motion_age_ms", "Motion reading age"))
        overview_grid.addWidget(self._data_card("Mission / line sensing", mission_fields), 0, 0)
        overview_grid.addWidget(self._data_card("Wheels / encoder feedback", wheel_fields), 0, 1)
        overview_grid.addWidget(self._data_card("Ultrasonic overview", (
            ("distance", "Forward distance"), ("range_readout_status", "Range readout status"), ("scan_status", "Scan result"),
            ("estimated_object_width", "Object width · acoustic estimate"),
            ("sampled_acoustic_span", "Observed return span"), ("range_age_ms", "Forward reading age"),
            ("profile_age_ms", "Last scan age"), ("scan_progress", "Scan progress"),
            ("scan_duration_ms", "Last completed sweep"), ("auto_scan_state", "Auto scan state"),
            ("servo_pwm_status", "Servo signal registers"))), 1, 0)
        overview_grid.addWidget(self._data_card("Orientation overview", (
            ("pitch_deg", "Pitch"), ("roll_deg", "Roll"), ("heading_deg", "Magnetic heading"),
            ("imu_health", "Last IMU report"), ("imu_readout_status", "Readout status"), ("imu_age_ms", "IMU reading age"),
            ("imu_calibration", "Accel calibration"), ("imu_calibration_status", "Calibration workflow"),
            ("motion_event", "IMU motion class"), ("hump_state", "Hump state"),
            ("maximum_height_mm", "Highest hump · estimate"), ("current_height_mm", "Current height · estimate"))), 1, 1)
        overview_grid.addWidget(self._data_card("Wi-Fi / MQTT / robot liveness", (
            ("broker_state", "Desktop broker connection"), ("robot_heartbeat", "Robot heartbeat"),
            ("wifi_connected", "Robot Wi-Fi connection"), ("mqtt_connected", "Robot MQTT connection"),
            ("wifi_phase", "Robot Wi-Fi phase"), ("ip_addr", "Robot IPv4 address"),
            ("telemetry_age_ms", "Telemetry receive age"), ("network_age_ms", "Robot link report age"))), 2, 0)
        overview_grid.addWidget(self._data_card("Navigation / safety / command feedback", (
            ("state", "Navigation"), ("act", "Current action"), ("safety_stop", "Safety hold"),
            ("motor_stopped", "Motors stopped"), ("motion_busy", "Motion request"),
            ("motion_failed", "Motion failure"), ("fault_labels", "Reported faults"),
            ("manual_result", "Last manual command result"), ("manual_result_sequence", "Manual result sequence"))), 2, 1)
        # Mission firmware only: adaptive bypass and line recovery (bypass_status.py).
        overview_grid.addWidget(self._data_card("Obstacle bypass / line recovery · mission", BYPASS_FIELDS), 3, 0, 1, 2)
        self.faults = QLabel("Faults: unknown")
        self.faults.setWordWrap(True)
        self.faults.setStyleSheet("padding: 12px; background: #ffffff; border: 1px solid #dbe4ed; border-radius: 7px;")
        overview_layout.addWidget(self.faults)
        overview_layout.addStretch()

        sonar, sonar_layout = self._scroll_page("ultrasonic")
        self.main_tabs.addTab(sonar, "Ultrasonic")
        sonar_heading = QLabel("Obstacle scan  /  width and projected acoustic returns")
        sonar_heading.setStyleSheet("font-size: 16px; font-weight: 600; color: #244e6d;")
        sonar_heading.setWordWrap(True)
        sonar_layout.addWidget(sonar_heading)
        self.auto_scan = AutoScanPanel()
        self.auto_scan.apply_requested.connect(self.apply_auto_scan)
        self.width_summary = QLabel("Estimated object width: scan required")
        self.width_summary.setObjectName("widthSummary")
        self.width_summary.setWordWrap(True)
        self.width_summary.setStyleSheet("padding: 12px; background: #e0f1ed; border: 1px solid #bedfd6; border-radius: 7px; color: #136751; font-weight: 600; font-size: 15px;")
        sonar_layout.addWidget(self.width_summary)
        self.scan_feedback = QLabel("No stopped scan requested in this dashboard session.")
        self.scan_feedback.setWordWrap(True)
        self.scan_feedback.setObjectName("subtitle")
        sonar_layout.addWidget(self.scan_feedback)
        sonar_split = self.sonar_split = QSplitter(Qt.Orientation.Horizontal)
        sonar_split.setChildrenCollapsible(False)
        sonar_layout.addWidget(sonar_split)
        self.scan_plot = ScanPlot()
        self.scan_plot.setMinimumWidth(320)
        self.scan_plot.setMinimumHeight(300)
        # Width and interpretation also have dedicated information fields. Keep
        # the drawing tall enough for a useful top-down scale on laptop screens.
        for detail in (self.scan_plot.summary, self.scan_plot.details, self.scan_plot.limit):
            detail.hide()
        sonar_split.addWidget(self.scan_plot)
        sonar_info = self._data_card("Ultrasonic information", (
            ("ultrasonic_enabled", "Acquisition"), ("distance", "Forward distance"), ("range_readout_status", "Range readout status"), ("range_age_ms", "Forward reading age"),
            ("scan_phase", "Scan phase"), ("scan_status", "Scan result"),
            ("scan_valid_rays", "Valid profile rays"), ("profile_age_ms", "Profile age"),
            ("scan_progress", "Scan progress"), ("scan_elapsed_ms", "Current scan elapsed"),
            ("scan_30_cm", "30° return"), ("scan_60_cm", "60° return"),
            ("scan_90_cm", "90° return"), ("scan_120_cm", "120° return"), ("scan_150_cm", "150° return"),
            ("fine_window", "Fine region · 5° steps"),
            ("fine_sample_0", "Fine reading F1"), ("fine_sample_1", "Fine reading F2"),
            ("fine_sample_2", "Fine reading F3"), ("fine_sample_3", "Fine reading F4"),
            ("fine_sample_4", "Fine reading F5"), ("fine_location", "Fine minimum return"),
            ("scan_duration_ms", "Last completed scan duration"), ("auto_scan_period_ms", "Auto scan minimum interval"),
            ("auto_scan_state", "Auto scan state"), ("servo_pwm_status", "Servo signal registers"),
            ("servo_pulse_us", "Servo pulse compare register"),
            ("scan_angle_deg", "Requested servo angle"), ("closest_distance_cm", "Closest return"),
            ("estimated_object_width", "Estimated object width · acoustic"),
            ("sampled_acoustic_span", "Observed return span"),
            ("physical_object_width", "Calibrated physical width"),
            ("left_clearance_cm", "Left clearance"), ("right_clearance_cm", "Right clearance")))
        sonar_info.setMinimumWidth(260)
        info_scroll, info_layout = self._scroll_page("ultrasonicInfo")
        # Include the vertical scrollbar and inner page margins in the minimum.
        info_scroll.setMinimumWidth(320)
        info_layout.addWidget(self._data_card("Stage 3 · obstacle profiling", (
            ("profiling_status", "Profiling status"), ("profile_location", "Nearest detected surface"),
            ("profile_position", "Surface position · cm"), ("profile_center", "Estimated front-face centre"),
            ("profile_width", "Estimated width · acoustic"), ("profile_width_bracket", "Angular sampling bracket"),
            ("profile_left_edge", "Left edge angles"), ("profile_right_edge", "Right edge angles"),
            ("profile_span", "Observed surface span"), ("profile_quality", "Confidence / limits"))))
        info_layout.addWidget(self.auto_scan)
        info_layout.addWidget(sonar_info)
        self.scan_explanation = QLabel()
        self.scan_explanation.setWordWrap(True)
        self.scan_explanation.setObjectName("subtitle")
        info_layout.addWidget(self.scan_explanation)
        sonar_split.addWidget(info_scroll)
        sonar_split.setSizes([650, 350])
        note = QLabel("Requested angle has no physical position feedback. A powered servo on GP12 must actually rotate the sensor. "
                      "Estimated width uses measured background edges or tentative repeated no-return edges. No-return estimates have low confidence and do not establish clearance.")
        note.setObjectName("subtitle")
        note.setWordWrap(True)
        info_layout.addWidget(note)
        info_layout.addStretch()
        sonar_layout.addStretch()

        imu_page, imu_layout = self._scroll_page("imu")
        self.main_tabs.addTab(imu_page, "IMU / terrain")
        imu_layout.addWidget(self._data_card("Orientation, health / terrain", (
            ("pitch_deg", "Pitch"), ("roll_deg", "Roll"), ("heading_deg", "Heading"),
            ("turn_rate_dps", "Derived turn rate"), ("hump_state", "Hump state"),
            ("maximum_height_mm", "Highest hump · estimate"), ("current_height_mm", "Current height · estimate"),
            ("motion_event", "IMU motion class"), ("height_source", "Height method"),
            ("imu_health", "Last IMU report"), ("imu_readout_status", "Readout status"), ("imu_calibration", "Accel calibration"),
            ("imu_age_ms", "IMU reading age"), ("imu_heading_source", "Heading / turn source"),
            ("imu_calibration_status", "Calibration workflow"), ("imu_calibration_progress", "Calibration samples"))))
        imu_note = QLabel("Heading comes from a magnetometer; turn rate is derived from heading changes. "
                         "Motor interference, mounting axes and calibration affect accuracy. Hump height remains an estimate.")
        imu_note.setWordWrap(True)
        imu_note.setObjectName("subtitle")
        imu_layout.addWidget(imu_note)
        imu_layout.addStretch()

        self.log_tabs = QTabWidget()
        self.debug_panel = DebugLogPanel(self.debug_logs)
        self.log_tabs.addTab(self.debug_panel, "Sensor debug logs")
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(200)
        self.log_tabs.addTab(self.log, "Connection / packet console")
        logs_scroll, logs_layout = self._scroll_page("logs")
        logs_layout.addWidget(self.log_tabs, 1)
        self.log_tabs.setMinimumHeight(310)
        self.main_tabs.addTab(logs_scroll, "Debug logs")

        setup, setup_layout = self._scroll_page("connection")
        self.setup_index = self.main_tabs.addTab(setup, "Connection / USB")
        tabs = self.setup_tabs = QTabWidget()
        setup_layout.addWidget(tabs)
        setup_layout.addStretch()
        self.setup_toggle.toggled.connect(lambda checked: self.main_tabs.setCurrentIndex(self.setup_index if checked else 0))
        self.main_tabs.currentChanged.connect(self._page_changed)
        connection = QWidget()
        profile = QGridLayout(connection)
        profile.setContentsMargins(12, 10, 12, 10)
        fields = (("host", "Broker host / LAN IP"), ("port", "Broker port"),
                  ("username", "MQTT username"), ("password", "MQTT password • not in profile"),
                  ("wifi_ssid", "Robot Wi-Fi SSID"), ("wifi_password", "Wi-Fi password • not in profile"),
                  ("telemetry_topic", "Telemetry topic"), ("heartbeat_topic", "Heartbeat topic"),
                  ("command_topic", "Command topic"), ("ca_file", "CA certificate • PC TLS only"))
        for i, (name, label) in enumerate(fields):
            widget = QSpinBox() if name == "port" else QLineEdit()
            if name == "port":
                widget.setRange(1, 65535)
            if "password" in name:
                widget.setEchoMode(QLineEdit.EchoMode.Password)
            self.inputs[name] = widget
            row, col = i // 2 * 2, i % 2
            caption = QLabel(label)
            caption.setWordWrap(True)
            caption.setObjectName("fieldCaption")
            widget.setMinimumWidth(0)
            profile.addWidget(caption, row, col)
            profile.addWidget(widget, row+1, col)
        self.wifi_auth = QComboBox()
        self.wifi_auth.addItems(("Open Wi-Fi", "WPA2 personal"))
        for key in ("host", "username"):
            self.inputs[key].textChanged.connect(self.inputs["password"].clear)
        self.inputs["port"].valueChanged.connect(self.inputs["password"].clear)
        self.inputs["wifi_ssid"].textChanged.connect(self.inputs["wifi_password"].clear)
        self.wifi_auth.currentIndexChanged.connect(self.inputs["wifi_password"].clear)
        profile.addWidget(QLabel("Robot Wi-Fi security"), 10, 0)
        profile.addWidget(self.wifi_auth, 11, 0)
        self.tls = QCheckBox("Verified TLS for PC connection")
        self.remember_passwords = QCheckBox("Remember passwords on this PC")
        self.remember_passwords.setEnabled(os.name == "nt")
        self.remember_passwords.setToolTip("Optional Windows DPAPI-encrypted local sidecar; passwords never enter the shared JSON profile")
        security = QVBoxLayout()
        security.addWidget(self.tls)
        security.addWidget(self.remember_passwords)
        profile.addLayout(security, 10, 1, 2, 1)
        self.connect_button = QPushButton("Connect to broker")
        self.connect_button.setObjectName("primary")
        self.connect_button.clicked.connect(self.toggle_connection)
        self.load_button = QPushButton("Load PC profile")
        self.load_button.clicked.connect(self.load_profile)
        save = QPushButton("Save PC profile")
        save.clicked.connect(self.save_profile)
        buttons = QHBoxLayout()
        for button in (self.connect_button, self.load_button, save):
            buttons.addWidget(button)
        profile.addLayout(buttons, 12, 0, 1, 2)
        profile.setColumnStretch(0, 1)
        profile.setColumnStretch(1, 1)
        tabs.addTab(connection, "Connection profile")

        usb = QWidget()
        usb_layout = QVBoxLayout(usb)
        usb_note = QLabel("Use the normal USB serial port after flashing. Apply loads Wi-Fi and broker settings into RAM. "
                         "Save on robot makes the settings survive a restart while disarmed.")
        usb_note.setWordWrap(True)
        usb_layout.addWidget(usb_note)
        port_row = QGridLayout()
        self.serial_port = QComboBox()
        self.serial_port.setEditable(True)
        refresh = QPushButton("Refresh ports")
        refresh.clicked.connect(self.refresh_ports)
        self.apply_button = QPushButton("Apply to robot • RAM")
        self.apply_button.clicked.connect(self.apply_usb)
        self.save_robot = QPushButton("Save on robot")
        self.save_robot.clicked.connect(self.save_usb)
        port_row.addWidget(QLabel("USB serial port"), 0, 0)
        port_row.addWidget(self.serial_port, 0, 1)
        port_row.addWidget(refresh, 0, 2)
        port_row.addWidget(self.apply_button, 1, 1)
        port_row.addWidget(self.save_robot, 1, 2)
        port_row.setColumnStretch(1, 1)
        usb_layout.addLayout(port_row)
        self.usb_status = QLabel("No USB action performed. No movement controls are provided here.")
        self.usb_status.setWordWrap(True)
        usb_layout.addWidget(self.usb_status)
        usb_layout.addStretch()
        tabs.addTab(usb, "Robot USB setup")
        bench = self.manual_panel = DrivePad()
        self.manual_check = bench.session_check
        self.manual_start = bench.start_button
        self.manual_stop_button = bench.stop_button
        self.manual_buttons = bench.buttons
        self.manual_status = bench.status_label
        self.manual_check.toggled.connect(self.manual_opt_in)
        bench.arm_requested.connect(self.manual_arm)
        bench.stop_requested.connect(self.manual_stop)
        bench.direction_pressed.connect(self.manual_press)
        bench.direction_released.connect(self.manual_release)
        help_page = QWidget()
        help_layout = QVBoxLayout(help_page)
        explanation = QLabel("Flash robocar_mqtt_bench.uf2 for MQTT movement. Lift the wheels for initial tests.\n"
            "Click START / ENABLE. Hold an arrow for 10 cm/s straight or 6 cm/s per wheel turning. Release to stop.\n"
            "GP21 is the local stop. Arming is stationary; movement needs fresh range. Forward and turns stop at 15 cm or less.\n"
            "Connection loss, stale data, focus loss or an expired 500 ms command lease stops the session.\n"
            "The assessment image accepts diagnostic/configuration commands only.")
        explanation.setWordWrap(True)
        help_layout.addWidget(explanation)
        help_layout.addStretch()
        tabs.addTab(help_page, "Manual test help")
        commands = QGridLayout()
        self.command = QComboBox()
        self.command.addItems(("REQUEST_STATUS", "SET_TELEMETRY_RATE"))
        self.rate = QSpinBox()
        self.rate.setRange(100, 10000)
        self.rate.setValue(200)
        self.rate.setSuffix(" ms")
        self.send = QPushButton("Send diagnostic")
        self.send.clicked.connect(self.send_command)
        for column, widget in enumerate((self.command, self.rate, self.send)):
            commands.addWidget(widget, 0, column)
        self.scan_button = QPushButton("Scan while stopped")
        self.scan_button.setEnabled(False)
        self.scan_button.clicked.connect(self.request_scan)
        self.scan_button.setObjectName("primary")
        commands.addWidget(self.scan_button, 0, 3)
        self.calibrate_button = QToolButton()
        self.calibrate_button.setText("Calibrate…")
        self.calibrate_button.setPopupMode(QToolButton.ToolButtonPopupMode.MenuButtonPopup)
        self.calibrate_button.setToolTip("Open the current sensor's workflow; use the arrow to choose another sensor.")
        self.calibrate_button.clicked.connect(lambda: self.show_calibration())
        calibration_menu = QMenu(self.calibrate_button)
        for index, caption in enumerate(("IMU · level bias calibration", "Ultrasonic · 10-reading reference check",
                                          "Wheel encoders · measured-distance trial", "IR / barcode · surface and signal checks")):
            action = calibration_menu.addAction(caption)
            action.triggered.connect(lambda checked=False, tab=index: self.show_calibration(tab))
        self.calibrate_button.setMenu(calibration_menu)
        commands.addWidget(self.calibrate_button, 0, 4)
        commands.setColumnStretch(0, 1)
        layout.addLayout(commands)
        self.mission_barcode_box = MissionAndBarcodeBox(self._publish_mission_or_barcode, self)
        layout.addWidget(self.mission_barcode_box)
        layout.addWidget(bench)
        self.main_tabs.setCurrentIndex(self.setup_index)
        self.setup_toggle.setChecked(True)
        self.fill_profile(self.settings)
        if profile_path:
            self.restore_passwords(profile_path)
        self.refresh_ports()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(100)
        self.tick()

    @staticmethod
    def _scroll_page(name):
        scroll = QScrollArea()
        scroll.setObjectName(name + "Scroll")
        scroll.setWidgetResizable(True)
        page = QWidget()
        page.setObjectName(name + "Page")
        page_layout = QVBoxLayout(page)
        page_layout.setContentsMargins(2, 2, 8, 2)
        page_layout.setSpacing(10)
        scroll.setWidget(page)
        return scroll, page_layout

    def _data_card(self, title, fields):
        box = QGroupBox(title)
        grid = QGridLayout(box)
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(8)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        for row, (name, caption) in enumerate(fields):
            caption_widget = QLabel(caption)
            caption_widget.setObjectName("fieldCaption")
            caption_widget.setWordWrap(True)
            caption_widget.setMinimumWidth(0)
            caption_widget.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
            label = QLabel("—")
            label.setObjectName("value")
            label.setWordWrap(True)
            label.setMinimumWidth(0)
            label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
            if name not in self.values:
                self.values[name] = label
            self.value_mirrors.setdefault(name, []).append(label)
            grid.addWidget(caption_widget, row, 0)
            grid.addWidget(label, row, 1)
        return box

    def _page_changed(self, index):
        self.setup_toggle.blockSignals(True)
        self.setup_toggle.setChecked(index == self.setup_index)
        self.setup_toggle.blockSignals(False)
        self._size_sonar_panel()

    def _size_sonar_panel(self):
        if hasattr(self, "sonar_split"):
            # The information sidebar scrolls independently; its long values
            # must not make the plot several screens tall via heightForWidth.
            self.sonar_split.setFixedHeight(max(300, self.main_tabs.height() - 130))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        QTimer.singleShot(0, self._size_sonar_panel)

    def refresh_ports(self):
        previous = self.serial_port.currentText()
        ports = list(list_ports.comports())
        self.serial_port.clear()
        self.serial_port.addItems(port.device for port in ports)
        if previous:
            self.serial_port.setCurrentText(previous)
        else:
            # macOS lists debug-console/Bluetooth before the Pico. An arbitrary
            # first entry silently sends robot commands to the wrong device.
            picos = [port.device for port in ports if getattr(port, "vid", None) == 0x2e8a]
            self.serial_port.setCurrentIndex(-1)
            if len(picos) == 1:
                self.serial_port.setCurrentText(picos[0])

    def fill_profile(self, settings):
        self.remember_passwords.setChecked(False)
        for key, widget in self.inputs.items():
            if "password" in key:
                widget.clear()
            elif key == "port":
                widget.setValue(settings.port)
            else:
                widget.setText(getattr(settings, key))
        self.wifi_auth.setCurrentIndex(settings.wifi_auth)
        self.tls.setChecked(settings.tls)

    def restore_passwords(self, path):
        try:
            passwords = load_passwords(path, profile_identity(self.read_profile()))
            if passwords is not None:
                self.inputs["password"].setText(passwords["mqtt_password"])
                self.inputs["wifi_password"].setText(passwords["wifi_password"])
                self.remember_passwords.setChecked(True)
        except (ValueError, OSError):
            self.log.appendPlainText("Saved passwords could not be unlocked for this profile/account; enter them again")

    def read_profile(self):
        values = {key: widget.value() if key == "port" else widget.text().strip() if key in ("host", "ca_file") else widget.text()
                  for key, widget in self.inputs.items() if "password" not in key}
        return Settings(**values, wifi_auth=self.wifi_auth.currentIndex(),
                        tls=self.tls.isChecked()).validate()

    def load_profile(self):
        path, _ = QFileDialog.getOpenFileName(self, "Load connection profile", "", "JSON profiles (*.json)")
        if path:
            try:
                self.fill_profile(Settings.load(path))
                self.restore_passwords(path)
            except (ValueError, OSError) as exc:
                QMessageBox.warning(self, "Invalid profile", str(exc))

    def save_profile(self):
        try:
            settings = self.read_profile()
            path, _ = QFileDialog.getSaveFileName(self, "Save profile without passwords", "development.json", "JSON profiles (*.json)")
            if path:
                settings.save(path)
                if self.remember_passwords.isChecked():
                    save_passwords(path, profile_identity(settings), self.inputs["password"].text(),
                                   self.inputs["wifi_password"].text())
                    self.log.appendPlainText("PC profile saved with Windows-protected local passwords")
                else:
                    forget_passwords(path)
                    self.log.appendPlainText("PC profile saved without remembered passwords")
        except (ValueError, OSError) as exc:
            QMessageBox.warning(self, "Profile error", str(exc))

    def enqueue(self, generation, kind, value):
        if self.closed:
            return
        event = (generation, kind, value, time.monotonic())
        try:
            self.events.put_nowait(event)
        except queue.Full:
            try:
                self.events.get_nowait()
            except queue.Empty:
                pass
            self.event_drops += 1
            try:
                self.events.put_nowait(event)
            except queue.Full:
                pass

    def start_connection(self, settings, password=""):
        self.stop_connection()
        self.settings = settings.validate()
        generation = self.generation
        client = new_client(settings, "gui", password)
        pending_subscriptions = {}

        def connected(c, userdata, flags, reason, properties):
            pending_subscriptions.clear()
            self.enqueue(generation, "connection", (not reason.is_failure, str(reason)))
            if not reason.is_failure:
                topics = (settings.telemetry_topic, settings.heartbeat_topic)
                result, mid = c.subscribe([(topics[0], 0), (topics[1], 1)])
                if result == 0:
                    pending_subscriptions[mid] = topics
                    self.enqueue(generation, "subscriptions", tuple((topic, "PENDING", False) for topic in topics))
                else:
                    self.enqueue(generation, "subscriptions", tuple((topic, f"request failed ({int(result)})", True) for topic in topics))

        def subscribed(c, userdata, mid, reason_codes, properties):
            topics = pending_subscriptions.pop(mid, ())
            results = []
            for index, topic in enumerate(topics):
                code = reason_codes[index] if index < len(reason_codes) else None
                failed = code is None or bool(getattr(code, "is_failure", False)) or int(getattr(code, "value", code)) >= 128
                results.append((topic, str(code) if code is not None else "missing SUBACK result", failed))
            self.enqueue(generation, "subscriptions", tuple(results))

        def message(c, userdata, msg):
            if len(msg.payload) > 512:
                self.enqueue(generation, "error", "Rejected oversized binary packet")
                return
            self.enqueue(generation, "packet", (msg.topic, bytes(msg.payload), msg.retain))

        client.on_connect = connected
        client.on_connect_fail = lambda *args: self.enqueue(generation, "error", "Broker unreachable; retrying")
        client.on_disconnect = lambda c, u, f, r, p: self.enqueue(generation, "connection", (False, str(r)))
        client.on_message = message
        client.on_subscribe = subscribed
        self.client = client
        client.connect_async(settings.host, settings.port, 15)
        client.loop_start()
        self.connect_button.setText("Disconnect")
        self.load_button.setEnabled(False)
        for widget in self.inputs.values():
            widget.setEnabled(False)
        self.wifi_auth.setEnabled(False)
        self.tls.setEnabled(False)
        self.log.appendPlainText(f"Connecting to {settings.host}:{settings.port}")

    def stop_connection(self):
        self.manual_stop()
        self.generation += 1
        if self.client:
            self.client.disconnect()
            self.client.loop_stop()
            self.client = None
        self.state.reset()
        self.imu_readouts.reset()
        self.sensor_readouts.reset()
        self._subscription_results.clear()
        self._network_snapshot = None
        self._edge_scan_snapshot = None
        self._wheel_snapshot = None
        self._manual_command_sequences.clear()
        self._manual_result_key = None
        self.debug_logs._diag_sequence.clear()
        self._stop_pending = False
        self.connect_button.setText("Connect to broker")
        self.load_button.setEnabled(True)
        for widget in self.inputs.values():
            widget.setEnabled(True)
        self.wifi_auth.setEnabled(True)
        self.tls.setEnabled(True)

    def toggle_connection(self):
        try:
            if self.client:
                self.stop_connection()
            else:
                self.start_connection(self.read_profile(), self.inputs["password"].text())
        except (ValueError, OSError) as exc:
            self.stop_connection()
            QMessageBox.warning(self, "Connection error", str(exc))

    def send_command(self):
        if self.client and self.state.connected:
            value_ms = self.rate.value() if self.command.currentText() == "SET_TELEMETRY_RATE" else None
            payload = encode_command(self.command.currentText(), value_ms)
            result = self.client.publish(self.settings.command_topic, payload, qos=0, retain=False)
            self.log.appendPlainText(f"Diagnostic queued ({len(payload)} bytes, result {result.rc}); verify resulting telemetry")

    def _publish_mission_or_barcode(self, payload, description):
        if not self.client or not self.state.connected:
            self.log.appendPlainText(f"{description} not sent: connect to the MQTT broker first.")
            return False
        result = self.client.publish(self.settings.command_topic, payload, qos=0, retain=False)
        self.log.appendPlainText(f"{description}: queued ({len(payload)} B, 0x{payload.hex()}, rc={result.rc})")
        return result.rc == 0

    def request_scan(self):
        now = time.monotonic()
        age = now-self.state.received_at if self.state.received_at is not None else None
        fresh = self.state.telemetry_fresh(now) and self.state.robot_status(now) == "ONLINE"
        reason = scan_blocker(self.state.data, fresh, age)
        if self.scan_request.pending:
            reason = "A stopped scan request is already pending; wait for its result."
        if reason or not self.client:
            self.scan_request.rejected(reason or "Connect the dashboard to the broker first.")
        else:
            try:
                result = self.client.publish(self.settings.command_topic, encode_command("REQUEST_SCAN"), qos=0, retain=False)
                if result.rc == 0:
                    self.scan_request.queued(self.state.data, self.state.received_at, now)
                else:
                    self.scan_request.rejected(f"Scan was not queued (MQTT result {result.rc}); reconnect and retry once.")
            except (ValueError, OSError):
                self.scan_request.rejected("Scan was not queued; inspect the broker connection.")
        self.scan_feedback.setText(self.scan_request.message)
        self.scan_button.setToolTip(self.scan_request.message)
        self.log.appendPlainText(self.scan_request.message)
        self.debug_logs.add("commands", "INFO" if self.scan_request.pending else "WARN", "stopped_scan_request",
                            {"phase":self.scan_request.phase, "detail":self.scan_request.message}, source="gui")

    def publish_feature_command(self, name, value=None):
        """Queue explicit diagnostic/configuration requests; never movement."""
        now = time.monotonic()
        if (not self.client or not self.state.connected or
                not self.state.telemetry_fresh(now) or self.state.robot_status(now) != "ONLINE" or
                self.state.data.get("source") != "pico" or self.state.data.get("feature_revision", 0) < 1):
            self.log.appendPlainText("Feature request not sent: matching live Pico firmware is required.")
            return False
        try:
            payload = encode_command(name, value)
            result = self.client.publish(self.settings.command_topic, payload, qos=0, retain=False)
        except (ValueError, OSError):
            self.log.appendPlainText("Feature request not sent: unsupported command or broker error.")
            return False
        self.debug_logs.add("commands", "INFO" if result.rc == 0 else "WARN", "feature_command_queued",
                            {"command":name, "publish_result":int(result.rc), "acknowledged":False},
                            session_id=self.state.data.get("session_id"), source="gui")
        self.log.appendPlainText(f"{name}: {'queued; awaiting robot acknowledgement' if result.rc == 0 else 'not queued'}")
        return result.rc == 0

    def apply_auto_scan(self, enabled, period_ms):
        if self.publish_feature_command("SET_AUTO_SCAN", dict(enabled=enabled, period_ms=period_ms)):
            self.auto_scan.queued(enabled, period_ms, self.state.data.get("session_id"), self.state.received_at)
        else:
            self.auto_scan.rejected("Settings not queued: connect to the matching live Pico firmware first.")

    def show_calibration(self, sensor=None):
        self.manual_stop()
        if self.calibration_dialog is None:
            self.calibration_dialog = CalibrationDialog(self)
        if sensor is None:
            sensor = 1 if self.main_tabs.currentIndex() == 1 else 0
        self.calibration_dialog.tabs.setCurrentIndex(sensor)
        self.calibration_dialog.refresh()
        self.calibration_dialog.show()
        self.calibration_dialog.raise_()

    def manual_publish(self, operation):
        if not self.client or not self.state.connected:
            return False
        try:
            command_sequence = self.manual.sequence
            payload = self.manual.packet(operation, self.state)
            result = self.client.publish(self.settings.command_topic, payload, qos=0, retain=False)
            if operation != self._last_manual_operation or result.rc != 0:
                self.debug_logs.add("commands", "INFO" if result.rc == 0 else "WARN", "manual_command_queued",
                                    {"operation":operation, "command_sequence":command_sequence, "publish_result":int(result.rc), "acknowledged":False},
                                    session_id=self.state.data.get("session_id"), source="gui")
            self._last_manual_operation = operation
            if result.rc == 0:
                self._manual_command_sequences[command_sequence] = (operation, self.state.data.get("session_id"), time.monotonic())
                while len(self._manual_command_sequences) > 64:
                    self._manual_command_sequences.pop(next(iter(self._manual_command_sequences)))
            if operation == "ARM" and result.rc == 0:
                self._last_arm_sequence = command_sequence
            return result.rc == 0
        except (ValueError, KeyError, OSError):
            return False

    def manual_opt_in(self, checked):
        if not checked:
            self.manual_stop()

    def manual_arm(self):
        if not self.manual.can_arm(self.state, time.monotonic()):
            self._manual_error = "ARM not sent. " + readiness_message(self.state, time.monotonic(), self.settings.heartbeat_topic)
            self.manual_status.setText(self._manual_error)
            return
        # START is the explicit opt-in. A fresh ARM acknowledgement unlocks the arrows.
        self._manual_error = None
        self._robot_stop_detail = None
        self._manual_arm_uptime = self.state.data.get("uptime_ms")
        self.manual_check.setChecked(True)
        if self.manual_publish("ARM"):
            self._manual_arm_started = time.monotonic()
            self._stop_pending = False
            self._stop_request = None
            self.manual.session = self.state.data.get("session_id")
            self.manual.arm_pending = True
            self._manual_arm_accepted = False
            self.manual.direction = "HOLD"
            self.manual_status.setText("ARM queued; waiting for robot MANUAL ARMED acknowledgement…")
        else:
            self._manual_error = "ARM could not be queued; check the broker connection and current robot data."
            self.manual_status.setText(self._manual_error)

    def manual_press(self, operation):
        if self.manual.active:
            self._manual_error = None
            self.manual.direction = operation
            self._manual_intent_at = time.monotonic()
            self._manual_intent_accepted = False
            if not self.manual_publish(operation):
                self._manual_error = f"{operation} could not be sent. Check fresh telemetry and reconnect."
                self.manual_stop()

    def manual_release(self, operation):
        if self.manual.direction == operation:
            self.manual.direction = "HOLD"
            self._manual_intent_at = time.monotonic()
            self._manual_intent_accepted = False
            if self.manual.active and not self.manual_publish("HOLD"):
                self._manual_error = "Release could not send zero targets. Use GP21 and check the connection."
                self.manual_stop()

    def manual_stop(self):
        was_active = self.manual.active or self.manual.arm_pending
        self.manual.reset()
        if was_active or self.state.data.get("nav_state") in (9, 10, 11):
            self._stop_pending = self.manual_publish("STOP")
            self._stop_request = (self.state.data.get("session_id"), self.state.sequence, time.monotonic()) if self._stop_pending else None
        self._manual_arm_started = None
        self._manual_arm_accepted = False
        self._manual_intent_at = None
        self._manual_intent_accepted = False

    def manual_tick(self, now):
        self.handle_manual_result(now)
        capable = self.manual.capable(self.state, now)
        same_session = self.manual.session == self.state.data.get("session_id")
        if (self.manual.active or self.manual.arm_pending) and (
                not capable or not same_session or not self.isActiveWindow() or not self.manual_check.isChecked()):
            reason = ("Robot boot changed." if not same_session else
                      readiness_message(self.state, now, self.settings.heartbeat_topic) if not capable else
                      "Dashboard lost focus." if not self.isActiveWindow() else "Bench session disabled.")
            self._manual_error = "Manual session ended. " + reason
            self.debug_logs.add("commands", "WARN", "manual_session_ended", {"reason":reason}, source="gui")
            self.manual_stop()
        nav = self.state.data.get("nav_state")
        if (self.manual.arm_pending and self._manual_arm_accepted and capable and
                same_session and nav == 10):
            self.manual.arm_pending = False
            self.manual.active = True
            self._manual_arm_started = None
            self._manual_intent_at = now
            self.debug_logs.add("commands", "INFO", "manual_armed_ack", {"nav_state":nav},
                                session_id=self.state.data.get("session_id"), source="pico_telemetry")
        if self.manual.arm_pending and self._manual_arm_started is not None and now-self._manual_arm_started > 1:
            self.debug_logs.add("commands", "WARN", "arm_ack_timeout", source="gui")
            self._manual_error = "ARM timed out without robot acknowledgement; session disarmed."
            self.manual_stop()
        if self.manual.arm_pending and self._manual_arm_accepted:
            # Preserve the ARM result until the dashboard has read it. Once
            # accepted, only zero-speed HOLD can renew an unconfirmed session.
            if not self.manual_publish("HOLD"):
                self.manual_stop()
        stop_ack = False
        if self._stop_pending and self._stop_request is not None:
            stop_session, stop_sequence, stop_sent = self._stop_request
            sequence = self.state.sequence
            stop_ack = (self.state.connected and self.state.robot_status(now) == "ONLINE" and
                        self.state.received_at is not None and now-self.state.received_at <= .5 and
                        self.state.received_at > stop_sent and self.state.data.get("session_id") == stop_session and
                        sequence is not None and stop_sequence is not None and
                        0 < ((sequence-stop_sequence) & 65535) < 32768)
        if stop_ack and nav == 0 and self.state.data.get("motor_stopped"):
            self._stop_pending = False
            self._stop_request = None
            self.debug_logs.add("commands", "INFO", "disarmed_and_stopped_ack", source="pico_telemetry")
        elif self._stop_pending and self._stop_request and now - self._stop_request[2] > 1.5:
            self._stop_pending = False
            self._stop_request = None
            detail = "STOP acknowledgement timed out. Check the robot and use GP21 to stop locally."
            self._manual_error = f"{self._manual_error} {detail}" if self._manual_error else detail
        if self.manual.active:
            if self.manual.direction != "HOLD" and not self.manual_buttons[self.manual.direction].isDown():
                self.manual_release(self.manual.direction)
            # No stale direction is restored on reconnect or when focus returns.
            if self.manual.active and nav not in (10, 11):
                code = self.state.data.get("manual_result") if self.state.data.get("manual_result_valid") else None
                self._manual_error = ("Robot disarmed. " + manual_result_message(code, self.state.data.get("start_blockers", 0))
                                      if code in (7, 8, 12, 13, 14, 15) else
                                      "Robot disarmed. Check readiness and click START / ENABLE again.")
                self.manual.reset()
            elif self.manual.active and not self.manual_publish(self.manual.direction):
                self._manual_error = "Movement command could not be published. Check the broker connection."
                self.manual_stop()
        self.manual_start.setEnabled(self.manual.can_arm(self.state, now)
                                     and not self.manual.active and not self.manual.arm_pending and not self._stop_pending)
        for button in self.manual_buttons.values():
            button.setEnabled(self.manual.active)
        confirmed = False
        if self.manual.active:
            direction = self.manual.direction
            expected = MANUAL_WHEEL_TARGETS[direction]
            measured_target = (self.state.data.get("left_target"), self.state.data.get("right_target"))
            confirmed = self._manual_intent_accepted and measured_target == expected
            acknowledgement = (f"Accepted · ROBOT TARGET CONFIRMED {expected[0]:+d}/{expected[1]:+d} cm/s" if confirmed else
                               "Accepted · waiting for wheel targets" if self._manual_intent_accepted else
                               "Sent · waiting for robot acceptance")
            self.manual_status.setText(self._manual_error if direction == "HOLD" and self._manual_error else
                                       f"{direction} · {acknowledgement}")
        elif self._stop_pending:
            self.manual_status.setText((self._manual_error + " " if self._manual_error else "") +
                                       "STOP sent • waiting for robot DISARMED and motors-stopped acknowledgement")
        elif not self.manual.arm_pending:
            detail = self._robot_stop_detail
            stop = (f"Robot stop: {detail[1]}. " if detail and nav == 0 and
                    detail[0] == self.state.data.get("session_id") else "")
            self.manual_status.setText(stop + (self._manual_error + " " if self._manual_error else "") +
                                       readiness_message(self.state, now, self.settings.heartbeat_topic))

        reason = self.manual_status.toolTip() or self.manual_status.text()
        denied = [topic for topic, (_, failed) in self._subscription_results.items() if failed]
        if denied and not capable:
            reason = "Broker subscription failed for " + ", ".join(denied) + ". Check broker ACL/topic permissions and reconnect."
        self.manual_panel.set_indicator(armed=self.manual.active, pending=self.manual.arm_pending,
            direction=self.manual.direction if confirmed else "HOLD", can_start=self.manual_start.isEnabled(), reason=reason)
        packet_age = now-self.state.received_at if self.state.received_at is not None else None
        range_value = self.state.data.get("distance") if self.state.data.get("range_valid") else None
        range_text = f"{range_value} cm" if range_value is not None else "invalid"
        age_text = f"{packet_age:.1f} s" if packet_age is not None else "—"
        pwm_text = "PWM L/R: waiting for wheel report"
        if self._wheel_snapshot and self.state.connected and packet_age is not None and packet_age <= .5:
            session, arrived, uptime, left, right = self._wheel_snapshot
            age_ms = (self.state.data.get("uptime_ms", 0) - uptime) & 0xffffffff
            if (session == self.state.data.get("session_id") and now - arrived <= .75 and age_ms <= 750):
                pwm_text = f"PWM L/R: {left:+d}% / {right:+d}%"
        self.manual_panel.feedback_label.setText(f"Range: {range_text} · forward/turn stop ≤15 cm  |  Telemetry: {age_text}\n{pwm_text}")
        self.manual_panel.feedback_label.setToolTip(
            "Telemetry must be at most 0.5 s old to drive. PWM shows the firmware's requested duty on each wheel.")
        line_test = self.state.data.get("nav_state") in (12, 13, 14)
        self.manual_panel.setTitle("Local line-follow test" if line_test else "Manual MQTT controls")
        self.manual_start.setText("GP20 · START LOCALLY" if line_test else "START / ENABLE")
        self.manual_stop_button.setText("GP21 · LOCAL STOP" if line_test else "■ STOP")
        self.manual_stop_button.setEnabled(not line_test)
        self.manual_stop_button.setToolTip("Use the physical GP21 button on the robot. This image does not accept MQTT STOP." if line_test else "Stop motion and disarm the manual session.")
        self.manual_panel.hold_caption.setText("Use physical GP20 to start;\nGP21 stops on the robot." if line_test else "Hold a direction to move;\nrelease stops.")
        self.manual_panel.steps_label.setText("GP20 starts · GP21 stops\nOne run per robot restart" if line_test else "ENABLE → hold an arrow\nGP21 stops on the robot")
        if line_test:
            self.manual_start.setEnabled(False)
            self.manual_panel.feedback_label.setText("NO OBSTACLE PROTECTION\n5 s maximum · physical GP21 stops")
            self.manual_panel.feedback_label.setToolTip("This image accepts local GP20/GP21 only. It does not accept MQTT movement/STOP commands.")
            self.manual_panel.state_badge.setText({12:"LINE TEST READY", 13:"LINE TEST RUNNING", 14:"LINE TEST ENDED"}[nav])
        if self.state.data.get("nav_state") == 15:
            self.manual_panel.setTitle("Local body-turn scan")
            self.manual_start.setText("GP20 · START LOCALLY")
            self.manual_start.setEnabled(False)
            self.manual_stop_button.setText("GP21 · LOCAL STOP")
            self.manual_stop_button.setEnabled(False)
            self.manual_stop_button.setToolTip("Use physical GP21 on this local-only image.")
            self.manual_panel.hold_caption.setText("Head stays centred;\nwheels turn the car.")
            self.manual_panel.steps_label.setText("GP20 starts · GP21 stops\nOne run per robot restart")
            self.manual_panel.feedback_label.setText("Clear turning area · initial range ≥40 cm\nEncoder angles need physical verification")
            self.manual_panel.state_badge.setText("BODY SCAN ACTIVE" if self.state.data.get("running") else "BODY SCAN · LOCAL START")

    def handle_command_diagnostic(self, diagnostic):
        record = self.width_probe.ingest(diagnostic)
        if record is not None:
            self.debug_logs.add("navigation", "WARN" if record["kind"] == 3 else "INFO", "width_probe",
                                {"summary": record["text"], **{key: record[key] for key in
                                                               ("kind", "side", "off_face", "moves", "a", "b", "c", "d")}},
                                source="pico")
            return
        record = self.obstacle_bypass.ingest(diagnostic)
        if record is not None:
            self.debug_logs.add("navigation", "WARN" if record["kind"] in (2, 6) else "INFO", "obstacle_bypass",
                                {"summary": record["text"], **{key: record[key] for key in
                                                               ("kind", "side", "flag", "turns", "a", "b", "c", "d")}},
                                source="pico")
            return
        changed = self.bypass.ingest(diagnostic, time.monotonic())
        if "state" in changed or "reason" in changed or "event_seq" in changed:
            stopped = self.bypass.fields.get("state") == 19
            self.debug_logs.add("navigation", "WARN" if stopped else "INFO", "bypass_status",
                                {"summary": self.bypass.summary(), **{key: value for key, value in self.bypass.fields.items()
                                                                      if key in ("state", "side", "plan", "reason")}},
                                source="pico")
        self.scan_request.diagnostic(diagnostic)
        fields = diagnostic.get("fields", {})
        if diagnostic.get("event") == "robot_manual_safety_stop":
            stop = fields["stop_uptime_ms"]
            arm = self._manual_arm_uptime
            if arm is None or (stop is not None and ((stop-arm) & 0xffffffff) < 0x80000000):
                self._robot_stop_detail = (diagnostic["session_id"], fields["reason"])
            return
        if (self.manual.arm_pending and fields.get("opcode") == 3 and fields.get("operation") == 1 and
                fields.get("command_sequence") == self._last_arm_sequence and fields.get("outcome") != 0):
            self._manual_error = "Robot rejected ARM; check current readiness and the Commands log."
            self.manual_stop()

    def handle_manual_result(self, now):
        data = self.state.data
        if (not data.get("manual_result_valid") or not self.state.connected or
                self.state.robot_status(now) != "ONLINE" or self.state.received_at is None or
                now - self.state.received_at > .5):
            return
        sequence = data.get("manual_result_sequence")
        key = (data.get("session_id"), sequence, data.get("manual_result"))
        if data.get("nav_state") == 0 and data.get("manual_result") in (12, 13, 14):
            # The robot can report a Wi-Fi/broker loss only after reconnecting.
            if key != self._manual_stop_report_key:
                self._manual_stop_report_key = key
                self._manual_error = manual_result_message(data["manual_result"])
                self.debug_logs.add("commands", "WARN", "robot_manual_stop",
                                    {"result":data["manual_result"]}, session_id=data.get("session_id"),
                                    robot_uptime_ms=data.get("uptime_ms"), source="pico_telemetry")
            return
        if key == self._manual_result_key:
            return
        queued = self._manual_command_sequences.get(sequence)
        if not queued or queued[1] != data.get("session_id") or self.state.received_at <= queued[2]:
            return
        self._manual_result_key = key
        operation, _, sent = queued
        result = data.get("manual_result")
        if self.manual.active and data.get("nav_state") == 0 and result in (7, 8, 12, 13, 14, 15):
            return  # manual_tick shows the robot-side stop rather than a command rejection
        # Accepted means the command passed validation; actual targets and the
        # DISARMED/motor-stopped telemetry acknowledgement are checked separately.
        self.debug_logs.add("commands", "INFO" if result == 0 else "WARN", "robot_manual_command_result",
                            {"operation":operation, "command_sequence":sequence, "result":result,
                             "start_blockers":data.get("start_blockers",0)}, session_id=data.get("session_id"),
                            robot_uptime_ms=data.get("uptime_ms"), source="pico_telemetry")
        if result == 0:
            if self.manual.arm_pending and operation == "ARM" and sequence == self._last_arm_sequence:
                self._manual_arm_accepted = True
            if (self.manual.active and operation == self.manual.direction and
                    self._manual_intent_at is not None and sent >= self._manual_intent_at):
                self._manual_intent_accepted = True
        else:
            reason = manual_result_message(result, data.get("start_blockers",0))
            self._manual_error = f"Robot rejected {operation}: {reason}"
            if (self.manual.active and data.get("nav_state") == 10 and result in (7, 15)
                    and operation in MANUAL_WHEEL_TARGETS and operation != "HOLD"):
                self.manual_panel.cancel_hold()
                self.manual_release(operation)
            elif operation != "STOP" and (self.manual.active or self.manual.arm_pending):
                self.manual_stop()

    def event(self, event):
        if event.type() == QEvent.Type.WindowDeactivate and hasattr(self, "manual"):
            if self.manual.active or self.manual.arm_pending:
                self._manual_error = "Dashboard lost focus. Click START / ENABLE again."
                self.debug_logs.add("commands", "WARN", "manual_session_ended",
                                    {"reason": "Dashboard lost focus"}, source="gui")
            self.manual_stop()
        return super().event(event)

    def usb_job(self, command, prefix, callback=None):
        port = self.serial_port.currentText().strip()
        if not port:
            raise ValueError("Select or enter the robot's COM port")
        if self.usb_busy:
            return
        self.usb_busy = True
        self.apply_button.setEnabled(False)
        self.save_robot.setEnabled(False)
        self.usb_status.setText("Waiting for robot USB acknowledgement…")

        def work():
            try:
                result = transact(port, command, prefix)
                self.enqueue(-1, "usb", (True, result, callback))
            except Exception as exc:
                self.enqueue(-1, "usb", (False, str(exc), callback))
        threading.Thread(target=work, daemon=True, name="robot-usb").start()

    def apply_usb(self):
        try:
            command = encode_profile(self.read_profile(), self.inputs["password"].text(),
                                     self.inputs["wifi_password"].text())
            self.usb_job(command, b"ROBOCFG")
        except (ValueError, OSError) as exc:
            QMessageBox.warning(self, "Robot profile", str(exc))

    def save_usb(self):
        try:
            self.usb_job(b"ROBOSAVE\n", b"ROBOSAVE")
        except (ValueError, OSError) as exc:
            QMessageBox.warning(self, "Robot save", str(exc))

    @staticmethod
    def enum_label(value, names):
        return names[value] if isinstance(value, int) and 0 <= value < len(names) else str(value)

    def display_value(self, name, value, data, fresh):
        if name == "broker_state":
            return "CONNECTED" if self.state.connected else "RETRYING" if self.client else "DISCONNECTED"
        if name == "robot_heartbeat":
            return self.state.robot_status(time.monotonic())
        if not fresh or value is None:
            return "— unavailable"
        if name == "fault_labels":
            return fault_labels(data.get("faults"))
        if name in ("wifi_connected", "mqtt_connected"):
            if data.get("network_age_ms", 65535) > 3000:
                return "— link report stale"
            return "CONNECTED" if value else "DISCONNECTED"
        if name == "wifi_phase":
            return label_enum(value, ("SCANNING", "JOINING", "WAITING FOR DHCP", "CONNECTED", "SSID NOT FOUND", "AUTH FAILED", "FAILED"))
        if name == "ip_addr":
            return ".".join(str((value >> shift) & 255) for shift in (24,16,8,0)) if value else "Not assigned"
        if name == "start_blockers":
            from manual_controls import BLOCK_REASONS
            if data.get("nav_state") == 15:
                if data.get("running"):
                    return "Body scan active · GP21 stops"
                body_reasons = list(BLOCK_REASONS)
                body_reasons[8] = "initial forward clearance must be at least 40 cm"
                body_reasons[12] = "run already consumed or motion fault · restart after inspection"
                body_reasons[13] = "conflicting scan/hold/Auto scan is active"
                reasons = "; ".join(reason for bit, reason in enumerate(body_reasons) if value & (1 << bit))
                return "Body scan blocked: " + reasons if reasons else "Body scan ready · local GP20 starts · GP21 stops"
            if data.get("nav_state") in (12, 13, 14):
                if data["nav_state"] == 14:
                    return "Line test ended · restart robot for another run"
                if data["nav_state"] == 13:
                    return "Line test active · five-second limit · GP21 stops"
                value &= ~((1 << 0) | (1 << 2))
                reasons = "; ".join(reason for bit, reason in enumerate(BLOCK_REASONS)
                                    if value & (1 << bit))
                if value & (1 << 11):
                    reasons = reasons.replace(BLOCK_REASONS[11], "IR line lost, unknown or stale · position sensors on the line")
                return "Line test blocked: " + reasons if reasons else "Line test ready · press local GP20 · no obstacle protection"
            if data.get("manual_test_enabled") == 0:
                # Match robot_local_mission_start(): assessment firmware starts
                # autonomy locally without MQTT and can clear a motion fault.
                # Those manual-only facts must not tell a line-follow operator
                # to flash the bench image or connect an otherwise optional broker.
                value &= ~((1 << 0) | (1 << 2) | (1 << 12))
                if data.get("running"):
                    value &= ~(1 << 9)  # already running, not an arming attempt
                reasons = "; ".join(reason for bit, reason in enumerate(BLOCK_REASONS)
                                    if value & (1 << bit))
                if data.get("running"):
                    return "Autonomy active" + ("; " + reasons if reasons else " · GP21 stops")
                return "Autonomous start blocked: " + reasons if reasons else "Autonomous start ready · press local GP20"
            return "; ".join(reason for bit, reason in enumerate(BLOCK_REASONS) if value & (1 << bit)) or "None reported"
        if name == "manual_result":
            if not data.get("manual_result_valid"):
                return "No manual result reported"
            from manual_controls import manual_result_message
            return manual_result_message(value, data.get("start_blockers",0))
        if name == "manual_result_sequence" and not data.get("manual_result_valid"):
            return "— no manual result"
        if name == "scan_progress":
            if bench_edge_scan(data):
                return f"{value} / 13 grid positions · targeted probes counted separately"
            return f"{value} / {scan_position_total(data)} filtered positions"
        if name == "fine_window" or name.startswith("fine_sample_") or name == "fine_location":
            start = data.get("fine_start_deg", 0)
            values = data.get("fine_distances_cm", [0]*5)
            if not start:
                if bench_edge_scan(data):
                    if name == "fine_window": return "Both edges · targeted 5° probes"
                    if name == "fine_location": return "Nearest grid return · see obstacle location"
                    return "— see edge probes below the plot"
                return ("Skipped · no usable coarse region / PWM fault" if data.get("profile_ready") and data.get("scan_targeted")
                        else "— waiting for coarse scan" if data.get("feature_revision",0) >= 2 else "— older firmware")
            if name == "fine_window": return f"{start}°–{start+20}° · median of 3 per angle"
            if name.startswith("fine_sample_"):
                i = int(name.rsplit("_",1)[1])
                historical = not fresh or (not data.get("profile_ready") and data.get("scan_status") != 2) or (data.get("profile_ready") and data.get("profile_age_ms",65535) > 15000)
                sample = "No in-range echo · 5 attempts" if data.get("fine_no_return_mask",0) & (1 << i) else f"{values[i]} cm" if values[i] else "— no median yet / invalid"
                return f"{start+5*i}°: " + sample + (" · historical" if historical else "")
            coarse_values = data.get("scan_distances_cm", [0]*13)
            coarse_candidates = [(cm, abs(30+i*10-90), 30+i*10) for i, cm in enumerate(coarse_values)
                                 if cm and (not data.get("scan_targeted") or i % 3 == 0)]
            center = min(coarse_candidates)[2] if coarse_candidates else start+10
            valid = [(cm, abs(start+i*5-center), i) for i,cm in enumerate(values) if cm]
            if not valid: return "No fine returns · coarse location retained"
            cm, _, i = min(valid)
            suffix = " · historical" if not fresh or data.get("profile_age_ms",65535) > 15000 else ""
            return f"{start+5*i}° · {cm} cm slant · angular estimate" + suffix
        if name in ("scan_30_cm", "scan_60_cm", "scan_90_cm", "scan_120_cm", "scan_150_cm"):
            if not data.get("profile_ready"):
                return "— no completed scan"
            angle = int(name[5:-3])
            ranges = data.get("scan_distances_cm", [])
            cm = ranges[(angle - 30) // 10] if len(ranges) == 13 else 0
            suffix = " · historical" if data.get("profile_age_ms", 65535) > 15000 else ""
            sample = "No in-range echo · 5 attempts" if data.get("scan_no_return_mask",0) & (1 << ((angle-30)//10)) else f"{cm} cm" if cm else "— no valid echo"
            return sample + suffix
        if name == "auto_scan_state":
            return label_enum(value, AUTO_SCAN_STATES)
        if name == "imu_calibration_status":
            return label_enum(value, CALIBRATION_STATES)
        if name == "imu_calibration_progress":
            return f"{value} / 200 samples"
        if name == "servo_pwm_status":
            return label_enum(value, SERVO_PWM_STATES)
        if name == "servo_pulse_us":
            return f"{value} µs · register value" if value else "— no pulse compare reported"
        if name == "scan_duration_ms":
            return f"{value / 1000:.2f} s · firmware timer" if value else "— not measured yet"
        if name == "profile_age_ms":
            if not data.get("profile_ready"):
                return "— no completed scan"
            if value == 65535:
                return "65.5 s or older · historical"
            return f"{value / 1000:.2f} s" + (" · historical" if value > 15000 else "")
        if name == "scan_elapsed_ms":
            return f"{value / 1000:.2f} s" if data.get("scan_status") in (1,2) else "Idle"
        if name == "auto_scan_period_ms":
            return f"{value / 1000:.1f} s · minimum start interval"
        imu = name in ("pitch_deg", "roll_deg", "heading_deg", "turn_rate_dps", "hump_state",
                       "maximum_height_mm", "current_height_mm", "motion_event", "height_source")
        if imu and not data.get("imu_flags", 0) & 1:
            return "— invalid measurement"
        if imu and data.get("imu_age_ms", 65535) > 100:
            return "— sample stale"
        if name == "maximum_height_mm" and not data.get("maximum_height_mm", 0):
            return "— no accepted height yet"
        if name in ("current_height_mm", "height_source") and not data.get("height_valid"):
            return "— height unavailable"
        if name == "imu_health":
            flags = data.get("imu_flags",0)
            if data.get("imu_age_ms",65535) > 100:
                flags = (flags & ~1) | 4
            names = [(1,"VALID"),(4,"STALE"),(8,"INIT ERROR"),(16,"READ ERROR"),(32,"CAL ERROR"),(64,"OVERRUN")]
            return " / ".join(label for mask,label in names if flags & mask) or "INVALID"
        if name == "imu_calibration":
            return "CALIBRATED" if data.get("imu_flags",0) & 2 else "WAITING / NOT CALIBRATED"
        if name == "imu_heading_source": return "Magnetometer • turn rate derived"
        if name == "height_source":
            return "Pitch/travel or roll/track · experimental" if value else "Accel integration"
        if name in ("left_speed", "right_speed", "left_distance_mm", "right_distance_mm") and not (data.get("valid") and data.get("calibrated")):
            return "— uncalibrated / invalid"
        if name in ("left_speed", "right_speed", "left_target", "right_target", "left_distance_mm", "right_distance_mm", "motion_busy") and data.get("motion_age_ms", 65535) > 150:
            return "— stale"
        if name in ("line_state", "line_left", "line_right") and data.get("line_age_ms", 65535) > 100:
            return "— stale"
        if name == "distance" and (not data.get("range_valid") or data.get("range_age_ms", 65535) > 300):
            return "— invalid / stale"
        if name in ("closest_distance_cm", "left_clearance_cm", "right_clearance_cm", "apparent_width_cm"):
            if not data.get("profile_ready") or (data.get("profile_age_ms", 65535) > 15000 and not data.get("width_valid")):
                return "— scan required / expired"
            if name == "apparent_width_cm" and not data.get("apparent_width_available", data.get("profile_valid")):
                return "— edges unresolved"
            if name != "apparent_width_cm" and not value:
                return "— no valid returns"
        if name == "scan_status":
            if data.get("scan_targeted"):
                if edge_follow_up(data):
                    return "STAGE 3 · EDGE FOLLOW-UP" if value in (1, 2) else "EDGE FOLLOW-UP · " + self.enum_label(value, SCAN_STATUS)
                if value in (1,2): return "STAGE 2 · FINE" if data.get("fine_start_deg") else "STAGE 1 · COARSE"
                return "COARSE + FINE · " + self.enum_label(value, SCAN_STATUS)
            if coarse_scan(data):
                return "COARSE SCANNING" if value in (1, 2) else f"COARSE COMPLETE · {data.get('scan_valid_rays', 0)}/5 valid"
            return self.enum_label(value, SCAN_STATUS)
        if name == "scan_valid_rays": return f"{value} / {11 if edge_follow_up(data) else 5 if coarse_scan(data) else 13}"
        if name == "ultrasonic_enabled":
            return "ENABLED" if value else "DISABLED"
        if name in ("left_speed", "right_speed", "left_target", "right_target"):
            return f"{value:.1f} cm/s"
        if name.endswith("_deg"):
            return f"{value:.2f}°" if isinstance(value, float) else f"{value}°"
        if name == "turn_rate_dps":
            return f"{value:.1f}°/s"
        if name.endswith("_mm"):
            return f"{value} mm"
        if name.endswith("_cm") or name == "distance":
            return f"{value} cm"
        if name.endswith("_ms"):
            return f"{value} ms"
        if name == "line_state":
            return self.enum_label(value, LINE_STATES)
        if name == "hump_state":
            return self.enum_label(value, HUMP_STATES)
        if name == "motion_event":
            return self.enum_label(value, MOTION_EVENTS)
        if name == "scan_phase":
            if value == 2 and data.get("diagnostic_scan") and bench_edge_scan(data):
                return "REFINING BOTH EDGES"
            if value == 3 and data.get("diagnostic_scan") and data.get("scan_progress") == 18:
                return "SEARCHING FOR MISSING EDGES"
            if value == 3 and data.get("diagnostic_scan") and data.get("scan_progress") == 13:
                return "RECHECKING EDGE READINGS"
            if coarse_scan(data) and data.get("profile_ready") and value == 2:
                return "RETURNING TO 90°"
            return self.enum_label(value, SCAN_PHASES)
        if name in ("line_left", "line_right"):
            return "LINE" if value else "WHITE"
        if name == "valid":
            if data.get("motion_age_ms", 65535) > 150:
                return "STALE"
            return "VALID" if value else "INVALID"
        if name in ("safety_stop", "motor_stopped", "motion_busy", "motion_failed"):
            return "YES" if value else "NO"
        return str(value)

    def scan_with_probes(self, snapshot):
        data = dict(snapshot)
        edge_scan = self._edge_scan_snapshot
        if edge_scan and data.get("profile_ready") and edge_scan[0] == data.get("session_id"):
            fields = edge_scan[1]
            if fields["profile_sequence"] == data.get("profile_sequence"):
                data["edge_probes"] = {angle: fields[f"probe_{angle}"]
                    for i, angle in enumerate(range(35, 146, 10)) if fields["mask"] & (1 << i)}
        return data

    def tick(self):
        for _ in range(64):
            try:
                generation, kind, value, received = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "usb":
                self.usb_busy = False
                self.apply_button.setEnabled(True)
                self.save_robot.setEnabled(True)
                self.usb_status.setText(value[1])
                self.log.appendPlainText(("USB: " if value[0] else "USB error: ") + value[1])
                if len(value) > 2 and value[2] is not None:
                    value[2](value[0], value[1])
                continue
            if generation != self.generation:
                continue
            if kind == "connection":
                connected, reason = value
                self.state.connection_changed(connected, received)
                if self.manual.active or self.manual.arm_pending:
                    self.manual_stop()
                    self._manual_error = f"Dashboard broker connection changed ({reason}). Click START / ENABLE again."
                self._stop_pending = False
                self._stop_request = None
                self._manual_command_sequences.clear()
                self._manual_result_key = None
                self._wheel_snapshot = None
                self.debug_logs.add("network", "INFO" if connected else "WARN", "broker_connection",
                                    {"connected":connected, "reason":reason})
                if connected:
                    self.setup_toggle.setChecked(False)
                self.log.appendPlainText(f"Broker: {'connected' if value[0] else 'disconnected'} ({reason})")
                self._subscription_results.clear()
            elif kind == "subscriptions":
                for topic, reason, failed in value:
                    self._subscription_results[topic] = (reason, failed)
                    self.debug_logs.add("network", "WARN" if failed else "INFO", "mqtt_subscription",
                                        {"topic":topic, "result":reason, "failed":failed}, source="gui")
                    self.log.appendPlainText(f"Subscription {topic}: {reason}")
            elif kind == "error":
                self.log.appendPlainText(value)
            else:
                topic, payload, retained = value
                packet_kind = "heartbeat" if topic == self.settings.heartbeat_topic else "telemetry"
                try:
                    if packet_kind == "telemetry" and debug_wire.is_diagnostic(payload):
                        diagnostic = debug_wire.decode_diagnostic(payload)
                        if self.debug_logs.ingest_diagnostic(diagnostic, self.state, received, retained):
                            if diagnostic.get("kind") == 14:
                                self._body_scan_snapshot = (diagnostic.get("session_id"), received, dict(diagnostic["fields"]))
                            if diagnostic.get("kind") == 15:
                                self._edge_scan_snapshot = (diagnostic.get("session_id"), diagnostic["fields"])
                            if diagnostic.get("event") == "link_status":
                                self._network_snapshot = (diagnostic.get("session_id"), received,
                                                          dict(diagnostic.get("fields", {})))
                            if diagnostic.get("event") == "wheel_feedback":
                                fields = diagnostic["fields"]
                                self._wheel_snapshot = (diagnostic["session_id"], received, diagnostic["uptime_ms"],
                                                        fields["left_pwm_percent"], fields["right_pwm_percent"])
                            if diagnostic.get("subsystem") == "commands":
                                self.handle_command_diagnostic(diagnostic)
                        continue  # Diagnostics never refresh main telemetry, sequences or heartbeat.
                    data = decode(payload, packet_kind)
                    accepted = self.state.receive(packet_kind, data, received, retained)
                    if accepted and packet_kind == "telemetry":
                        self.handle_manual_result(time.monotonic())
                        self.debug_logs.ingest_telemetry(data, received)
                        self.log.appendPlainText(f"{time.strftime('%H:%M:%S')} {topic}: binary {len(payload)} B"
                                                 f" • seq {data['sequence']} • source {data.get('source', 'unknown')}")
                except (ValueError, UnicodeError, OverflowError) as exc:
                    self.log.appendPlainText(f"Rejected {packet_kind}: {exc}")
        now = time.monotonic()
        # Renew the lease before plotting, resizing and refreshing debug views.
        self.manual_tick(now)
        age = now - self.state.received_at if self.state.received_at is not None else None
        fresh = self.state.telemetry_fresh(now) and self.state.robot_status(now) == "ONLINE"
        broker = "CONNECTED" if self.state.connected else "RETRYING" if self.client else "DISCONNECTED"
        age_text = "No telemetry" if age is None else f"Telemetry age {age:.1f}s" + ("" if fresh else " • STALE")
        self.status.setText(f"Broker: {broker}    Robot heartbeat: {self.state.robot_status(now)}    {age_text}\n"
                            f"Missing: {self.state.missing}    Duplicate / old: {self.state.out_of_order}"
                            f"    Retained ignored: {self.state.retained}    Reboots: {self.state.reboots}"
                            f"    UI queue drops: {self.event_drops}")
        subscription_text = "; ".join(f"{topic}: {result}" for topic, (result, _) in self._subscription_results.items())
        self.status.setToolTip((self.state.heartbeat_problem(now, self.settings.heartbeat_topic) or "Current-boot heartbeat received.") + "\n" +
                               str(self.state.topic_diagnostics(now)) + "\nSubscriptions: " + (subscription_text or "not acknowledged"))
        data = self.state.data
        source = data.get("source")
        self.source.setText("SIMULATOR • SYNTHETIC DATA" if source == "simulator"
                            else "PICO W • LIVE DATA" if source == "pico" and fresh else "NO CURRENT ROBOT DATA")
        self.source.setStyleSheet("padding: 7px 12px; font-weight: bold; background: "
                                  + ("#fff0ce; color: #6b4a08" if source == "simulator"
                                     else "#e4f2ed; color: #1a6654" if fresh else "#e9eef4; color: #4a5d72")
                                  + "; border-radius: 6px;")
        if fresh and source == "pico" and data.get("nav_state") in (12, 13, 14):
            self.source.setText("LINE TEST · 5 s MAX · NO OBSTACLE PROTECTION")
            self.source.setWordWrap(True)
            self.source.setStyleSheet("padding: 7px 12px; font-weight: bold; background: #fff0ce; color: #6b4a08; border-radius: 6px;")
        if fresh and source == "pico" and data.get("nav_state") == 15:
            self.source.setText("BODY-TURN SCAN · LOCAL GP20 START / GP21 STOP")
            self.source.setWordWrap(True)
        # Advance acquisition ages locally between MQTT packets.
        self.imu_readouts.update(data, self.state.received_at)
        self.sensor_readouts.update(data, self.state.received_at)
        data = self.scan_with_probes(data)
        for key in ("profile_age_ms", "imu_age_ms", "motion_age_ms", "line_age_ms", "range_age_ms"):
            if key in data: data[key] = min(65535, data[key] + max(0, int((age or 0)*1000)))
        normalized = dict(data)
        normalized.update({f"scan_{angle}_cm": 1 for angle in (30, 60, 90, 120, 150)})
        normalized.update(fine_window=1, fine_location=1, **{f"fine_sample_{i}":1 for i in range(5)})
        normalized.update(**{name:1 for name in ("profiling_status","profile_location","profile_position",
            "profile_center","profile_width","profile_width_bracket","profile_span","profile_quality",
            "profile_left_edge","profile_right_edge")})
        normalized.update(imu_health=1, imu_calibration=1, imu_heading_source=1,
                          broker_state=1, robot_heartbeat=1, fault_labels=1,
                          telemetry_age_ms=65535 if age is None else min(65535, max(0, int(age * 1000))))
        if "wifi_connected" in data:
            normalized["network_age_ms"] = normalized["telemetry_age_ms"]
        elif self._network_snapshot and self._network_snapshot[0] == data.get("session_id"):
            _, stamp, fields = self._network_snapshot
            normalized.update({key:fields.get(key) for key in ("wifi_connected", "mqtt_connected", "wifi_phase", "ip_addr")})
            normalized["network_age_ms"] = min(65535, max(0, int((now - stamp) * 1000)))
        normalized.setdefault("network_age_ms", 65535)
        data["network_age_ms"] = normalized["network_age_ms"]
        normalized["state"] = self.enum_label(data.get("nav_state"), NAV_STATES) if "nav_state" in data else data.get("state")
        if (data.get("scan_targeted") or coarse_scan(data)) and data.get("profile_ready") and not data.get("running"):
            normalized["act"] = "STAGE 3 · PROFILE READY · STOPPED" if data.get("scan_targeted") else "COARSE SCAN COMPLETE · STOPPED"
        normalized["barcode"] = data.get("code", data.get("barcode"))
        normalized["line_left"], normalized["line_right"] = data.get("l"), data.get("r")
        for name, labels in self.value_mirrors.items():
            if name in SENSOR_READOUTS:
                reading = self.sensor_readouts.reading(name, now, fresh)
                value = reading.value if reading else None
                text = ("—" if value is None else
                    self.enum_label(value, LINE_STATES) if name == "line_state" else
                    ("LINE" if value else "WHITE") if name in ("line_left", "line_right") else
                    ("YES" if value else "NO") if name == "motion_busy" else
                    f"{value:.1f} cm/s" if name.endswith("_speed") or name.endswith("_target") else
                    f"{value} mm" if name.endswith("_mm") else
                    f"{value} cm" if name == "distance" else str(value))
                group = SENSOR_READOUTS[name]
                limit = SENSOR_RULES[group][1]
                tip = (f"Last valid sample: {reading.age_ms} ms old. Control freshness limit: {limit} ms. "
                       + ("Current sample." if reading.current else "Historical display only; cannot grant movement permission.")
                       if reading else "No valid sample within the last 3 seconds.")
                delayed = self.sensor_readouts.delayed(group, now, fresh)
                for label in labels:
                    label.setText(text)
                    label.setToolTip(tip)
                    label.setStyleSheet("color: " + ("#896838" if delayed else "#24465f") + ";")
                continue
            reading = self.imu_readouts.reading(name, now, fresh) if name in IMU_READOUTS else None
            if name in IMU_READOUTS:
                value = reading.value if reading else None
                text = ("—" if value is None else
                        self.enum_label(value, HUMP_STATES) if name == "hump_state" else
                        self.enum_label(value, MOTION_EVENTS) if name == "motion_event" else
                        ("Pitch/travel or roll/track · experimental" if value else "Accel integration") if name == "height_source" else
                        f"{value:.1f}°/s" if name == "turn_rate_dps" else
                        f"{value} mm" if name.endswith("_mm") else f"{value:.2f}°")
                tip = (f"Last valid IMU sample: {reading.age_ms} ms old. " +
                       ("Within the 100 ms sensor freshness limit." if reading.current else
                        "Historical display only; it does not satisfy control freshness checks.")
                       if reading else "No valid sample within the last 3 seconds.")
                # Numbers never turn into multi-line error messages. Mark the
                # held sample separately; all control checks still use raw data.
                color = ("#24465f" if fresh and self.imu_readouts.source_valid and age is not None
                         and age <= max(.6, 3*data.get("telemetry_period_ms",200)/1000) else "#896838")
                for label in labels:
                    label.setText(text)
                    label.setToolTip(tip)
                    label.setStyleSheet("color: " + color + ";")
                continue
            if name in ("line_readout_status", "motion_readout_status", "range_readout_status"):
                group = name.split("_")[0]
                text = self.sensor_readouts.status(group, now, fresh)
                tip = "Values retain last valid samples for at most 3 seconds. Acquisition age and controller freshness checks are unchanged."
            elif name == "valid":
                text = "VALID" if self.state.data.get("valid") else "INVALID" if self.state.data else "—"
                tip = "Encoder validity in the last packet. See wheel readout status and motion age for freshness."
            elif name == "imu_readout_status":
                text = self.imu_readouts.status(now, fresh, self.state.data)
                tip = "Numeric cells retain last valid values for at most 3 seconds. Hover a number for its sample age. " \
                      "The separate IMU age advances between packets; control freshness remains 100 ms."
            elif name == "imu_health":
                # This is explicitly the firmware report, not a claim that the
                # displayed sample still meets the stricter control deadline.
                text = self.display_value(name, 1, self.state.data, fresh)
                tip = "Validity reported in the latest packet. See IMU age for current sample age; " \
                      "values older than 100 ms cannot satisfy control checks."
            elif name.startswith("bypass_"):
                text, tip = self.bypass.display(name, now, data.get("session_id"))
                if not fresh and self.bypass.updated is not None:
                    text += " · link stale"
            else:
                text = self.display_value(name, normalized.get(name), data, fresh)
                tip = ("Latest complete snapshot; sensor age includes time since the last packet. "
                       "A stale stored sample is not a hardware failure diagnosis." if fresh else
                       "No fresh telemetry; stored values are not current")
            for label in labels:
                label.setText(text)
                label.setToolTip(tip)
        self.faults.setText("Faults: " + (fault_labels(data.get("faults")) if fresh else "unknown • communication stale"))
        self.scan_plot.set_profile(data, fresh)
        self.auto_scan.update_snapshot(data, fresh, self.state.received_at, now)
        if self.calibration_dialog is not None and self.calibration_dialog.isVisible():
            self.calibration_dialog.refresh()
        analysis = self.scan_plot.analysis
        has_estimate = analysis.width_available and analysis.estimated_width_cm is not None
        width_qualifier = analysis.calibration_label or (
            "uncalibrated · original grid" if "coarse_grid_fallback" in analysis.reason_codes else
            "uncalibrated · low confidence (similar ranges)" if analysis.nearly_equal_ranges else
            "uncalibrated · low confidence (no-return edges)" if analysis.inferred_edges else "uncalibrated")
        profile_done = bool(data.get("profile_ready"))
        location_valid = profile_done and fresh and analysis.current and bool(data.get("closest_distance_cm"))
        def show_profile(name,text,tip=""):
            for label in self.value_mirrors.get(name,()):
                label.setText(text)
                label.setToolTip(tip or analysis.reason+" "+analysis.suggestion)
        show_profile("profiling_status", "Waiting · finish coarse and fine scan" if not profile_done else
                     "REJECTED · servo signal fault" if any(c in analysis.reason_codes for c in ("servo_signal_fault","scan_pwm_fault")) else
                     "Historical / expired" if not analysis.current else
                     "NO TARGET · no valid range" if not data.get("closest_distance_cm") else
                     "READY · location + width estimate" if has_estimate else "READY · width unresolved")
        if location_valid:
            import math
            cm,angle = data["closest_distance_cm"],data["closest_angle_deg"]
            right,forward = cm*math.cos(math.radians(angle)),cm*math.sin(math.radians(angle))
            if analysis.calibration_label and analysis.points:
                point = min(analysis.points, key=lambda p:(p.range_cm,abs(p.angle_deg-90)))
                cm,angle,right,forward = point.range_cm,point.angle_deg,point.right_cm,point.forward_cm
            show_profile("profile_location",f"{angle}° · {cm} cm slant", "Nearest sampled acoustic surface; not the centre of the whole object.")
            show_profile("profile_position",f"x {right:+.1f}, y {forward:.1f}","Robot origin (0,0); x positive to the right, y forward. Commanded servo angles, not measured shaft feedback.")
            if analysis.calibration_label:
                show_profile("profile_location",f"{angle:.1f}° · {cm:g} cm path/2", "Measured servo mapping; reflector bearing within the beam remains unknown.")
                show_profile("profile_position",f"x {right:+.1f}, y {forward:.1f}", "Servo pivot origin (0,0). Conditional axis projection with Tx/Rx spacing and measured mounting offset.")
        else:
            show_profile("profile_location","— no current profile location")
            show_profile("profile_position","— no current profile position")
        if profile_done and has_estimate:
            import math
            centre=sum(b.midpoint_right_cm for b in analysis.boundaries)/2
            show_profile("profile_center",f"x {centre:+.1f}, y {analysis.foreground.depth_cm:.1f} cm", "Conditional centre of the front-face model; object depth and full shape are unknown.")
            show_profile("profile_width",f"≈ {analysis.estimated_width_cm:.0f} cm · {width_qualifier}")
            low,high=analysis.sampling_span_interval_cm
            show_profile("profile_width_bracket",f"{low:.1f}–{high:.1f} cm", analysis.confidence if analysis.calibration_label else "Angle-sampling bracket under the flat-face assumption, not an accuracy guarantee; beam error excluded.")
        else:
            show_profile("profile_center","— both edges required")
            show_profile("profile_width","Unresolved · see reason below")
            show_profile("profile_width_bracket","— edges not bracketed")
        observed_edges = {edge.side: edge for edge in analysis.boundaries}
        possible_edges = {edge.side: edge for edge in analysis.edge_candidates}
        historical = ("stale_profile" in analysis.reason_codes and not any(code in analysis.reason_codes
            for code in ("servo_signal_fault", "scan_pwm_fault", "hardware_disabled", "scan_in_progress",
                         "scan_required", "invalid_profile_length", "invalid_no_return_evidence")))
        for side in ("left", "right"):
            text = "Awaiting current scan"
            evidence = ""
            candidate = possible_edges.get(side)
            if profile_done and (analysis.current or historical):
                edge = observed_edges.get(side) or candidate
                if edge:
                    low, high = edge.angle_interval
                    label = ("Search interval · no echo" if candidate is edge and edge.inferred else
                             "Possible · missed echo" if candidate is edge else
                             "Tentative · repeated no return" if edge.inferred else "Observed transition")
                    age_prefix = "Historical · " if historical else ""
                    text = f"{age_prefix}{low:g}–{high:g}° · {label}"
                    inside = f"{edge.inner.range_cm:g} cm at {edge.inner.angle_deg:g}°"
                    if edge.second_no_return_deg is not None:
                        outside = (f"clean no returns at {edge.outer.angle_deg:g}° and "
                                   f"{edge.second_no_return_deg:g}°")
                    elif edge.inferred:
                        outside = f"clean no returns at {edge.outer.angle_deg:g}°; intervening edge evidence incomplete"
                    else:
                        outside = f"{edge.outer.range_cm:g} cm at {edge.outer.angle_deg:g}°"
                    evidence = f"Face echo {inside}. Exterior evidence {outside}. {analysis.suggestion}"
                elif analysis.current:
                    text = ("Unresolved · scan limit" if f"scan_limit_{side}" in analysis.reason_codes else
                            "Unresolved · missing echo" if f"missing_neighbour_{side}" in analysis.reason_codes else
                            "Unresolved · no farther return")
            show_profile(f"profile_{side}_edge", text, evidence)
        show_profile("profile_span",f"{analysis.observed_span_cm:.1f} cm · sampled" if profile_done and analysis.current and analysis.observed_span_cm is not None else "— no current sampled span")
        show_profile("profile_quality",analysis.confidence if profile_done else "Waiting for Stage 3")
        estimated = (f"≈ {analysis.estimated_width_cm:.0f} cm · {width_qualifier}" if has_estimate else "Unresolved")
        observed = (f"{analysis.observed_span_cm:.0f} cm · sampled echoes"
                    if analysis.current and analysis.observed_span_cm is not None else "— scan required / expired")
        reason = analysis.reason
        for label in self.value_mirrors.get("estimated_object_width", ()):
            label.setText(estimated)
            label.setToolTip(reason + " " + analysis.suggestion)
        for label in self.value_mirrors.get("sampled_acoustic_span", ()):
            label.setText(observed)
            label.setToolTip("Lateral extent of sampled returns in the nearest group. It is not a measured physical object width.")
        for label in self.value_mirrors.get("physical_object_width", ()):
            label.setText("Conditional model · independent validation required" if analysis.calibration_label else "Unavailable · calibration required")
        self.width_summary.setText("Estimated object width " + estimated +
            ("  |  flat-face / edge-angle estimate" if has_estimate else "  |  " + reason))
        self.width_summary.setToolTip(analysis.suggestion)
        sweep = sweep_result(data) if fresh else None
        if sweep_running(data) and fresh:
            self.width_summary.setText("Sideways width sweep in progress · the wheels are moving · GP21 stops it")
        elif sweep:
            right = f"{sweep['right_edge_mm']:+d} mm" if sweep["right_edge_mm"] is not None else "not found"
            left = f"{sweep['left_edge_mm']:+d} mm" if sweep["left_edge_mm"] is not None else "not found"
            if sweep["complete"]:
                estimated = f"≈ {sweep['width_cm']} cm · sideways sweep"
                tail = "both edges found"
            else:
                estimated = "Unresolved · sideways sweep"
                tail = ("no box in front at start (needs 15-45 cm)" if sweep["status"] == 5 else
                        f"{sweep['edges']}/2 edges found")
            for label in self.value_mirrors.get("estimated_object_width", ()):
                label.setText(estimated)
                label.setToolTip("Wheel-assisted sweep: edges where the flat-face echo changes to background, "
                                 "measured by wheel odometry and corrected for the calibrated echo tail.")
            show_profile("profile_right_edge", f"{right} right of start", "Raw edge offset before tail correction.")
            show_profile("profile_left_edge", f"{left} left of start", "Raw edge offset before tail correction.")
            self.width_summary.setText(f"Estimated object width {estimated}  |  {tail}; start range "
                                       f"{sweep['start_cm']} cm; raw edges R {right} / L {left}; "
                                       f"{sweep['duration_s']:.1f} s")
        if fresh and data.get("nav_state") == 5 and data.get("scan_status") in (1, 2) and not data.get("manual_test_enabled"):
            self.width_summary.setText("Width probe in progress · the car is side-stepping · GP21 stops it")
        elif (fresh and self.width_probe.last and self.width_probe.last["kind"] == 3 and
              self.width_probe.session == data.get("session_id")):
            self.width_summary.setText("Width probe " + self.width_probe.last["text"] +
                                       " · full step list in Debug logs → navigation")
        elif (fresh and data.get("scan_status") == 4 and data.get("nav_state") == 0 and not data.get("width_valid")
              and not data.get("manual_test_enabled")):
            # Probe failed and its log records were lost on the link: the
            # firmware also puts the reason code in scan_valid_rays.
            code = data.get("scan_valid_rays", 0)
            reason = WIDTH_PROBE_REASONS.get(code, f"reason {code}") if code else "reason not received"
            self.width_summary.setText(f"Width probe STOPPED without a width · {reason} (code {code}) · "
                                       "steps in Debug logs → navigation")
        elif fresh and data.get("width_valid") and data.get("apparent_width_available") and data.get("profile_ready"):
            # Mission width probe (firmware width_probe.c): side-step edge search.
            width = data.get("apparent_width_cm", 0)
            # Telemetry carries whole cm; the probe's DONE log record (kind 2) has mm.
            # Use it when it belongs to this result (same session, same rounded width).
            done = self.width_probe.last
            if (done and done["kind"] == 2 and self.width_probe.session == data.get("session_id")
                    and (done["b"] + 5) // 10 == width):
                width_text = f"{done['b'] / 10:.1f}"
            else:
                width_text = str(width)
            probe = f"≈ {width_text} cm · side-step probe"
            for label in self.value_mirrors.get("estimated_object_width", ()):
                label.setText(probe)
                label.setToolTip("Edges found by side-stepping the car and pinging straight at the face.")
            # Edge distances stay in the [WIDTH] log lines; the summary shows the width only.
            self.width_summary.setText(f"Estimated object width {probe}  |  face "
                                       f"{data.get('closest_distance_cm', 0)} cm; "
                                       f"{data.get('scan_duration_ms', 0) / 1000:.0f} s")
        if data.get("nav_state") == 15:
            snapshot = self._body_scan_snapshot
            current = (fresh and snapshot and snapshot[0] == data.get("session_id") and now-snapshot[1] <= 3)
            body = snapshot[2] if current else {}
            text = (f"{'Short wheel-turn test' if body.get('mode') == 1 else 'Body-turn scan'} · "
                    f"{body.get('phase_label', 'waiting for status')} · {body.get('index', 0)}/{body.get('expected_rays', 0)} rays") if body else "Body-turn scan · waiting for current scan status"
            if body.get("phase") == 7: text += " · " + body.get("reason_label", "aborted")
            self.width_summary.setText(text + " | Physical width pending turn/beam calibration")
            self.width_summary.setToolTip("Body rays are recorded separately with wheel displacement and magnetic heading. Commanded wheel angles are provisional; the servo stays at 90°.")
        probe_values = data.get("edge_probes", {})
        probe_summary = ", ".join(f"{angle}° " + ("no return" if cm == 401 else f"{cm} cm" if cm else "ambiguous")
                                  for angle, cm in probe_values.items())
        self.scan_explanation.setText(self.scan_plot.details.text() + " " + analysis.suggestion + " "
                                      + analysis.confidence + (f"\nEdge probes · {probe_summary}" if probe_summary else ""))
        analysis_key = (data.get("session_id"), data.get("profile_sequence"), data.get("scan_status"), fresh,
                        self.scan_plot.analysis.current, tuple(probe_values.items()))
        if analysis_key != self._last_profile_analysis and data.get("profile_ready"):
            self._last_profile_analysis = analysis_key
            analysis = self.scan_plot.analysis
            self.debug_logs.add("sonar", "INFO" if analysis.width_available else "WARN", "desktop_profile_geometry",
                                {"valid_rays":len(analysis.points), "groups":len(analysis.groups),
                                 "width_available":analysis.width_available,
                                 "acoustic_span_cm":analysis.acoustic_span_cm,
                                 "estimated_width_cm":analysis.estimated_width_cm,
                                 "observed_span_cm":analysis.observed_span_cm,
                                 "edge_angle_intervals":str(analysis.edge_angle_intervals),
                                 "reason_codes":", ".join(analysis.reason_codes),
                                 "inferred_edges":", ".join(analysis.inferred_edges),
                                 "physical_width_calibrated":False},
                                session_id=data.get("session_id"), robot_uptime_ms=data.get("uptime_ms"),
                                source="desktop_advisory")
        self.send.setEnabled(self.state.connected)
        self.mission_barcode_box.set_connected(self.state.connected)
        self.mission_barcode_box.update_telemetry(data, fresh)
        self.scan_request.update(data, fresh, self.state.received_at, now)
        scan_help = scan_blocker(data, fresh, age)
        if self.scan_request.pending and not scan_help:
            scan_help = "Wait for the outstanding stopped-scan request to complete."
        self.scan_button.setEnabled(bool(not scan_help and not self.scan_request.pending))
        self.scan_button.setToolTip(scan_help or "Request one stopped sweep; watch the sensor physically rotate.")
        self.scan_feedback.setText(self.scan_request.message)
        self.scan_button.setText("Scanning…" if self.scan_request.phase == "SCANNING" else
                                 "Scan queued…" if self.scan_request.pending else "Scan while stopped")
        if self.scan_request.phase in ("QUEUED", "SCANNING", "REJECTED", "TIMED OUT"):
            self.scan_button.setToolTip(self.scan_request.message + " " + scan_help)
        robot_status = self.state.robot_status(now)
        if robot_status != self._last_robot_status:
            self.debug_logs.add("network", "INFO" if robot_status == "ONLINE" else "WARN", "robot_liveness",
                                {"status":robot_status, "broker_connected":self.state.connected})
            self._last_robot_status = robot_status
        self.debug_panel.refresh(now)

    def closeEvent(self, event):
        self.stop_connection()
        self.closed = True
        event.accept()

class MissionAndBarcodeBox(QGroupBox):
    """ARM/STOP mission controls and live Code 39 barcode-to-action assignment."""

    ACTION_CHOICES = (
        ("Straight (Forward)", "STRAIGHT"),
        ("Left (90° CCW)", "TURN_LEFT"),
        ("Right (90° CW)", "TURN_RIGHT"),
        ("U-Turn Left (180° CCW)", "UTURN_LEFT"),
        ("U-Turn Right (180° CW)", "UTURN_RIGHT"),
        ("Stop & Disarm", "STOP"),
        ("Ignore / Line Follow", "LINE_FOLLOW"),
    )

    def __init__(self, send_payload_fn, parent=None):
        super().__init__("Mission Control & Barcode Mapping (Full Code 39)", parent)
        self._send_payload = send_payload_fn
        self._mappings = {
            "A": "TURN_LEFT",
            "B": "TURN_RIGHT",
            "C": "STRAIGHT",
            "D": "UTURN_LEFT",
            "E": "UTURN_RIGHT",
            "S": "STOP",
        }

        box_layout = QVBoxLayout(self)
        box_layout.setSpacing(6)

        power_row = QHBoxLayout()
        self.arm_button = QPushButton("ARM / START (Follow Line)")
        self.arm_button.setObjectName("primary")
        self.arm_button.clicked.connect(lambda: self._send_cmd("ARM_START"))
        self.stop_button = QPushButton("STOP / STANDBY")
        self.stop_button.clicked.connect(lambda: self._send_cmd("DISARM_STOP"))
        power_row.addWidget(self.arm_button)
        power_row.addWidget(self.stop_button)
        box_layout.addLayout(power_row)

        map_row = QHBoxLayout()
        map_row.addWidget(QLabel("Code 39 Symbol:"))
        self.letter_combo = QComboBox()
        for ch in wire.SYMBOLS:
            if ch != "*":
                self.letter_combo.addItem("SPACE ( )" if ch == " " else ch, ch)
        map_row.addWidget(self.letter_combo)

        map_row.addWidget(QLabel("Junction Action:"))
        self.action_combo = QComboBox()
        for label, code in self.ACTION_CHOICES:
            self.action_combo.addItem(label, code)
        map_row.addWidget(self.action_combo, 1)

        self.assign_button = QPushButton("Assign Barcode")
        self.assign_button.clicked.connect(self._assign_barcode)
        map_row.addWidget(self.assign_button)

        self.sync_button = QPushButton("Sync All Mappings")
        self.sync_button.clicked.connect(self._sync_all_mappings)
        map_row.addWidget(self.sync_button)
        box_layout.addLayout(map_row)

        self.summary_label = QLabel()
        self.summary_label.setWordWrap(True)
        self.summary_label.setObjectName("subtitle")
        box_layout.addWidget(self.summary_label)
        self._refresh_summary("NONE")

    def set_connected(self, connected: bool):
        self.arm_button.setEnabled(connected)
        self.stop_button.setEnabled(connected)
        self.assign_button.setEnabled(connected)
        self.sync_button.setEnabled(connected)

    def update_telemetry(self, data: dict, fresh: bool):
        last_code = data.get("code", "NONE") if fresh else "NONE"
        self._refresh_summary(last_code)

    def _send_cmd(self, name, arg=None):
        payload = encode_command(name, arg)
        self._send_payload(payload, name)

    def _assign_barcode(self):
        code = self.letter_combo.currentData()
        action = self.action_combo.currentData()
        payload = encode_command("MAP", {"code": code, "action": action})
        display_code = "SPACE" if code == " " else code
        if self._send_payload(payload, f"MAP *{display_code}* -> {action}"):
            if action == "LINE_FOLLOW":
                self._mappings.pop(code, None)
            else:
                for existing in [k for k, v in self._mappings.items() if v == action]:
                    self._mappings.pop(existing, None)
                self._mappings[code] = action
            self._refresh_summary()

    def _sync_all_mappings(self):
        for code, action in sorted(self._mappings.items()):
            payload = encode_command("MAP", {"code": code, "action": action})
            display_code = "SPACE" if code == " " else code
            if not self._send_payload(payload, f"SYNC *{display_code}* -> {action}"):
                break

    def _refresh_summary(self, last_code=None):
        if last_code is not None:
            self._last_code = last_code
        current = getattr(self, "_last_code", "NONE")
        current_act = self._mappings.get(current, "LINE_FOLLOW") if current != "NONE" else "—"
        pairs = ", ".join(
            f"*{'SPACE' if k == ' ' else k}*={v}" for k, v in sorted(self._mappings.items())
        )
        self.summary_label.setText(
            f"Last Barcode: *{current}* ({current_act})  |  Mapped: {pairs or 'None'}"
        )
        
def main():
    parser = argparse.ArgumentParser(description="CSC16 native binary MQTT telemetry viewer")
    parser.add_argument("--config", default=str(Path(__file__).with_name("config.example.json")))
    args = parser.parse_args()
    app = QApplication(sys.argv[:1])
    configure_font(app)
    window = Dashboard(Settings.load(args.config), args.config)
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
