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
    QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMainWindow,
    QMessageBox, QPlainTextEdit, QPushButton, QScrollArea, QSpinBox,
    QSplitter, QTabWidget, QToolButton, QVBoxLayout, QWidget)
from serial.tools import list_ports
from common import Settings, TelemetryState, decode, encode_command, fault_labels, new_client, wire, debug_wire
from provision_robot import encode_profile, transact
from credential_store import forget_passwords, load_passwords, profile_identity, save_passwords
from manual_controls import ManualSession, readiness_message
from sensor_logging import DebugLogStore
from debug_log_panel import DebugLogPanel
from obstacle_view import ObstacleView as ScanPlot

NAV_STATES = tuple(name.replace("_", " ") for name in wire.NAV_STATES)
LINE_STATES = tuple(name.replace("_", " ") for name in wire.LINE_STATES)
HUMP_STATES = tuple(name.replace("_", " ") for name in wire.HUMP_STATES)
MOTION_EVENTS = tuple(name.replace("_", " ") for name in wire.MOTION_EVENTS)
SCAN_STATUS = ("IDLE • click Scan while stopped", "QUEUED", "SCANNING • keep robot still", "COMPLETE",
               "PARTIAL • some rays/boundaries unavailable", "NO VALID RETURNS", "DISABLED • check hardware gate", "ABORTED")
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
        self.resize(1420, 1000)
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
        self._last_robot_status = None
        self._last_manual_operation = None
        self._manual_arm_started = None
        self._stop_pending = False
        self._stop_request = None
        self._manual_ack = None
        self._last_profile_analysis = None
        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        layout.setContentsMargins(18, 14, 18, 12)
        heading = QHBoxLayout()
        title = QLabel("RoboCar telemetry")
        title.setStyleSheet("font-size: 25px; font-weight: 700; color: #19324c")
        heading.addWidget(title)
        heading.addStretch()
        self.source = QLabel("NO ROBOT DATA")
        self.source.setStyleSheet("padding: 7px 12px; background: #e9eef4; color: #4a5d72; font-weight: bold")
        heading.addWidget(self.source)
        layout.addLayout(heading)
        layout.addWidget(QLabel("Pico W + Robo Pico  →  external MQTT broker  →  this PC"))

        self.setup_toggle = QToolButton()
        self.setup_toggle.setText("Connection / USB setup / manual help")
        self.setup_toggle.setCheckable(True)
        self.setup_toggle.setChecked(True)
        self.setup_toggle.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.setup_toggle.setArrowType(Qt.ArrowType.DownArrow)
        layout.addWidget(self.setup_toggle)
        tabs = self.setup_tabs = QTabWidget()
        self.setup_toggle.toggled.connect(tabs.setVisible)
        self.setup_toggle.toggled.connect(lambda shown: self.setup_toggle.setArrowType(
            Qt.ArrowType.DownArrow if shown else Qt.ArrowType.RightArrow))
        layout.addWidget(tabs)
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
            row, col = i // 2, i % 2 * 2
            profile.addWidget(QLabel(label), row, col)
            profile.addWidget(widget, row, col+1)
        self.wifi_auth = QComboBox()
        self.wifi_auth.addItems(("Open Wi-Fi", "WPA2 personal"))
        for key in ("host", "username"):
            self.inputs[key].textChanged.connect(self.inputs["password"].clear)
        self.inputs["port"].valueChanged.connect(self.inputs["password"].clear)
        self.inputs["wifi_ssid"].textChanged.connect(self.inputs["wifi_password"].clear)
        self.wifi_auth.currentIndexChanged.connect(self.inputs["wifi_password"].clear)
        profile.addWidget(QLabel("Robot Wi-Fi security"), 5, 0)
        profile.addWidget(self.wifi_auth, 5, 1)
        self.tls = QCheckBox("Verified TLS for PC connection")
        self.remember_passwords = QCheckBox("Remember passwords on this Windows account")
        self.remember_passwords.setEnabled(os.name == "nt")
        self.remember_passwords.setToolTip("Optional Windows DPAPI-encrypted local sidecar; passwords never enter the shared JSON profile")
        security = QHBoxLayout()
        security.addWidget(self.tls)
        security.addWidget(self.remember_passwords)
        profile.addLayout(security, 5, 2, 1, 2)
        self.connect_button = QPushButton("Connect to broker")
        self.connect_button.clicked.connect(self.toggle_connection)
        self.load_button = QPushButton("Load PC profile")
        self.load_button.clicked.connect(self.load_profile)
        save = QPushButton("Save PC profile")
        save.clicked.connect(self.save_profile)
        buttons = QHBoxLayout()
        for button in (self.connect_button, self.load_button, save):
            buttons.addWidget(button)
        profile.addLayout(buttons, 6, 0, 1, 4)
        tabs.addTab(connection, "Connection profile")

        usb = QWidget()
        usb_layout = QVBoxLayout(usb)
        usb_layout.addWidget(QLabel("Use the normal USB serial port after flashing, not the RPI-RP2 drive.\n"
                                   "Apply loads Wi-Fi and broker settings into RAM. Save requests durable storage while disarmed."))
        port_row = QHBoxLayout()
        self.serial_port = QComboBox()
        self.serial_port.setEditable(True)
        refresh = QPushButton("Refresh ports")
        refresh.clicked.connect(self.refresh_ports)
        self.apply_button = QPushButton("Apply to robot • RAM")
        self.apply_button.clicked.connect(self.apply_usb)
        self.save_robot = QPushButton("Save on robot")
        self.save_robot.clicked.connect(self.save_usb)
        for widget in (QLabel("USB serial port"), self.serial_port, refresh, self.apply_button, self.save_robot):
            port_row.addWidget(widget)
        usb_layout.addLayout(port_row)
        self.hardware_check = QCheckBox("I have checked the final wiring and verified that ultrasonic ECHO is safe at 3.3 V")
        usb_layout.addWidget(self.hardware_check)
        self.hardware_button = QPushButton("Confirm ultrasonic hardware on robot")
        self.hardware_button.setEnabled(False)
        self.hardware_check.toggled.connect(lambda checked: self.hardware_button.setEnabled(checked and not self.usb_busy))
        self.hardware_button.clicked.connect(self.confirm_hardware_usb)
        usb_layout.addWidget(self.hardware_button)
        self.usb_status = QLabel("No USB action performed. No movement controls are provided here.")
        self.usb_status.setWordWrap(True)
        usb_layout.addWidget(self.usb_status)
        usb_layout.addStretch()
        tabs.addTab(usb, "Robot USB setup")
        bench = QGroupBox("Manual MQTT bench controls • local GP20 permission required")
        bench_layout = QVBoxLayout(bench)
        bench_layout.setContentsMargins(8, 6, 8, 6)
        explanation = QLabel("MQTT BENCH TEST ONLY • Requires robocar_mqtt_bench.uf2.\n"
            "Lift wheels for initial tests. GP20 enables a session locally; then START arms these controls.\n"
            "Hold a direction to request 5 cm/s. Release stops movement. Lost updates stop within the 500 ms lease plus scheduling delay.\n"
            "GP21 remains the local stop. Fresh sensors and >25 cm forward clearance are required, including reverse/turn tests.")
        explanation.setWordWrap(True)
        help_page = QWidget()
        help_layout = QVBoxLayout(help_page)
        help_layout.addWidget(explanation)
        help_layout.addStretch()
        self.manual_check = QCheckBox("Bench session enabled • uncheck to disarm")
        self.manual_check.toggled.connect(self.manual_opt_in)
        bench_layout.addWidget(self.manual_check)
        controls = QHBoxLayout()
        self.manual_start = QPushButton("START / ENABLE")
        self.manual_start.setStyleSheet("background: #176b52; color: white; font-weight: bold; padding: 7px")
        self.manual_start.clicked.connect(self.manual_arm)
        controls.addWidget(self.manual_start)
        self.manual_buttons = {}
        for operation in ("FORWARD", "BACKWARD", "LEFT", "RIGHT"):
            button = QPushButton(operation + " (hold)")
            button.setMinimumHeight(32)
            button.pressed.connect(lambda op=operation: self.manual_press(op))
            button.released.connect(lambda op=operation: self.manual_release(op))
            controls.addWidget(button)
            self.manual_buttons[operation] = button
        stop_button = self.manual_stop_button = QPushButton("STOP / DISARM")
        stop_button.setStyleSheet("background: #b3261e; color: white; font-weight: bold")
        stop_button.clicked.connect(self.manual_stop)
        controls.addWidget(stop_button)
        bench_layout.addLayout(controls)
        self.manual_status = QLabel("Assessment firmware has no MQTT driving controls. Flash the bench image for this panel.")
        self.manual_status.setWordWrap(True)
        bench_layout.addWidget(self.manual_status)
        tabs.addTab(help_page, "Manual test help")
        tabs.setMaximumHeight(260)

        self.status = QLabel()
        self.status.setWordWrap(True)
        self.status.setStyleSheet("font-size: 14px; padding: 9px; background: #e8eef5; color: #19324c")
        layout.addWidget(self.status)
        layout.addWidget(bench)
        self.workspace_split = QSplitter(Qt.Orientation.Vertical)
        layout.addWidget(self.workspace_split, 1)
        content = QSplitter(Qt.Orientation.Horizontal)
        self.workspace_split.addWidget(content)
        cards = QWidget()
        cards_layout = QGridLayout(cards)
        cards_layout.setContentsMargins(0, 0, 0, 0)
        groups = (
            ("Mission and line • Buddies 2/3", (
                ("state", "Navigation"), ("act", "Current action"), ("line_state", "Line state"),
                ("line_left", "Left IR"), ("line_right", "Right IR"), ("barcode", "Last barcode"),
                ("safety_stop", "Safety hold"), ("motor_stopped", "Motors stopped"))),
            ("Wheel feedback • Buddy 2", (
                ("left_speed", "Left speed"), ("right_speed", "Right speed"),
                ("left_distance_mm", "Left travel"), ("right_distance_mm", "Right travel"),
                ("left_count", "Left encoder"), ("right_count", "Right encoder"),
                ("valid", "Encoder feedback"), ("motion_busy", "Motion request"))),
            ("Terrain and orientation • Buddy 4", (
                ("pitch_deg", "Pitch"), ("roll_deg", "Roll"), ("heading_deg", "Heading"),
                ("turn_rate_dps", "Turn rate"), ("hump_state", "Hump state"),
                ("maximum_height_mm", "Highest hump • estimate"), ("current_height_mm", "Current height • estimate"),
                ("motion_event", "IMU motion class"), ("height_source", "Height method"), ("imu_health", "IMU data validity"),
                ("imu_calibration", "Accel calibration"), ("imu_age_ms", "IMU reading age"),
                ("imu_heading_source", "Heading / turn source"))),
            ("Obstacle sensing • Buddy 5", (
                ("distance", "Forward distance"), ("scan_phase", "Scan phase"), ("scan_status", "Scan result"),
                ("scan_valid_rays", "Valid profile rays"),
                ("scan_angle_deg", "Servo direction"), ("closest_distance_cm", "Closest return"),
                ("apparent_width_cm", "Apparent width • uncalibrated"),
                ("left_clearance_cm", "Left clearance"), ("right_clearance_cm", "Right clearance"),
                ("range_age_ms", "Forward reading age"), ("ultrasonic_enabled", "Hardware gate"))))
        for index, (title, fields) in enumerate(groups):
            box = QGroupBox(title)
            grid = QGridLayout(box)
            for row, (name, caption) in enumerate(fields):
                label = QLabel("—")
                label.setMinimumWidth(100)
                label.setStyleSheet("font-weight: 600; color: #19324c")
                self.values[name] = label
                grid.addWidget(QLabel(caption), row, 0)
                grid.addWidget(label, row, 1)
            cards_layout.addWidget(box, index // 2, index % 2)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(cards)
        content.addWidget(scroll)
        scan_box = QGroupBox("Obstacle profile")
        scan_layout = QVBoxLayout(scan_box)
        self.scan_plot = ScanPlot()
        scan_layout.addWidget(self.scan_plot, 1)
        note = QLabel("Acoustic returns are not verified physical obstacle edges.\n"
                      "Width, clearance and hump height require hardware calibration.")
        note.setWordWrap(True)
        note.setStyleSheet("color: #68583a")
        scan_layout.addWidget(note)
        self.faults = QLabel("Faults: unknown")
        self.faults.setWordWrap(True)
        scan_layout.addWidget(self.faults)
        content.addWidget(scan_box)
        content.setSizes([660, 760])

        commands = QHBoxLayout()
        self.command = QComboBox()
        self.command.addItems(("REQUEST_STATUS", "SET_TELEMETRY_RATE"))
        self.rate = QSpinBox()
        self.rate.setRange(100, 10000)
        self.rate.setValue(200)
        self.rate.setSuffix(" ms")
        self.send = QPushButton("Send diagnostic / configuration")
        self.send.clicked.connect(self.send_command)
        for widget in (QLabel("Diagnostic only"), self.command, self.rate, self.send):
            commands.addWidget(widget)
        self.scan_button = QPushButton("Scan while stopped")
        self.scan_button.setEnabled(False)
        self.scan_button.clicked.connect(self.request_scan)
        commands.addWidget(self.scan_button)
        commands.addStretch()
        layout.addLayout(commands)
        self.log_tabs = QTabWidget()
        self.debug_panel = DebugLogPanel(self.debug_logs)
        self.log_tabs.addTab(self.debug_panel, "Sensor debug logs")
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(200)
        self.log_tabs.addTab(self.log, "Connection / packet console")
        self.workspace_split.addWidget(self.log_tabs)
        self.workspace_split.setSizes([520, 190])
        self.fill_profile(self.settings)
        if profile_path:
            self.restore_passwords(profile_path)
        self.refresh_ports()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(100)
        self.tick()

    def refresh_ports(self):
        previous = self.serial_port.currentText()
        self.serial_port.clear()
        self.serial_port.addItems(port.device for port in list_ports.comports())
        if previous:
            self.serial_port.setCurrentText(previous)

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

        def connected(c, userdata, flags, reason, properties):
            if not reason.is_failure:
                c.subscribe([(settings.telemetry_topic, 0), (settings.heartbeat_topic, 1)])
            self.enqueue(generation, "connection", (not reason.is_failure, str(reason)))

        def message(c, userdata, msg):
            if len(msg.payload) > 512:
                self.enqueue(generation, "error", "Rejected oversized binary packet")
                return
            self.enqueue(generation, "packet", (msg.topic, bytes(msg.payload), msg.retain))

        client.on_connect = connected
        client.on_connect_fail = lambda *args: self.enqueue(generation, "error", "Broker unreachable; retrying")
        client.on_disconnect = lambda c, u, f, r, p: self.enqueue(generation, "connection", (False, str(r)))
        client.on_message = message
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

    def request_scan(self):
        if self.client and self.scan_button.isEnabled():
            result = self.client.publish(self.settings.command_topic, encode_command("REQUEST_SCAN"), qos=0, retain=False)
            self.log.appendPlainText(f"Stopped scan queued (result {result.rc}); keep the robot still, allow about 8–15 seconds. Check Scan result for completion.")

    def manual_publish(self, operation):
        if not self.client or not self.state.connected:
            return False
        try:
            payload = self.manual.packet(operation, self.state)
            result = self.client.publish(self.settings.command_topic, payload, qos=0, retain=False)
            if operation != self._last_manual_operation or result.rc != 0:
                self.debug_logs.add("commands", "INFO" if result.rc == 0 else "WARN", "manual_command_queued",
                                    {"operation":operation, "publish_result":int(result.rc), "acknowledged":False},
                                    session_id=self.state.data.get("session_id"), source="gui")
            self._last_manual_operation = operation
            return result.rc == 0
        except (ValueError, KeyError, OSError):
            return False

    def manual_opt_in(self, checked):
        if not checked:
            self.manual_stop()

    def manual_arm(self):
        if not self.manual.capable(self.state, time.monotonic()) or self.state.data.get("nav_state") != 9:
            return
        # START is the explicit PC opt-in; physical GP20 permission is still mandatory.
        self.manual_check.setChecked(True)
        if self.manual_publish("ARM"):
            self._manual_arm_started = time.monotonic()
            self._stop_pending = False
            self._stop_request = None
            self.manual.session = self.state.data.get("session_id")
            self.manual.arm_pending = True
            self.manual.direction = "HOLD"
            self.manual_status.setText("ARM queued; waiting for robot MANUAL ARMED acknowledgement…")

    def manual_press(self, operation):
        if self.manual.active:
            self.manual.direction = operation
            if not self.manual_publish(operation):
                self.manual_stop()

    def manual_release(self, operation):
        if self.manual.direction == operation:
            self.manual.direction = "HOLD"
            if self.manual.active and not self.manual_publish("HOLD"):
                self.manual_stop()

    def manual_stop(self):
        was_active = self.manual.active or self.manual.arm_pending
        self.manual.reset()
        if was_active or self.state.data.get("nav_state") in (9, 10, 11):
            self._stop_pending = self.manual_publish("STOP")
            self._stop_request = (self.state.data.get("session_id"), self.state.sequence, time.monotonic()) if self._stop_pending else None
        self._manual_arm_started = None

    def manual_tick(self, now):
        capable = self.manual.capable(self.state, now)
        same_session = self.manual.session == self.state.data.get("session_id")
        if (self.manual.active or self.manual.arm_pending) and (
                not capable or not same_session or not self.isActiveWindow() or not self.manual_check.isChecked()):
            self.manual_stop()
        nav = self.state.data.get("nav_state")
        if self.manual.arm_pending and capable and same_session and nav in (10, 11):
            self.manual.arm_pending = False
            self.manual.active = True
            self._manual_arm_started = None
            self.debug_logs.add("commands", "INFO", "manual_armed_ack", {"nav_state":nav},
                                session_id=self.state.data.get("session_id"), source="pico_telemetry")
        if self.manual.arm_pending and self._manual_arm_started is not None and now-self._manual_arm_started > 1:
            self.debug_logs.add("commands", "WARN", "arm_ack_timeout", source="gui")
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
        if self.manual.active:
            if self.manual.direction != "HOLD" and not self.manual_buttons[self.manual.direction].isDown():
                self.manual.direction = "HOLD"
            # No stale direction is restored on reconnect or when focus returns.
            if nav not in (10, 11) or not self.manual_publish(self.manual.direction):
                self.manual_stop()
        self.manual_start.setEnabled(capable and nav == 9
                                     and not self.manual.active and not self.manual.arm_pending and not self._stop_pending)
        for button in self.manual_buttons.values():
            button.setEnabled(self.manual.active)
        if self.manual.active:
            direction = self.manual.direction
            expected = {"HOLD":(0,0), "FORWARD":(5,5), "BACKWARD":(-5,-5), "LEFT":(-5,5), "RIGHT":(5,-5)}[direction]
            measured_target = (self.state.data.get("left_target"), self.state.data.get("right_target"))
            confirmed = measured_target == expected
            acknowledgement = "ROBOT TARGET CONFIRMED" if confirmed else "waiting for robot target"
            self.manual_status.setText(f"ARMED • {direction} • {acknowledgement} • release to stop • GP21 local stop")
        elif self._stop_pending:
            self.manual_status.setText("STOP sent • waiting for robot DISARMED and motors-stopped acknowledgement")
        elif not self.manual.arm_pending:
            self.manual_status.setText(readiness_message(self.state, now))

    def event(self, event):
        if event.type() == QEvent.Type.WindowDeactivate and hasattr(self, "manual"):
            self.manual_stop()
        return super().event(event)

    def usb_job(self, command, prefix):
        port = self.serial_port.currentText().strip()
        if not port:
            raise ValueError("Select or enter the robot's COM port")
        if self.usb_busy:
            return
        self.usb_busy = True
        self.apply_button.setEnabled(False)
        self.save_robot.setEnabled(False)
        self.hardware_button.setEnabled(False)
        self.usb_status.setText("Waiting for robot USB acknowledgement…")

        def work():
            try:
                result = transact(port, command, prefix)
                self.enqueue(-1, "usb", (True, result))
            except Exception as exc:
                self.enqueue(-1, "usb", (False, str(exc)))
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

    def confirm_hardware_usb(self):
        if self.hardware_check.isChecked():
            try:
                self.usb_job(b"ROBOSONAR 1\n", b"ROBOSONAR")
            except (ValueError, OSError) as exc:
                QMessageBox.warning(self, "Hardware confirmation", str(exc))

    @staticmethod
    def enum_label(value, names):
        return names[value] if isinstance(value, int) and 0 <= value < len(names) else str(value)

    def display_value(self, name, value, data, fresh):
        if not fresh or value is None:
            return "— unavailable"
        imu = name in ("pitch_deg", "roll_deg", "heading_deg", "turn_rate_dps", "hump_state",
                       "maximum_height_mm", "current_height_mm", "motion_event", "height_source")
        if imu and (not data.get("imu_flags", 0) & 1 or data.get("imu_age_ms", 65535) > 100):
            return "— invalid / stale"
        if name in ("maximum_height_mm", "current_height_mm", "height_source") and not data.get("height_valid"):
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
            return "Pitch + encoders" if value else "Accel integration"
        if name in ("left_speed", "right_speed", "left_distance_mm", "right_distance_mm") and not (data.get("valid") and data.get("calibrated")):
            return "— uncalibrated / invalid"
        if name in ("left_speed", "right_speed", "left_distance_mm", "right_distance_mm", "motion_busy") and data.get("motion_age_ms", 65535) > 150:
            return "— stale"
        if name in ("line_state", "line_left", "line_right") and data.get("line_age_ms", 65535) > 100:
            return "— stale"
        if name == "distance" and (not data.get("range_valid") or data.get("range_age_ms", 65535) > 300):
            return "— invalid / stale"
        if name in ("closest_distance_cm", "left_clearance_cm", "right_clearance_cm", "apparent_width_cm"):
            if not data.get("profile_ready") or data.get("profile_age_ms", 65535) > 15000:
                return "— scan required / expired"
            if name == "apparent_width_cm" and not data.get("apparent_width_available", data.get("profile_valid")):
                return "— edges unresolved"
            if name != "apparent_width_cm" and not value:
                return "— no valid returns"
        if name == "scan_status": return self.enum_label(value, SCAN_STATUS)
        if name == "scan_valid_rays": return f"{value} / 13"
        if name == "ultrasonic_enabled":
            return "CONFIRMED" if value else "DISABLED • check wiring"
        if name in ("left_speed", "right_speed"):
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
            return self.enum_label(value, SCAN_PHASES)
        if name in ("line_left", "line_right"):
            return "LINE" if value else "WHITE"
        if name == "valid":
            return "VALID" if value else "INVALID"
        if name in ("safety_stop", "motor_stopped", "motion_busy"):
            return "YES" if value else "NO"
        return str(value)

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
                self.hardware_button.setEnabled(self.hardware_check.isChecked())
                self.usb_status.setText(value[1])
                self.log.appendPlainText(("USB: " if value[0] else "USB error: ") + value[1])
                continue
            if generation != self.generation:
                continue
            if kind == "connection":
                connected, reason = value
                self.state.connection_changed(connected, received)
                self.debug_logs.add("network", "INFO" if connected else "WARN", "broker_connection", {"connected":connected})
                if connected:
                    self.setup_toggle.setChecked(False)
                self.log.appendPlainText(f"Broker: {'connected' if value[0] else 'disconnected'} ({reason})")
            elif kind == "error":
                self.log.appendPlainText(value)
            else:
                topic, payload, retained = value
                packet_kind = "heartbeat" if topic == self.settings.heartbeat_topic else "telemetry"
                try:
                    if packet_kind == "telemetry" and debug_wire.is_diagnostic(payload):
                        diagnostic = debug_wire.decode_diagnostic(payload)
                        if self.debug_logs.ingest_diagnostic(diagnostic, self.state, received, retained):
                            if diagnostic.get("subsystem") == "commands":
                                self._manual_ack = diagnostic
                        continue  # Diagnostics never refresh main telemetry, sequences or heartbeat.
                    data = decode(payload, packet_kind)
                    accepted = self.state.receive(packet_kind, data, received, retained)
                    if accepted and packet_kind == "telemetry":
                        self.debug_logs.ingest_telemetry(data, received)
                        self.log.appendPlainText(f"{time.strftime('%H:%M:%S')} {topic}: binary {len(payload)} B"
                                                 f" • seq {data['sequence']} • source {data.get('source', 'unknown')}")
                except (ValueError, UnicodeError, OverflowError) as exc:
                    self.log.appendPlainText(f"Rejected {packet_kind}: {exc}")
        now = time.monotonic()
        age = now - self.state.received_at if self.state.received_at is not None else None
        fresh = self.state.telemetry_fresh(now) and self.state.robot_status(now) == "ONLINE"
        broker = "CONNECTED" if self.state.connected else "RETRYING" if self.client else "DISCONNECTED"
        age_text = "No telemetry" if age is None else f"Telemetry age {age:.1f}s" + ("" if fresh else " • STALE")
        self.status.setText(f"Broker: {broker}    Robot heartbeat: {self.state.robot_status(now)}    {age_text}\n"
                            f"Missing: {self.state.missing}    Duplicate / old: {self.state.out_of_order}"
                            f"    Retained ignored: {self.state.retained}    Reboots: {self.state.reboots}"
                            f"    UI queue drops: {self.event_drops}")
        data = self.state.data
        source = data.get("source")
        self.source.setText("SIMULATOR • SYNTHETIC DATA" if source == "simulator"
                            else "PICO W • LIVE DATA" if source == "pico" and fresh else "NO CURRENT ROBOT DATA")
        self.source.setStyleSheet("padding: 7px 12px; font-weight: bold; background: "
                                  + ("#fff0ce; color: #6b4a08" if source == "simulator"
                                     else "#e4f2ed; color: #1a6654" if fresh else "#e9eef4; color: #4a5d72"))
        # Advance acquisition ages locally between MQTT packets.
        data = dict(data)
        for key in ("profile_age_ms",):
            if key in data: data[key] = min(65535, data[key] + max(0, int((age or 0)*1000)))
        normalized = dict(data)
        normalized.update(imu_health=1, imu_calibration=1, imu_heading_source=1)
        normalized["state"] = self.enum_label(data.get("nav_state"), NAV_STATES) if "nav_state" in data else data.get("state")
        normalized["barcode"] = data.get("code", data.get("barcode"))
        normalized["line_left"], normalized["line_right"] = data.get("l"), data.get("r")
        for name, label in self.values.items():
            label.setText(self.display_value(name, normalized.get(name), data, fresh))
            label.setToolTip("Latest complete binary snapshot" if fresh else "No fresh telemetry; stored values are not current")
        self.faults.setText("Faults: " + (fault_labels(data.get("faults")) if fresh else "unknown • communication stale"))
        self.scan_plot.set_profile(data, fresh)
        analysis_key = (data.get("session_id"), data.get("profile_sequence"), data.get("scan_status"), fresh,
                        self.scan_plot.analysis.current)
        if analysis_key != self._last_profile_analysis and data.get("profile_ready"):
            self._last_profile_analysis = analysis_key
            analysis = self.scan_plot.analysis
            self.debug_logs.add("sonar", "INFO" if analysis.width_available else "WARN", "desktop_profile_geometry",
                                {"valid_rays":len(analysis.points), "groups":len(analysis.groups),
                                 "width_available":analysis.width_available,
                                 "acoustic_span_cm":analysis.acoustic_span_cm,
                                 "reason_codes":", ".join(analysis.reason_codes),
                                 "physical_width_calibrated":False},
                                session_id=data.get("session_id"), robot_uptime_ms=data.get("uptime_ms"),
                                source="desktop_advisory")
        self.send.setEnabled(self.state.connected)
        self.scan_button.setEnabled(bool(fresh and data.get("version",0) >= 3 and
            data.get("source") == "pico" and data.get("ultrasonic_enabled") and
            data.get("motor_stopped") and not data.get("running") and
            not data.get("manual") and not data.get("diagnostic_scan") and
            not data.get("motion_busy")))
        robot_status = self.state.robot_status(now)
        if robot_status != self._last_robot_status:
            self.debug_logs.add("network", "INFO" if robot_status == "ONLINE" else "WARN", "robot_liveness",
                                {"status":robot_status, "broker_connected":self.state.connected})
            self._last_robot_status = robot_status
        self.manual_tick(now)
        self.debug_panel.refresh(now)

    def closeEvent(self, event):
        self.stop_connection()
        self.closed = True
        event.accept()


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
