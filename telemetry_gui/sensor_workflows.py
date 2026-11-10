"""Non-actuating desktop workflows for scan settings and sensor calibration.

Commands are emitted only by explicit user actions. Opening a dialog, receiving
telemetry, reconnecting or loading a profile never starts calibration or a scan.
"""
import time
import json
from datetime import datetime, timezone
from pathlib import Path
from sonar_profile import scan_position_total
from calibration_checks import RangeTrial, IrSurfaceTrial
from scan_geometry_panel import ScanGeometryPanel

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (QCheckBox, QDialog, QDoubleSpinBox, QGridLayout,
    QGroupBox, QHBoxLayout, QLabel, QProgressBar, QPushButton, QScrollArea, QFileDialog, QMessageBox,
    QSizePolicy, QTabWidget, QVBoxLayout, QWidget)

AUTO_SCAN_STATES = (
    "OFF", "WAITING · forward monitoring / recentering", "SCANNING · keep robot still",
    "PAUSED · manual permission/session active", "PAUSED · autonomous navigation owns sensors",
    "PAUSED · robot moving", "WAITING · application or sonar not ready",
    "PAUSED · IMU calibration active")
CALIBRATION_STATES = ("IDLE", "QUEUED", "ACQUIRING", "SUCCEEDED", "FAILED", "CANCELED")
SERVO_PWM_STATES = ("Not reported", "Register configuration OK · physical movement unverified",
    "GPIO function mismatch", "PWM timing/configuration mismatch", "Pulse compare mismatch",
    "PWM output disabled")
CALIBRATION_REASONS = ("No rejection reported", "Robot moved or was armed", "IMU read failed",
    "Pose is invalid: keep level and stationary", "Samples vary too much: keep the chassis still",
    "Collection timed out", "IMU runtime not ready", "Another calibration is already active")


def label_enum(value, names):
    return names[value] if type(value) is int and 0 <= value < len(names) else "UNKNOWN"


def calibration_readiness(data, fresh):
    if not fresh or data.get("source") != "pico":
        return "Connect to live Pico telemetry before requesting calibration."
    if data.get("_packet_elapsed_ms", 0) > 500:
        return "Telemetry delivery is delayed; wait for a fresh packet before starting calibration."
    if data.get("feature_revision", 0) < 1:
        return "Flash the matching new firmware; this image has no recalibration command."
    if data.get("imu_calibration_status") in (1, 2):
        return "A calibration is already queued or collecting samples."
    if data.get("running") or data.get("manual"):
        return "STOP / DISARM first; calibration cannot run during navigation or a manual session."
    if not data.get("motor_stopped") or data.get("motion_busy"):
        return "Wait for stopped motors and no active motion request."
    if data.get("diagnostic_scan") or data.get("scan_status") in (1, 2):
        return "Wait for the current ultrasonic scan to finish."
    if data.get("auto_scan_enabled"):
        return "Disable Auto scan and apply the setting before calibrating."
    return ""


class AutoScanPanel(QGroupBox):
    apply_requested = Signal(bool, int)

    def __init__(self):
        super().__init__("Automatic stopped scans")
        grid = QGridLayout(self)
        self.enabled = QCheckBox("Enable Auto scan")
        self.interval = QDoubleSpinBox()
        self.interval.setRange(1, 60)
        self.interval.setSingleStep(.5)
        self.interval.setDecimals(1)
        self.interval.setValue(2)
        self.interval.setSuffix(" s")
        self.apply = QPushButton("Apply settings")
        self.apply.clicked.connect(lambda: self.apply_requested.emit(
            self.enabled.isChecked(), round(self.interval.value() * 1000)))
        grid.addWidget(self.enabled, 0, 0)
        grid.addWidget(self.apply, 0, 1)
        caption = QLabel("Minimum start interval")
        caption.setWordWrap(True)
        caption.setMinimumWidth(0)
        caption.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        grid.addWidget(caption, 1, 0)
        grid.addWidget(self.interval, 1, 1)
        self.status = QLabel("Off until explicitly applied. Default interval: 2 seconds.")
        self.status.setWordWrap(True)
        self.status.setMinimumWidth(0)
        self.status.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        grid.addWidget(self.status, 2, 0, 1, 2)
        self.progress = QProgressBar()
        self.progress.setRange(0, 18)
        self.progress.setValue(0)
        self.progress.setFormat("%v / 18 filtered scan positions")
        grid.addWidget(self.progress, 3, 0, 1, 2)
        note = QLabel("Full sweeps can take longer than the requested interval. Scans never overlap and pause for manual control, "
            "navigation or calibration. Robot settings are RAM-only: reboot resets Auto scan OFF and the interval to 2 s.")
        note.setWordWrap(True)
        note.setObjectName("subtitle")
        note.setMinimumWidth(0)
        note.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        grid.addWidget(note, 4, 0, 1, 2)
        grid.setColumnStretch(1, 1)
        self._pending = None
        self._notice = ""
        self._loaded_session = None
        self._dirty = False
        self.enabled.toggled.connect(lambda _: setattr(self, "_dirty", True))
        self.interval.valueChanged.connect(lambda _: setattr(self, "_dirty", True))

    def queued(self, enabled, period, session, received_at, now=None):
        self._pending = (bool(enabled), period, session, received_at,
                         time.monotonic() if now is None else now)
        self._notice = "Scan settings queued; waiting for robot telemetry acknowledgement."
        self.status.setText(self._notice)

    def rejected(self, message):
        self._pending = None
        self._notice = message
        self.status.setText(message)

    def update_snapshot(self, data, fresh, received_at, now=None):
        now = time.monotonic() if now is None else now
        supported = data.get("feature_revision", 0) >= 1
        self.apply.setEnabled(bool(fresh and supported and data.get("source") == "pico"))
        total = scan_position_total(data)
        self.progress.setRange(0, total)
        self.progress.setFormat(f"%v / {total} filtered scan positions")
        self.progress.setValue(min(total, max(0, int(data.get("scan_progress", 0)))))
        if not supported:
            self.status.setText("Flash the matching new firmware to configure automatic scans.")
            return
        if not fresh:
            self.status.setText("Scan state unavailable: robot telemetry or heartbeat is stale. " + self._notice)
            return
        if not self._dirty and not self._pending:
            self.enabled.blockSignals(True)
            self.interval.blockSignals(True)
            self.enabled.setChecked(bool(data.get("auto_scan_enabled")))
            self.interval.setValue(data.get("auto_scan_period_ms", 2000) / 1000)
            self.enabled.blockSignals(False)
            self.interval.blockSignals(False)
            self._loaded_session = data.get("session_id")
        if self._pending:
            enabled, period, session, baseline, sent = self._pending
            new_frame = received_at is not None and baseline is not None and received_at > baseline
            matches = (data.get("session_id") == session and bool(data.get("auto_scan_enabled")) == enabled
                       and data.get("auto_scan_period_ms") == period)
            if new_frame and matches:
                self._pending = None
                self._dirty = False
                self._notice = "Robot acknowledged scan settings."
            elif data.get("session_id") != session:
                self.rejected("Robot restarted; settings were not restored automatically. Apply again when ready.")
            elif now - sent > max(2, 2 * data.get("telemetry_period_ms", 200) / 1000):
                self.rejected("Scan-setting acknowledgement timed out. Inspect connection/Commands logs and apply again.")
        state = label_enum(data.get("auto_scan_state"), AUTO_SCAN_STATES)
        period = data.get("auto_scan_period_ms", 2000) / 1000
        duration = data.get("scan_duration_ms", 0)
        duration_text = f"last completed sweep {duration / 1000:.2f} s" if duration else "no measured completed sweep yet"
        elapsed = data.get("scan_elapsed_ms", 0)
        elapsed_text = f" · current sweep {elapsed / 1000:.2f} s" if data.get("scan_status") in (1, 2) else ""
        suffix = (" · requested interval is shorter than a full sweep; refresh is limited by acquisition"
                  if duration and duration > period * 1000 else "")
        self.status.setText(f"Robot: {state} · minimum interval {period:.1f} s · {duration_text}{elapsed_text}{suffix} "
                            + self._notice)


class CalibrationDialog(QDialog):
    def __init__(self, dashboard):
        super().__init__(dashboard)
        self.dashboard = dashboard
        self.range_trial = RangeTrial()
        self.ir_trial = IrSurfaceTrial()
        self._capture_pending = None
        self._wheel_result = None
        self.setWindowTitle("Sensor calibration / guided checks")
        self.resize(760, 620)
        self.setMinimumSize(560, 420)
        layout = QVBoxLayout(self)
        title = QLabel("Choose a sensor, follow its setup steps, then collect or verify readings. Only IMU bias calibration is applied automatically; other tabs perform guided checks.")
        title.setWordWrap(True)
        layout.addWidget(title)
        self.tabs = QTabWidget()
        self.tabs.setUsesScrollButtons(True)
        layout.addWidget(self.tabs, 1)
        self.readiness = self.wrapped("Waiting for current robot status.")
        self.readiness.setStyleSheet("padding: 8px; background: #edf3f8; border-radius: 6px;")
        layout.addWidget(self.readiness)
        imu = self.page("IMU")
        imu.addWidget(self.step("1  Prepare", "Keep the robot level and stationary. STOP / DISARM and turn Auto scan OFF."))
        imu.addWidget(self.wrapped("Place the robot level and stationary on a firm surface. STOP / DISARM and disable Auto scan. "
            "The robot collects a new 200-sample one-pose accelerometer bias calibration. It is not magnetometer hard/soft-iron "
            "calibration or six-pose scale calibration. A previous valid calibration is retained if the candidate fails. "
            "The result stays in robot RAM only and is lost on reboot."))
        self.level_check = QCheckBox("Robot is level, stationary and clear of movement")
        imu.addWidget(self.level_check)
        self.imu_start = QPushButton("Calibrate IMU now")
        self.imu_start.setObjectName("primary")
        self.imu_start.clicked.connect(self.request_imu)
        imu.addWidget(self.imu_start)
        self.imu_progress = QProgressBar()
        self.imu_progress.setRange(0, 200)
        self.imu_progress.setFormat("%v / 200 accepted samples")
        imu.addWidget(self.imu_progress)
        self.imu_status = self.wrapped("No calibration requested.")
        imu.addWidget(self.imu_status)
        self.imu_result = self.wrapped("Current bias: unavailable")
        imu.addWidget(self.imu_result)
        imu.addWidget(self.step("2  Collect → 3  Review", "200 accepted samples are required. A failed trial keeps the previous valid bias. Applied bias is RAM-only; reboot performs startup calibration again."))
        self.level_check.toggled.connect(lambda _: self.refresh())
        imu.addStretch()
        sonar = self.page("Ultrasonic / servo")
        self.scan_geometry = ScanGeometryPanel(self)
        sonar.addWidget(self.scan_geometry)
        sonar.addWidget(self.step("1  Set a reference", "Use a ruler and a broad flat target perpendicular to the sensor. The sensor must face forward, with Auto scan OFF."))
        sonar.addWidget(self.wrapped("The software cannot establish servo movement from a commanded angle. Power off before checking "
            "the GP12 servo plug, signal/power/ground alignment, mounting and free movement. Use the board's specified supply. "
            "During a stopped scan, watch the sensor physically sweep. Equal echoes at many commanded angles can be a stationary "
            "sensor or scene geometry; they do not prove a wiring fault. PWM register status is not electrical or position feedback."))
        sonar.addWidget(self.wrapped("For range checks, place a broad, flat target square to the sensor at a measured distance. "
            "Compare several distances and materials. This comparison reports error only; it does not silently apply an unvalidated "
            "offset or make physical box-width claims."))
        row = QGridLayout()
        row.addWidget(QLabel("Reference distance"),0,0)
        self.reference_cm = QDoubleSpinBox()
        self.reference_cm.setRange(2, 400)
        self.reference_cm.setValue(50)
        self.reference_cm.setSuffix(" cm")
        row.addWidget(self.reference_cm,0,1)
        self.compare_sonar = QPushButton("Compare current echo")
        self.compare_sonar.clicked.connect(self.compare_range)
        row.addWidget(self.compare_sonar,1,0,1,2)
        sonar.addLayout(row)
        self.range_collect = QPushButton("Collect 10 forward readings")
        self.range_collect.setObjectName("primary")
        self.range_collect.clicked.connect(self.start_range_trial)
        sonar.addWidget(self.range_collect)
        self.range_progress = QProgressBar()
        self.range_progress.setRange(0,10)
        self.range_progress.setFormat("%v / 10 distinct forward samples")
        sonar.addWidget(self.range_progress)
        self.range_cancel = QPushButton("Cancel range trial")
        self.range_cancel.clicked.connect(self.cancel_range_trial)
        sonar.addWidget(self.range_cancel)
        self.range_trial_status = self.wrapped(self.range_trial.message)
        sonar.addWidget(self.range_trial_status)
        sonar.addWidget(self.step("2  Collect → 3  Compare", "Review median, spread and error. Repeat at 30, 50 and 100 cm. This check never applies an offset or calibrates object width/servo position."))
        self.range_result = self.wrapped("No reference comparison captured. No offset is applied or saved.")
        sonar.addWidget(self.range_result)
        sonar.addStretch()
        wheels = self.page("Wheel encoders")
        wheels.addWidget(self.step("1  Capture start → 2  Roll by hand → 3  Capture end", "Use a straight measured path. Do not drive the motors for this calibration check. Keep both wheels on the surface and stop before each capture."))
        wheels.addWidget(self.wrapped("With navigation and manual control disarmed, capture starting encoder counts. "
            "Roll the robot by hand along a straight, measured distance, stop it, then capture ending counts. "
            "This calculator proposes counts/metre. It never drives the robot or changes firmware parameters. "
            "Repeat several trials before updating the documented wheel calibration in config/robot_hardware.h."))
        row = QGridLayout()
        self.wheel_start = QPushButton("Capture start counts")
        self.wheel_start.clicked.connect(self.capture_wheels)
        self.wheel_finish = QPushButton("Capture end / calculate")
        self.wheel_finish.clicked.connect(self.finish_wheels)
        self.travel_cm = QDoubleSpinBox()
        self.travel_cm.setRange(10, 1000)
        self.travel_cm.setValue(100)
        self.travel_cm.setSuffix(" cm")
        row.addWidget(self.wheel_start,0,0)
        row.addWidget(self.travel_cm,0,1)
        row.addWidget(self.wheel_finish,1,0,1,2)
        wheels.addLayout(row)
        self.wheel_result = self.wrapped("No starting counts captured. Computed candidates are not automatically applied.")
        wheels.addWidget(self.wheel_result)
        wheels.addStretch()
        self._wheel_baseline = None
        line = self.page("IR / barcode")
        line.addWidget(self.step("1  WHITE → 2  BLACK → 3  Review contrast", "Place both line sensors over each surface at the installed height. The capture waits for a fresh sample; adjust hardware trimmers if either sensor cannot distinguish the surfaces."))
        line.addWidget(self.wrapped("IR line sensors supply digital LINE/WHITE levels. Place each sensor over the actual white "
            "surface and black line, maintain the installed height, and adjust its hardware threshold trimmer until both states "
            "switch reliably. Check left/right polarity in All sensors overview. A software button cannot adjust a physical trimmer. "
            "Barcode checks need known framed Code39 samples at the operating speed and lighting. Inspect line/barcode logs for "
            "state changes and dropped capture edges; no fabricated calibration parameters are saved."))
        self.line_status = self.wrapped("Live IR state unavailable.")
        line.addWidget(self.line_status)
        self.ir_white = QPushButton("Capture WHITE surface")
        self.ir_black = QPushButton("Capture BLACK line")
        self.ir_white.clicked.connect(lambda: self.request_capture("ir_WHITE"))
        self.ir_black.clicked.connect(lambda: self.request_capture("ir_BLACK"))
        line.addWidget(self.ir_white)
        line.addWidget(self.ir_black)
        self.ir_result = self.wrapped("No surface captures. Both sensors should report WHITE=0, BLACK=1.")
        line.addWidget(self.ir_result)
        line.addStretch()
        self.export_button = QPushButton("Export calibration/check report…")
        self.export_button.clicked.connect(self.export_report)
        layout.addWidget(self.export_button)
        close = QPushButton("Close")
        close.clicked.connect(self.close)
        layout.addWidget(close)
        self._imu_pending = None
        self._imu_notice = ""
        self.refresh()

    @staticmethod
    def wrapped(text):
        label = QLabel(text)
        label.setWordWrap(True)
        label.setMinimumWidth(0)
        label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        return label

    @classmethod
    def step(cls, title, text):
        box = QGroupBox(title)
        layout = QVBoxLayout(box)
        layout.addWidget(cls.wrapped(text))
        return box

    def page(self, name):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        page = QWidget()
        layout = QVBoxLayout(page)
        scroll.setWidget(page)
        self.tabs.addTab(scroll, name)
        return layout

    def current(self):
        state = self.dashboard.state
        now = time.monotonic()
        fresh = state.telemetry_fresh(now) and state.robot_status(now) == "ONLINE"
        data = self.dashboard.scan_with_probes(state.data)
        age = max(0, int((now - state.received_at) * 1000)) if state.received_at is not None else 65535
        data["_packet_elapsed_ms"] = age
        for key in ("range_age_ms", "motion_age_ms", "line_age_ms", "profile_age_ms"):
            data[key] = min(65535, data.get(key, 65535) + age)
        return data, fresh

    def request_imu(self):
        data, fresh = self.current()
        reason = calibration_readiness(data, fresh)
        if reason or not self.level_check.isChecked():
            self.imu_status.setText(reason or "Check that the robot is level and stationary before starting.")
            return
        if self.dashboard.publish_feature_command("CALIBRATE_IMU"):
            self._imu_pending = (data.get("session_id"), data.get("imu_calibration_sequence"), time.monotonic())
            self._imu_notice = ""
            self.imu_status.setText("Calibration request queued; waiting for robot acceptance.")
        else:
            self.imu_status.setText("Calibration was not queued. Check broker connectivity and the Commands log.")

    def refresh(self):
        self.scan_geometry.refresh()
        data, fresh = self.current()
        reason = calibration_readiness(data, fresh)
        self.imu_start.setEnabled(bool(not reason and self.level_check.isChecked()))
        progress = data.get("imu_calibration_progress", 0)
        self.imu_progress.setValue(min(200, max(0, int(progress))))
        status = data.get("imu_calibration_status")
        status_text = label_enum(status, CALIBRATION_STATES)
        notice = self._imu_notice
        if self._imu_pending:
            session, sequence, sent = self._imu_pending
            if data.get("session_id") != session:
                self._imu_pending = None
                notice = "Robot restarted; calibration request is no longer current. "
            elif fresh and data.get("imu_calibration_sequence") != sequence:
                self._imu_pending = None
                notice = "Robot acknowledged the calibration request. "
            elif time.monotonic() - sent > max(3, 2 * data.get("telemetry_period_ms", 200) / 1000):
                self._imu_pending = None
                notice = "Calibration acknowledgement timed out; inspect Commands logs. "
            else:
                notice = "Request queued; awaiting robot acknowledgement. "
            self._imu_notice = notice
        if not fresh:
            self.imu_status.setText("Calibration status unavailable: current robot telemetry/heartbeat required.")
        else:
            retained = bool(data.get("imu_calibration_retained"))
            result = (" Previous valid calibration was retained." if status in (4, 5) and retained else
                      " No valid previous calibration was available." if status in (4, 5) else
                      " New calibration applied in RAM." if status == 3 else "")
            failure = (" Reason: " + label_enum(data.get("imu_calibration_reason"), CALIBRATION_REASONS) + "."
                       if status in (4, 5) else "")
            self.imu_status.setText(notice + f"Robot: {status_text}. {progress}/200 samples." + result + failure +
                                    (" " + reason if reason and status not in (1, 2) else ""))
        biases = tuple(data.get(f"imu_calibration_bias_{axis}", data.get(f"imu_calibration_bias_{axis}_mg")) for axis in "xyz")
        self.imu_result.setText("Current accel bias X/Y/Z: " +
            (" / ".join(f"{value} mg" for value in biases) if fresh and all(value is not None for value in biases)
             else "unavailable") + ". RAM-only; startup recalibrates after reboot.")
        passive_reason = self.passive_readiness(data, fresh)
        self.readiness.setText(passive_reason or
            "READY for passive checks · motors remain disarmed · captures wait for fresh samples.")
        if self._capture_pending:
            action, session, sent = self._capture_pending
            if data.get("session_id") != session or passive_reason or time.monotonic()-sent > 3:
                self.capture_message(action, passive_reason or "Capture expired/restarted; no previous result was replaced.")
                self._capture_pending = None
            elif action.startswith("wheel_") and not data.get("valid"):
                self.capture_message(action,"Encoder feedback became invalid; capture canceled, previous result retained.")
                self._capture_pending = None
            else:
                age_name, limit = ("motion_age_ms",150) if action.startswith("wheel_") else ("line_age_ms",100)
                if data.get(age_name,65535) <= limit and data.get("_packet_elapsed_ms",65535) <= 500:
                    self._capture_pending = None
                    self.complete_capture(action,data)
        if self._wheel_baseline and self._wheel_baseline[0] != data.get("session_id"):
            self._wheel_baseline = None
            self.wheel_result.setText("Robot restarted; capture new start counts. Previous completed candidate is retained in the report.")
        raw = self.dashboard.state.data
        self.compare_sonar.setEnabled(bool(not passive_reason and data.get("range_valid") and data.get("range_age_ms",65535) <= 300))
        self.range_collect.setEnabled(bool(not passive_reason and not self.range_trial.active))
        self.range_cancel.setEnabled(self.range_trial.active)
        self.reference_cm.setEnabled(not self.range_trial.active)
        self.range_trial.update(data, self.dashboard.state.received_at, time.monotonic(), not passive_reason)
        self.range_progress.setValue(len(self.range_trial.samples))
        self.range_trial_status.setText(self.range_trial.message)
        counts_valid = all(type(raw.get(name)) is int and 0 <= raw[name] <= 0xffffffff for name in ("left_count","right_count"))
        wheels_ok = bool(not passive_reason and raw.get("valid") and counts_valid)
        self.wheel_start.setEnabled(wheels_ok and not self._capture_pending)
        self.wheel_finish.setEnabled(wheels_ok and self._wheel_baseline is not None and not self._capture_pending)
        self.ir_white.setEnabled(not passive_reason and not self._capture_pending)
        self.ir_black.setEnabled(not passive_reason and not self._capture_pending)
        self.line_status.setText((f"Last IR report: left {'LINE' if data.get('l') else 'WHITE'}, right "
            f"{'LINE' if data.get('r') else 'WHITE'} · sample age {data.get('line_age_ms', 65535)} ms · "
            f"last barcode {data.get('code', 'NONE')} · dropped barcode edges {data.get('barcode_dropped_edges',0)}. "
            "A rising drop count while stationary suggests noise/capture overflow; inspect the barcode sensor threshold and GP7 signal."
            if fresh else "Live IR state unavailable."))

    @staticmethod
    def passive_readiness(data, fresh):
        if not fresh or data.get("source") != "pico":
            return "Connect to live Pico telemetry before capturing measurements."
        if data.get("running") or data.get("manual") or data.get("nav_state") in (9,10,11):
            return "STOP / DISARM first, including local manual permission."
        if not data.get("motor_stopped") or data.get("motion_busy"):
            return "Wait until the robot reports stopped motors and no motion request."
        if data.get("diagnostic_scan") or data.get("scan_status") in (1,2) or data.get("auto_scan_enabled"):
            return "Turn Auto scan OFF and wait for the sweep to finish and recenter."
        if data.get("imu_calibration_status") in (1,2):
            return "Wait for the current IMU calibration to finish."
        return ""

    def start_range_trial(self):
        data,fresh=self.current()
        reason=self.passive_readiness(data,fresh)
        if reason:
            self.range_trial.cancel(reason)
            self.range_trial_status.setText(reason)
            return
        baseline=(data.get("sequence"),self.dashboard.state.received_at)
        self.range_trial.start(self.reference_cm.value(),data.get("session_id"),baseline,time.monotonic())
        self.refresh()

    def cancel_range_trial(self):
        self.range_trial.cancel()
        self.refresh()

    def capture_message(self, action, message):
        (self.wheel_result if action.startswith("wheel_") else self.ir_result).setText(message)

    def request_capture(self, action):
        data,fresh=self.current()
        reason=self.passive_readiness(data,fresh)
        if reason:
            self.capture_message(action,reason)
            return
        if action.startswith("wheel_") and not data.get("valid"):
            self.capture_message(action,"Encoder feedback is invalid; inspect the wheel/encoder connections first.")
            return
        if action.startswith("wheel_") and not all(type(data.get(name)) is int and 0 <= data[name] <= 0xffffffff
                                                   for name in ("left_count","right_count")):
            self.capture_message(action,"Full encoder counts are unavailable; use the matching firmware.")
            return
        age_name,limit=("motion_age_ms",150) if action.startswith("wheel_") else ("line_age_ms",100)
        if data.get(age_name,65535)>limit or data.get("_packet_elapsed_ms",65535)>500:
            self._capture_pending=(action,data.get("session_id"),time.monotonic())
            self.capture_message(action,"Capture requested; waiting for the next fresh sensor sample (up to 3 seconds).")
        else:
            self.complete_capture(action,data)
        self.refresh()

    def complete_capture(self, action, data):
        if action.startswith("ir_"):
            self.ir_result.setText(self.ir_trial.capture(action[3:],data))
        elif action == "wheel_start":
            self._wheel_baseline=(data.get("session_id"),data.get("left_count"),data.get("right_count"))
            self.wheel_result.setText("Start captured. Roll by hand along the measured path, stop, then capture end counts.")
        elif action == "wheel_end":
            self.calculate_wheels(data)

    def compare_range(self):
        data, fresh = self.current()
        if (not fresh or not data.get("range_valid") or data.get("range_age_ms", 65535) > 300 or
                data.get("diagnostic_scan") or not data.get("motor_stopped") or data.get("motion_busy") or
                data.get("running") or data.get("manual")):
            self.range_result.setText("Reference comparison rejected: stop/disarm and wait for a current valid forward echo.")
            return
        measured, expected = data.get("distance", 0), self.reference_cm.value()
        self.range_result.setText(f"Reference {expected:.1f} cm; measured {measured:.1f} cm; "
            f"error {measured - expected:+.1f} cm. One sample is not calibration. Repeat at other distances. No correction applied or saved.")

    def capture_wheels(self):
        self.request_capture("wheel_start")

    def finish_wheels(self):
        self.request_capture("wheel_end")

    def calculate_wheels(self, data):
        if not self._wheel_baseline:
            self.wheel_result.setText("Capture start counts first.")
            return
        session,left,right=self._wheel_baseline
        if session != data.get("session_id"):
            self._wheel_baseline=None
            self.wheel_result.setText("Robot restarted; discard this trial and capture new starting counts.")
            return
        def delta(end,start):
            return ((end-start+0x80000000)&0xffffffff)-0x80000000
        changes=(delta(data["left_count"],left),delta(data["right_count"],right))
        if any(abs(value)<20 for value in changes):
            self.wheel_result.setText("Trial rejected: collect at least 20 count changes on each wheel. Previous parameters remain unchanged.")
            return
        counts=tuple(round(abs(value)*100/self.travel_cm.value()) for value in changes)
        self._wheel_result=dict(travel_cm=self.travel_cm.value(),left_counts_per_metre=counts[0],
            right_counts_per_metre=counts[1],signed_deltas=changes,session_id=session,applied=False)
        self.wheel_result.setText(f"Candidate counts/metre: left {counts[0]}, right {counts[1]} "
            f"(signed changes {changes[0]}, {changes[1]}). Repeat straight trials; candidates are NOT applied or saved.")

    def export_report(self):
        data,fresh=self.current()
        report=dict(utc=datetime.now(timezone.utc).isoformat(),
            scope="Calibration/check evidence only; range, encoder and IR checks do not change firmware parameters.",
            robot_report_fresh=fresh,robot_session_id=data.get("session_id"),
            ultrasonic_reference_check=self.range_trial.previous_result,
            wheel_candidate=self._wheel_result,
            ir_surfaces=dict(self.ir_trial.surfaces),ir_session=self.ir_trial.session,
            imu_last_report=dict(status=data.get("imu_calibration_status"),sequence=data.get("imu_calibration_sequence"),
                bias_mg=[data.get("imu_calibration_bias_"+axis) for axis in "xyz"],persistence="RAM only"))
        path,_=QFileDialog.getSaveFileName(self,"Export calibration/check evidence","sensor-checks.json","JSON (*.json)")
        if path:
            try:
                Path(path).write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
            except OSError as exc:
                QMessageBox.warning(self,"Report export failed",str(exc))

    def closeEvent(self,event):
        if self.range_trial.active:
            self.range_trial.cancel("Dialog closed; trial canceled. Previous completed result retained.")
        self._capture_pending=None
        super().closeEvent(event)
