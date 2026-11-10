"""Explicit stopped measurements and local advisory geometry profiles."""
from pathlib import Path
import time

from PySide6.QtWidgets import (QDoubleSpinBox, QFileDialog, QFormLayout, QGridLayout, QGroupBox,
                              QLabel, QPushButton, QSizePolicy, QVBoxLayout)
from scan_geometry import ScanGeometry, fit_beam


class ScanGeometryPanel(QGroupBox):
    def __init__(self, dialog):
        super().__init__("Object width · measure servo travel, then beam")
        self.dialog = dialog
        self.dashboard = dialog.dashboard
        self.hold_until = 0
        self.hold_session = None
        layout = QVBoxLayout(self)
        note = QLabel("Keep DISARMED and Auto scan OFF. Hold each command, then measure the physical head axis "
            "with a protractor above the servo pivot: 0° right, 90° forward, 180° left. "
            "The head recenters after 45 seconds or Release; local STOP also cancels the hold. "
            "Do not turn the servo shaft by hand. Loading a profile never moves the head.")
        note.setWordWrap(True)
        layout.addWidget(note)
        row = QGridLayout()
        self.hold_buttons = []
        for angle in (30, 90, 150):
            button = QPushButton(f"Hold command {angle}°")
            button.clicked.connect(lambda checked=False, a=angle: self.hold(a))
            row.addWidget(button, len(self.hold_buttons)//2, len(self.hold_buttons)%2)
            self.hold_buttons.append(button)
        release = QPushButton("Release / recenter")
        release.clicked.connect(lambda: self.hold(None))
        row.addWidget(release, 1, 1)
        self.release_button = release
        layout.addLayout(row)
        self.readback = QLabel("No head measurement requested.")
        self.readback.setWordWrap(True)
        layout.addWidget(self.readback)
        form = QFormLayout()
        form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        self.angles = [self.spin(form, f"Physical angle at command {a}°", 0, 179, 0, "°") for a in (30, 90, 150)]
        self.spacing = self.spin(form, "Tx/Rx centre-to-centre spacing", 0, 100, 0, " mm")
        self.forward = self.spin(form, "Pivot → can midpoint, along head axis", -100, 100, 0, " mm")
        self.right = self.spin(form, "Pivot → can midpoint, toward head's right", -100, 100, 0, " mm")
        self.angle_unc = self.spin(form, "Protractor uncertainty", .1, 15, 2, "°")
        self.range_unc = self.spin(form, "Range / ruler uncertainty", .1, 20, 1, " cm")
        layout.addLayout(form)
        row = QGridLayout()
        for i, (title, action) in enumerate((("Apply measured geometry", self.apply_geometry),
                              ("Load profile…", self.load_profile), ("Save profile…", self.save_profile),
                              ("Use raw view", self.clear_geometry))):
            button = QPushButton(title)
            button.clicked.connect(action)
            row.addWidget(button, i//2, i%2)
        layout.addLayout(row)
        note = QLabel("After applying geometry, release the head. Place a measured box centrally with its face square "
            "to the robot and open space on both sides; take one stopped scan. Both edges must be bracketed. "
            "Start with the 20 cm reference setup. Measure the actual distance from the servo pivot to the face. "
            "A beam fit uses this box as calibration. Check another width at the same distance before relying on the result.")
        note.setWordWrap(True)
        layout.addWidget(note)
        form = QFormLayout()
        self.width = self.spin(form, "Reference box width", 1, 200, 20, " cm")
        self.distance = self.spin(form, "Pivot-to-face distance", 2, 400, 20, " cm")
        layout.addLayout(form)
        fit = QPushButton("Fit beam from latest stopped scan")
        fit.clicked.connect(self.fit)
        layout.addWidget(fit)
        self.message = QLabel("No measured geometry applied. Enter ruler/protractor measurements first.")
        self.message.setWordWrap(True)
        layout.addWidget(self.message)
        for label in self.findChildren(QLabel):
            label.setWordWrap(True)
            label.setMinimumWidth(0)
            label.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Preferred)

    @staticmethod
    def spin(form, label, low, high, value, suffix):
        field = QDoubleSpinBox()
        field.setDecimals(1)
        field.setRange(low, high)
        field.setValue(value)
        field.setSuffix(suffix)
        form.addRow(label, field)
        return field

    def hold_reason(self):
        data, fresh = self.dialog.current()
        if not fresh or data.get("source") != "pico" or data.get("_packet_elapsed_ms", 65535) > 500:
            return "Wait for current Pico telemetry and heartbeat."
        if (data.get("running") or data.get("manual") or not data.get("motor_stopped") or
                data.get("motion_busy") or data.get("auto_scan_enabled") or data.get("imu_calibration_status") in (1, 2)):
            return "DISARM, turn Auto scan OFF, and wait for stopped motors and no other calibration."
        own_hold = time.monotonic() < self.hold_until and self.hold_session == data.get("session_id")
        if (data.get("diagnostic_scan") or data.get("scan_status") in (1, 2)) and not own_hold:
            return "Wait for the current scan/hold to finish."
        return ""

    def hold(self, angle):
        reason = self.hold_reason() if angle is not None else ""
        if reason:
            self.message.setText(reason)
            return
        command = f"ROBOPAN {angle if angle is not None else 'RELEASE'}\n".encode("ascii")
        data, _ = self.dialog.current()
        session = data.get("session_id")
        def complete(ok, text):
            if ok:
                self.hold_until = time.monotonic()+44 if angle is not None else 0
                self.hold_session = session
            self.message.setText(text + (" · measure the head axis now; register values do not measure its angle." if ok and angle is not None else ""))
        try:
            self.dashboard.usb_job(command, b"ROBOPAN", callback=complete)
        except ValueError as exc:
            self.message.setText(str(exc))

    def refresh(self):
        reason = self.hold_reason()
        for button in self.hold_buttons:
            button.setEnabled(not reason and not self.dashboard.usb_busy)
            button.setToolTip(reason)
        self.release_button.setEnabled(not self.dashboard.usb_busy)
        data, fresh = self.dialog.current()
        if fresh:
            self.readback.setText(f"Requested {data.get('scan_angle_deg', '—')}° · PWM compare "
                f"{data.get('servo_pulse_us', '—')} µs · register status {data.get('servo_pwm_status', '—')}. "
                "Physical angle must be measured with a protractor.")
        else:
            self.readback.setText("Head register readback unavailable; an accepted hold expires without reconnection.")

    def read_geometry(self):
        return ScanGeometry(tuple(f.value() for f in self.angles), self.spacing.value(),
            self.forward.value(), self.right.value(), self.angle_unc.value(), self.range_unc.value())

    def activate(self, geometry):
        self.dashboard.scan_plot.geometry = geometry
        refs = ", ".join(f"{s.distance_cm:g} cm" for s in geometry.beam_samples) or "none"
        self.message.setText(f"Measured geometry active in desktop view. Beam reference distances: {refs}. "
            "Conditional flat-face model only; firmware navigation uses its existing uncalibrated data.")

    def apply_geometry(self):
        try:
            self.activate(self.read_geometry())  # New geometry invalidates old beam fits.
        except ValueError as exc:
            self.message.setText(str(exc))

    def clear_geometry(self):
        self.dashboard.scan_plot.geometry = None
        self.message.setText("Raw commanded-angle view active. No hardware change.")

    def fit(self):
        try:
            geometry = self.dashboard.scan_plot.geometry
            if geometry is None or self.read_geometry() != ScanGeometry(geometry.actual_angles_deg,
                    geometry.spacing_mm, geometry.pivot_forward_mm, geometry.pivot_right_mm,
                    geometry.angle_uncertainty_deg, geometry.range_uncertainty_cm):
                raise ValueError("Apply the measured geometry first; geometry edits discard old beam fits")
            data, fresh = self.dialog.current()
            reason = self.dialog.passive_readiness(data, fresh)
            if reason:
                raise ValueError(reason)
            geometry = fit_beam(data, geometry, self.width.value(), self.distance.value(), current=fresh)
            self.activate(geometry)
            s = geometry.beam_at(self.distance.value())
            self.message.setText(f"Reference fitted: right {s.right_deg:.1f}°, left {s.left_deg:.1f}°, "
                f"angular bound ±{s.uncertainty_deg:.1f}°. Test another box; fitting this reference is not validation.")
        except (ValueError, TypeError) as exc:
            self.message.setText(str(exc))

    def save_profile(self):
        geometry = self.dashboard.scan_plot.geometry
        if geometry is None:
            self.message.setText("Apply measured geometry before saving.")
            return
        path, _ = QFileDialog.getSaveFileName(self, "Save measured geometry", "scan-geometry.json", "JSON (*.json)")
        if path:
            try:
                Path(path).write_text(geometry.dumps(), encoding="utf-8")
                self.message.setText("Measured geometry saved. Load explicitly after restarting the dashboard.")
            except OSError as exc:
                self.message.setText(str(exc))

    def load_profile(self):
        path, _ = QFileDialog.getOpenFileName(self, "Load measured geometry", "", "JSON (*.json)")
        if not path:
            return
        try:
            geometry = ScanGeometry.loads(Path(path).read_text(encoding="utf-8"))
            for field, value in zip(self.angles, geometry.actual_angles_deg):
                field.setValue(value)
            for field, value in ((self.spacing, geometry.spacing_mm), (self.forward, geometry.pivot_forward_mm),
                    (self.right, geometry.pivot_right_mm), (self.angle_unc, geometry.angle_uncertainty_deg),
                    (self.range_unc, geometry.range_uncertainty_cm)):
                field.setValue(value)
            self.activate(geometry)
        except (ValueError, TypeError, KeyError, OSError) as exc:
            self.message.setText(f"Profile rejected: {exc}")
