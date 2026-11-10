"""Bounded feedback for an explicit stopped scan, with no I/O or retries."""

from sonar_profile import bench_edge_scan, scan_position_total

def scan_blocker(data, fresh, packet_age=None):
    if not fresh or data.get("source") != "pico":
        return "Wait for live Pico telemetry and heartbeat."
    if packet_age is not None and packet_age > .5:
        return f"Last robot packet is {packet_age:.1f} s old; wait for updates within 0.5 s before requesting a scan."
    if data.get("version", 0) < 3:
        return "Flash the matching firmware to request a stopped scan."
    if data.get("nav_state") == 15:
        return "Body-scan image: local GP20 starts the wheel-turn scan; GP21 stops. Head-only scans are disabled."
    if not data.get("ultrasonic_enabled"):
        return "Ultrasonic acquisition is disabled."
    if data.get("servo_pwm_status", 0) >= 2:
        return "Servo PWM registers report a fault; inspect the servo signal status before scanning."
    if data.get("imu_calibration_status") in (1, 2):
        return "Wait for IMU calibration to finish."
    if data.get("running") or data.get("manual") or data.get("nav_state") in (9, 10, 11):
        return "STOP / DISARM first; local manual permission also owns the sensor until it is disarmed."
    if data.get("diagnostic_scan") or data.get("scan_status") in (1, 2):
        return "A scan is already queued or acquiring; wait for it to finish."
    if not data.get("motor_stopped") or data.get("motion_busy"):
        return "Wait for stopped motors and no motion request."
    return ""


class StoppedScanRequest:
    def __init__(self):
        self.pending = None
        self.message = "No stopped scan requested in this dashboard session."
        self.phase = "IDLE"

    def queued(self, data, received_at, now):
        self.pending = dict(session=data.get("session_id"), baseline=received_at,
                            profile=data.get("profile_sequence"), sent=now,
                            uptime=data.get("uptime_ms", 0))
        self.phase = "QUEUED"
        self.message = "Request queued locally; waiting for the robot to report scan acquisition."

    def rejected(self, reason):
        self.pending = None
        self.phase = "REJECTED"
        self.message = reason

    def diagnostic(self, record):
        if not self.pending or record.get("session_id") != self.pending["session"]:
            return
        fields = record.get("fields", {})
        # The existing diagnostic command has no unique scan-request ID. Only
        # same-boot, newer robot outcomes are relevant; never claim shaft motion.
        delta = (record.get("uptime_ms", record.get("robot_uptime_ms", 0)) - self.pending["uptime"]) & 0xffffffff
        if delta >= 0x80000000 or fields.get("opcode") != 0 or fields.get("operation") != 1:
            return
        if fields.get("outcome") == 0:
            self.message = "Robot reported scan request accepted; waiting for acquisition/progress."
        else:
            self.rejected("Robot rejected the stopped scan. Disarm manual permission, stop all motion and wait for calibration to finish; then retry once.")

    def update(self, data, fresh, received_at, now):
        if not self.pending:
            return
        request = self.pending
        if data.get("session_id") != request["session"]:
            self.rejected("Robot restarted; request canceled. Reconnect and request a new stopped scan.")
            return
        limit = 60 if data.get("manual_test_enabled") else 40  # bench sweep moves the wheels
        if now-request["sent"] > limit:
            self.phase = "TIMED OUT"
            self.message = f"Scan exceeded {limit} seconds without a completed result. Inspect the Commands log and sensor task; no automatic retry was sent."
            self.pending = None
            return
        new_frame = fresh and received_at is not None and received_at > request["baseline"]
        status = data.get("scan_status")
        if new_frame and (data.get("diagnostic_scan") or status in (1, 2)):
            self.phase = "SCANNING"
            progress = ("refining both edges after the 13 grid positions" if
                        bench_edge_scan(data) and data.get("scan_phase") == 2 else
                        f"{data.get('scan_progress', 0)}/{scan_position_total(data)} positions")
            self.message = ("Robot reports a sideways width sweep in progress: the robot turns, reverses and returns. "
                            "Keep clear; GP21 stops it." if data.get("manual_test_enabled") else
                            f"Robot reports scanning: {progress}; "
                            f"requested angle {data.get('scan_angle_deg', 90)}°. Physical rotation has no feedback sensor.")
        elif new_frame and data.get("profile_sequence") != request["profile"] and status in (3, 4, 5):
            self.phase = "COMPLETE"
            self.message = (f"Robot reports a completed sideways width sweep: {data.get('scan_valid_rays', 0)}/2 edges, "
                            f"{data.get('scan_duration_ms', 0)/1000:.2f} s. Check the width line above."
                            if data.get("manual_test_enabled") and data.get("scan_targeted") else
                            f"Robot reports a completed sweep: {data.get('scan_valid_rays', 0)}/13 valid rays, "
                            f"{data.get('scan_duration_ms', 0)/1000:.2f} s. Check the profile/width explanation.")
            self.pending = None
        elif new_frame and status == 7 and self.phase == "SCANNING":
            self.rejected("Robot aborted the scan. Inspect local STOP, sensor ownership and calibration before retrying.")
        elif now - request["sent"] > (limit if self.phase == "SCANNING" else 3):
            self.phase = "TIMED OUT"
            self.message = ("No scan progress/acceptance arrived before the timeout. Check fresh telemetry, the Commands log and sensor ownership. "
                            "No automatic retry was sent.")
            self.pending = None
