"""Bounded, credential-free desktop sensor logs; diagnostics never imply liveness."""
from collections import deque
import csv
from datetime import datetime, timezone
import io
import json
import math
from pathlib import Path
import time

SUBSYSTEMS = ("system", "network", "motors", "line", "imu", "sonar", "navigation", "commands")
SEVERITIES = ("DEBUG", "INFO", "WARN", "ERROR")
MAX_RECORDS = 2000
MAX_RECORD_BYTES = 2048
MAX_EXPORT_BYTES = 4 * 1024 * 1024
PRIVATE_KEYS = ("password", "secret", "credential", "token", "ssid", "username")
SENSOR_FIELDS = {
    "motors": ("left_speed", "right_speed", "left_target", "right_target", "left_count", "right_count",
               "left_distance_mm", "right_distance_mm", "left_invalid", "right_invalid", "calibrated", "valid", "motion_age_ms"),
    "line": ("l", "r", "line_state", "code", "barcode_dropped_edges", "line_age_ms"),
    "imu": ("imu_flags", "imu_age_ms", "pitch_deg", "roll_deg", "heading_deg", "turn_rate_dps",
            "hump_state", "motion_event", "completed_humps", "impact_count", "height_valid", "height_source",
            "current_height_mm", "maximum_height_mm", "imu_calibration_status",
            "imu_calibration_progress", "imu_calibration_reason", "imu_calibration_retained",
            "imu_calibration_sequence", "imu_calibration_bias_x", "imu_calibration_bias_y", "imu_calibration_bias_z"),
    "sonar": ("distance", "range_valid", "range_age_ms", "ultrasonic_enabled", "scan_phase", "scan_status",
              "scan_angle_deg", "scan_valid_rays", "profile_sequence", "profile_ready", "profile_valid",
              "profile_age_ms", "closest_distance_cm", "apparent_width_cm", "apparent_width_available",
              "width_valid", "left_clearance_cm", "right_clearance_cm", "scan_distances_cm",
              "auto_scan_enabled", "auto_scan_period_ms", "auto_scan_state", "scan_duration_ms",
              "scan_elapsed_ms", "scan_progress", "servo_pwm_status", "servo_pulse_us", "scan_pwm_fault",
              "scan_no_return_mask", "fine_no_return_mask", "fine_start_deg", "fine_distances_cm"),
    "navigation": ("nav_state", "act", "running", "manual", "safety_stop", "motor_stopped", "motion_busy",
                   "motion_failed", "faults", "start_blockers", "manual_test_enabled",
                   "manual_result_valid", "manual_result", "manual_result_sequence"),
}
CHANGE_FIELDS = {
    "motors": ("valid", "calibrated"), "line": ("line_state", "code", "barcode_dropped_edges"),
    "imu": ("imu_flags", "hump_state", "motion_event", "impact_count", "completed_humps", "height_valid",
            "imu_calibration_status", "imu_calibration_sequence"),
    "sonar": ("scan_status", "profile_sequence", "range_valid", "ultrasonic_enabled", "auto_scan_enabled", "auto_scan_state", "servo_pwm_status"),
    "navigation": ("nav_state", "safety_stop", "running", "manual", "motion_failed", "faults", "start_blockers"),
}


def _safe_fields(fields):
    """Allow bounded scalar/numeric arrays only, excluding credential keys recursively."""
    clean = {}
    for key, value in list(fields.items())[:40]:
        key = str(key)[:48]
        if any(private in key.lower() for private in PRIVATE_KEYS) or key.lower() in ("profile", "connection_profile", "saved_profile"):
            continue
        if type(value) is float and not math.isfinite(value):
            continue
        if value is None or type(value) in (bool, int, float):
            clean[key] = value
        elif isinstance(value, str):
            # Sensor labels are short; never copy arbitrary profile/error bodies.
            clean[key] = value.replace("\n", " ").replace("\r", " ")[:96]
        elif isinstance(value, (list, tuple)):
            clean[key] = [item for item in value[:16] if type(item) in (bool, int, float) and (type(item) is not float or math.isfinite(item))]
    return clean


class DebugLogStore:
    def __init__(self, capacity=MAX_RECORDS):
        self.capacity = min(MAX_RECORDS, max(1, int(capacity)))
        self.records = deque(maxlen=self.capacity)
        self.evicted = 0
        self.revision = 0
        self._last_sample = {}
        self._changes = {}
        self._diag_sequence = {}
        self.diagnostic_rejected = 0

    def add(self, subsystem, severity, event, fields=None, *, session_id=None,
            robot_uptime_ms=None, sequence=None, source="gui"):
        subsystem = {"motor": "motors", "motion": "motors", "wifi": "network", "mqtt": "network",
                     "barcode": "line", "ultrasonic": "sonar", "command": "commands"}.get(subsystem, subsystem)
        if subsystem not in SUBSYSTEMS:
            subsystem = "system"
        severity = "WARN" if severity == "WARNING" else severity
        if isinstance(severity, int):
            severity = SEVERITIES[min(3, max(0, severity))]
        if severity not in SEVERITIES:
            severity = "INFO"
        record = dict(utc=datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                      subsystem=subsystem, severity=severity, event=str(event)[:72], source=source,
                      session_id=session_id, robot_uptime_ms=robot_uptime_ms,
                      sequence=sequence, fields=_safe_fields(fields or {}))
        while len(json.dumps(record, ensure_ascii=True, allow_nan=False).encode("utf-8")) > MAX_RECORD_BYTES:
            record["fields"].pop(next(reversed(record["fields"])))
        if len(self.records) == self.capacity:
            self.evicted += 1
        self.records.append(record)
        self.revision += 1
        return record

    def clear(self):
        self.records.clear()
        self.evicted = 0
        self.revision += 1

    def filtered(self, subsystem="all", minimum="DEBUG"):
        level = SEVERITIES.index(minimum)
        return [row for row in self.records if (subsystem == "all" or row["subsystem"] == subsystem)
                and SEVERITIES.index(row["severity"]) >= level]

    def ingest_telemetry(self, data, now=None):
        now = time.monotonic() if now is None else now
        session = data.get("session_id")
        for subsystem, names in SENSOR_FIELDS.items():
            fields = {key: data[key] for key in names if key in data}
            signature = tuple(data.get(name) for name in CHANGE_FIELDS[subsystem])
            key = (session, subsystem)
            changed = key not in self._changes or self._changes[key] != signature
            # Bound even rapidly alternating event streams to 5 Hz/subsystem.
            elapsed = now - self._last_sample.get(key, -float("inf"))
            if elapsed < (0.2 if changed else 1.0):
                continue
            self._changes[key] = signature
            self._last_sample[key] = now
            severity = "INFO"
            if subsystem == "imu" and (not data.get("imu_flags", 0) & 1 or data.get("imu_age_ms", 65535) > 100):
                severity = "WARN"
            if subsystem == "motors" and not data.get("valid"):
                severity = "WARN"
            if subsystem == "navigation" and data.get("faults", 0):
                severity = "WARN"
            self.add(subsystem, severity, "state_change" if changed else "sensor_snapshot", fields,
                     session_id=session, robot_uptime_ms=data.get("uptime_ms"),
                     sequence=data.get("sequence"), source=data.get("source", "unknown"))
        # Only the current boot's rate/transition history is retained.
        self._last_sample = {key: value for key, value in self._last_sample.items() if key[0] == session}
        self._changes = {key: value for key, value in self._changes.items() if key[0] == session}

    def ingest_diagnostic(self, packet, state, now=None, retained=False):
        """Accept diagnostics only for a current live boot; do not update TelemetryState."""
        now = time.monotonic() if now is None else now
        session = packet.get("session_id")
        if (retained or not state.connected or state.robot_status(now) != "ONLINE" or
                state.data.get("source") != "pico" or session != state.data.get("session_id") or
                state.received_at is None or now - state.received_at > 1.0):
            self.diagnostic_rejected += 1
            return False
        sequence = packet.get("sequence")
        if type(sequence) is not int or not 0 <= sequence <= 65535:
            self.diagnostic_rejected += 1
            return False
        previous = self._diag_sequence.get(session)
        if previous is not None and not 0 < ((sequence - previous) & 65535) < 32768:
            self.diagnostic_rejected += 1
            return False
        # Compare wrapping robot times; a debug backlog must not look current.
        estimated = (state.data.get("uptime_ms", 0) + max(0, int((now-state.received_at)*1000))) & 0xffffffff
        age = (estimated - packet.get("uptime_ms", estimated)) & 0xffffffff
        if age > 10000 and age < 0xfffffc18:  # allow <=1000 ms newer than last snapshot
            self.diagnostic_rejected += 1
            return False
        self._diag_sequence = {session: sequence}
        fields = dict(packet.get("fields", {}))
        fields["firmware_log_drops"] = packet.get("dropped", 0)
        self.add(packet.get("subsystem", "system"), packet.get("severity", "INFO"),
                 packet.get("event", "diagnostic"), fields, session_id=session,
                 robot_uptime_ms=packet.get("uptime_ms"), sequence=sequence, source="pico_debug")
        return True

    @staticmethod
    def export_rows(rows, path, csv_format=False):
        """Write a bounded selected snapshot. Called by GUI export worker, not MQTT callbacks."""
        keys = ("utc", "subsystem", "severity", "event", "source", "session_id", "robot_uptime_ms", "sequence", "fields")
        chunks = []
        if csv_format:
            output = io.StringIO(newline="")
            csv.writer(output).writerow(keys)
            chunks.append(output.getvalue().encode("utf-8"))
        written = 0
        total = sum(map(len, chunks))
        for row in rows[-MAX_RECORDS:]:
            if csv_format:
                output = io.StringIO(newline="")
                values = [json.dumps(row[key], ensure_ascii=True) if key == "fields" else row[key] for key in keys]
                csv.writer(output).writerow(values)
                chunk = output.getvalue().encode("utf-8")
            else:
                chunk = (json.dumps(row, ensure_ascii=True, allow_nan=False) + "\n").encode("utf-8")
            if total + len(chunk) > MAX_EXPORT_BYTES:
                break
            chunks.append(chunk)
            total += len(chunk)
            written += 1
        Path(path).write_bytes(b"".join(chunks))
        return written, total
