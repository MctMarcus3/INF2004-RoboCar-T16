"""Bounded last-valid IMU presentation, independent of control validity.

MQTT snapshots normally arrive every 200 ms, slower than the 100 ms control
freshness limit. Keep a number in its own cell while a separate status and age
describe it. Never alter the received snapshot or use this cache for commands.
"""
from dataclasses import dataclass
import math


IMU_NUMBERS = ("pitch_deg", "roll_deg", "heading_deg", "turn_rate_dps",
               "maximum_height_mm", "current_height_mm")
IMU_READOUTS = IMU_NUMBERS + ("hump_state", "motion_event", "height_source")
HOLD_SECONDS = 3.0
SENSOR_RULES = {
    "line": ("line_age_ms", 100, ("line_state", "line_left", "line_right", "barcode")),
    "motion": ("motion_age_ms", 150, ("left_speed", "right_speed", "left_target", "right_target",
        "left_distance_mm", "right_distance_mm", "left_count", "right_count", "left_invalid", "right_invalid",
        "motion_busy")),
    "range": ("range_age_ms", 300, ("distance",)),
}
SENSOR_READOUTS = {name: group for group, (_, _, names) in SENSOR_RULES.items() for name in names}


@dataclass(frozen=True)
class Readout:
    value: object
    age_ms: int
    current: bool


class ImuReadouts:
    def __init__(self):
        self.reset()

    def reset(self):
        self.session = None
        self.packet = None
        self.values = {}
        self.source_valid = False

    def update(self, data, received_at):
        session = data.get("session_id")
        if session != self.session:
            self.reset()
            self.session = session
        key = (session, data.get("sequence"), received_at)
        if key == self.packet or received_at is None:
            return
        self.packet = key
        source_age = data.get("imu_age_ms", 65535)
        self.source_valid = bool(data.get("imu_flags", 0) & 1 and
                                 source_age <= 100 and
                                 data.get("imu_calibration_status") not in (1, 2))
        if not self.source_valid:
            return  # An invalid sample must never replace a valid reading.
        sampled_at = received_at - source_age / 1000.0
        for name in IMU_READOUTS:
            value = data.get(name)
            if name == "maximum_height_mm":
                # Firmware retains max after resetting the active height flag.
                # It only stores a positive max after accepting an estimate.
                if not isinstance(value, (int, float)) or value <= 0:
                    self.values.pop(name, None)
                    continue
            elif (name.endswith("height_mm") or name == "height_source") and not data.get("height_valid"):
                self.values.pop(name, None)
                continue
            if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
                self.values[name] = (value, sampled_at)

    def reading(self, name, now, stream_fresh):
        stored = self.values.get(name)
        if stored is None:
            return None
        value, sampled_at = stored
        age = max(0, now - sampled_at)
        if age > HOLD_SECONDS:
            return None
        return Readout(value, round(age * 1000), bool(stream_fresh and self.source_valid and age <= .1))

    def status(self, now, stream_fresh, data):
        if data.get("imu_calibration_status") in (1, 2):
            return "CALIBRATING · last values held"
        any_held = any(self.reading(name, now, stream_fresh) is not None for name in IMU_NUMBERS)
        if not any_held:
            return "NO VALID SAMPLE"
        if not stream_fresh:
            return "STALE LINK · last values held"
        if not self.source_valid:
            return "INVALID SAMPLE · last values held"
        return "RECEIVING · last valid values"


class SensorReadouts:
    """Last-valid display for wheels/IR/range; never an input to arming.

    Cell content does not alternate between a value and a long age error.
    Current source age and per-card status are deliberately separate.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.session = None
        self.packet = None
        self.received_at = None
        self.period_ms = 200
        self.values = {}
        self.source_valid = {}

    def update(self, data, received_at):
        if data.get("session_id") != self.session:
            self.reset()
            self.session = data.get("session_id")
        key = (self.session, data.get("sequence"), received_at)
        if received_at is None or key == self.packet:
            return
        self.packet = key
        self.received_at = received_at
        self.period_ms = data.get("telemetry_period_ms", 200)
        normalized = dict(data, line_left=data.get("l"), line_right=data.get("r"),
                          barcode=data.get("code", data.get("barcode")))
        for group, (age_name, limit, fields) in SENSOR_RULES.items():
            age = data.get(age_name, 65535)
            valid = age <= limit
            if group == "range": valid = valid and bool(data.get("range_valid"))
            if group == "motion": valid = valid and bool(data.get("valid") and data.get("calibrated"))
            self.source_valid[group] = valid
            if not valid:
                continue
            for name in fields:
                value = normalized.get(name)
                if value is None or isinstance(value, float) and not math.isfinite(value):
                    continue
                self.values[name] = (value, received_at - age / 1000)

    def reading(self, name, now, stream_fresh):
        record = self.values.get(name)
        if record is None:
            return None
        value, sampled_at = record
        age = max(0, now - sampled_at)
        if age > HOLD_SECONDS:
            return None
        group = SENSOR_READOUTS[name]
        limit = SENSOR_RULES[group][1]
        return Readout(value, round(age * 1000), bool(stream_fresh and self.source_valid.get(group) and age*1000 <= limit))

    def delayed(self, group, now, stream_fresh):
        return (not stream_fresh or not self.source_valid.get(group) or self.received_at is None or
                now - self.received_at > max(.6, 3*self.period_ms/1000))

    def status(self, group, now, stream_fresh):
        if not any(self.reading(name, now, stream_fresh) is not None for name in SENSOR_RULES[group][2]):
            return "NO VALID SAMPLE"
        if not stream_fresh:
            return "STALE LINK · last values held"
        if not self.source_valid.get(group):
            return "INVALID SAMPLE · last valid values held"
        if self.delayed(group, now, stream_fresh):
            return "DELAYED · last values held"
        return "RECEIVING · last valid values"
