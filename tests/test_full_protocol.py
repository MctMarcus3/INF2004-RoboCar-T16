"""C/Python golden, legacy compatibility, feature bounds and exhaustive commands."""
import random
import re
import sys
from pathlib import Path

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root))
import robot_protocol as p

fields = [(name, int(bits)) for name, bits in re.findall(
    r"ROBOT_FIELD\((\w+),\s*(\d+)\)",
    (root / "app_program/robot_wire_fields.def").read_text(encoding="utf-8"))]
assert fields == list(p.FULL_FIELDS)
assert p.FULL_BITS == 1075 and p.FULL_BYTES == 135
packet = bytes.fromhex((root / "tests/full_protocol_golden.hex").read_text(encoding="utf-8"))
s = p.decode_telemetry(packet)
assert s["source"] == "pico" and s["session_id"] == 0x12345678 and s["sequence"] == 0x3210
assert s["left_distance_mm"] == -123456 and s["right_distance_mm"] == 123456
assert s["pitch_deg"] == -12.34 and s["motion_event"] == 7
assert s["height_valid"] == 1 and s["height_source"] == 1
assert [s[key] for key in ("range_age_ms", "profile_age_ms", "line_age_ms", "motion_age_ms")] == [40, 60, 20, 40]
assert s["scan_distances_cm"] == [0, 1, 4, 12, 33, 70, 100, 200, 250, 300, 350, 399, 400]
assert p.encode_telemetry(s) == packet
assert len(packet) == 135 and not packet[-1] & 0xf8
assert s["start_blockers"] == 0x603 and s["manual_test_enabled"] == 0
expected_extension = dict(feature_revision=2, auto_scan_enabled=1, auto_scan_period_ms=60000,
    auto_scan_state=7, scan_duration_ms=8123, scan_elapsed_ms=4321, scan_progress=18,
    servo_pwm_status=1, servo_pulse_us=1444, imu_calibration_status=4,
    imu_calibration_progress=199, imu_calibration_retained=1, imu_calibration_sequence=0xbeef,
    imu_calibration_reason=4, imu_calibration_bias_x=-153, imu_calibration_bias_y=0,
    imu_calibration_bias_z=153, manual_result_valid=1, manual_result=11,
    manual_result_sequence=0x5678, wifi_connected=1, mqtt_connected=1, wifi_phase=3,
    ip_addr=0xc0a81249)
for name, value in expected_extension.items():
    assert s[name] == value, (name, s[name], value)

# Fixed archived105-byte v3 frame remains readable with no invented feature fields.
archived_v3 = bytes.fromhex(
    "c3b3a2918090015307002846544229b7edf97ebc52d028001bcf8a46025397dbbf05c00500"
    "b8c3ff1f483c0060c0cae3c7f5c9780cf8ec257cbe0cc0b624a3d5d41e754d010500000006"
    "0000000002106010c2081964fa587a7d0c390f0005000a800a0000c00e0c00")
old_v3 = p.decode_telemetry(archived_v3)
assert len(archived_v3) == 105 and old_v3["version"] == 3
assert old_v3["start_blockers"] == 0x607 and "feature_revision" not in old_v3
assert old_v3["scan_distances_cm"] == s["scan_distances_cm"]
assert p._pack(p.V3_FIELDS, p._unpack(p.V3_FIELDS, archived_v3)) == archived_v3
legacy = bytearray(archived_v3[:102])
legacy[0] = (legacy[0] & ~3) | 2
old = p.decode_telemetry(bytes(legacy))
assert old["version"] == 2 and "manual_test_enabled" not in old and "feature_revision" not in old

raw = p._unpack(p.FULL_FIELDS, packet)
invalid_fields = {"feature_revision": (0, 1, 3), "auto_scan_period_offset": (119, 127),
    "scan_progress": (19, 31), "servo_pwm_status": (6, 7), "servo_pulse_us": (2501, 4095),
    "imu_calibration_status": (6, 7), "imu_calibration_progress": (201, 255),
    "imu_calibration_bias_x": (307, 511), "imu_calibration_bias_y": (307,),
    "imu_calibration_bias_z": (307,), "manual_result": (12, 15), "wifi_phase": (7,),
    "scan_valid_rays": (14, 15)}
for name, values in invalid_fields.items():
    for value in values:
        bad = p._pack(p.FULL_FIELDS, dict(raw, **{name: value}))
        try:
            p.decode_telemetry(bad)
        except ValueError:
            pass
        else:
            raise AssertionError(("Reserved feature value accepted", name, value))
assert p.decode_telemetry(packet[:127] + bytes([packet[127] | 0x20]) + packet[128:])["scan_pwm_fault"] == 1
for pad in (0x08, 0x40, 0x80, 0xf8):
    bad = packet[:-1] + bytes([packet[-1] | pad])
    try:
        p.decode_telemetry(bad)
    except ValueError:
        pass
    else:
        raise AssertionError("Nonzero feature padding accepted")

assert p.decode_command(p.encode_command("REQUEST_SCAN")) == {"command": "REQUEST_SCAN"}
assert p.encode_command("CALIBRATE_IMU") == b"\x08"
assert p.decode_command(b"\x08") == {"command": "CALIBRATE_IMU"}
accepted = 0
for value in range(65536):
    payload = value.to_bytes(2, "little")
    valid = ((value & 3 == 1 and value >> 2 <= 9900) or
             (value & 3 == 2 and value >> 11 == 0 and (value >> 2) & 63 < 39 and (value >> 8) & 7 < 7) or
             (value & 15 == 12 and value >> 12 == 0 and value >> 5 <= 118))
    try:
        p.decode_command(payload)
    except ValueError:
        assert not valid, value
    else:
        assert valid, value
        accepted += 1
assert accepted == 9901 + 273 + 238
for period in range(100, 10001):
    assert p.decode_command(p.encode_command("SET_TELEMETRY_RATE", period))["value_ms"] == period
for enabled in (False, True):
    for period in range(1000, 60001, 500):
        assert p.decode_command(p.encode_command("SET_AUTO_SCAN", dict(enabled=enabled, period_ms=period))) == dict(
            command="SET_AUTO_SCAN", enabled=enabled, period_ms=period)
for malformed in ({}, {"enabled": True}, {"enabled": 2, "period_ms": 2000},
                  {"enabled": True, "period_ms": 999}, {"enabled": True, "period_ms": 1501},
                  {"enabled": True, "period_ms": 60500}, {"enabled": True, "period_ms": True}):
    try:
        p.encode_command("SET_AUTO_SCAN", malformed)
    except ValueError:
        pass
    else:
        raise AssertionError(("Invalid auto-scan setting accepted", malformed))
for forbidden in ("STOP", "START", "RUN", "STRAIGHT", "LEFT", "RIGHT", "UTURN_L", "UTURN_R"):
    try:
        p.encode_command(forbidden)
    except ValueError:
        pass
    else:
        raise AssertionError("Assessment diagnostic codec accepted remote motion")

rng = random.Random(16)
random_feature_names = tuple(name for name in expected_extension if name != "feature_revision")
for _ in range(1000):
    d = dict(source="simulator", session_id=rng.randrange(1 << 32), sequence=rng.randrange(1 << 16),
        uptime_ms=rng.randrange(1 << 32), left_speed=rng.randrange(-1000, 1001) / 10,
        right_speed=rng.randrange(-1000, 1001) / 10, left_distance_mm=rng.randrange(-(1 << 31), 1 << 31),
        right_distance_mm=rng.randrange(-(1 << 31), 1 << 31), pitch_deg=rng.randrange(-9000, 9001) / 100,
        roll_deg=rng.randrange(-18000, 18001) / 100, heading_deg=rng.randrange(36000) / 100,
        scan_distances_cm=[rng.randrange(401) for _ in range(13)], auto_scan_enabled=rng.randrange(2),
        auto_scan_period_ms=1000 + 500 * rng.randrange(119), auto_scan_state=rng.randrange(8),
        scan_duration_ms=rng.randrange(65536), scan_elapsed_ms=rng.randrange(65536), scan_progress=rng.randrange(19),
        servo_pwm_status=rng.randrange(6), servo_pulse_us=rng.randrange(2501),
        imu_calibration_status=rng.randrange(6), imu_calibration_progress=rng.randrange(201),
        imu_calibration_retained=rng.randrange(2), imu_calibration_sequence=rng.randrange(65536),
        imu_calibration_reason=rng.randrange(8), imu_calibration_bias_x=rng.randrange(-153, 154),
        imu_calibration_bias_y=rng.randrange(-153, 154), imu_calibration_bias_z=rng.randrange(-153, 154),
        manual_result_valid=rng.randrange(2), manual_result=rng.randrange(12),
        manual_result_sequence=rng.randrange(65536), wifi_connected=rng.randrange(2), mqtt_connected=rng.randrange(2),
        wifi_phase=rng.randrange(7), ip_addr=rng.randrange(1 << 32))
    decoded = p.decode_telemetry(p.encode_telemetry(d))
    for name in ("session_id", "sequence", "uptime_ms", "left_speed", "right_speed", "left_distance_mm",
                 "right_distance_mm", "pitch_deg", "roll_deg", "heading_deg", "scan_distances_cm") + random_feature_names:
        assert decoded[name] == d[name], name
for bad in (b"", packet[:-1], packet + b"\x00", bytes([packet[0] & ~3]) + packet[1:]):
    try:
        p.decode_telemetry(bad)
    except ValueError:
        pass
    else:
        raise AssertionError("Invalid length/version accepted")
for source in ("pico", "simulator"):
    for status in ("online", "offline"):
        hb = p.decode_heartbeat(p.encode_heartbeat(0xffffffff, 65535, 0xffffffff, status, source))
        assert hb == dict(session_id=0xffffffff, sequence=65535, uptime_ms=0xffffffff, source=source, status=status)
bad_heartbeat = bytearray(p.encode_heartbeat(1, 2, 3))
bad_heartbeat[-1] |= 128
try:
    p.decode_heartbeat(bad_heartbeat)
except ValueError:
    pass
else:
    raise AssertionError("Invalid heartbeat padding accepted")
print("Full protocol: 1075-bit C golden, v3/v2 archived frames, all65536 command words, 238 auto-scan settings, 1000 extended round trips and reserved ranges/padding passed.")
