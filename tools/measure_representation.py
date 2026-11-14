"""Measure application records with the real Cortex-M0+ ABI, without a build.

The reference is a controlled same-source scalar representation: remove only
bitfield widths from copies of application headers. Member order, base types,
nested records, strings, arrays and compiler flags remain identical. This is
NOT a historical firmware or whole-program RAM comparison. No source is edited.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import importlib.util
from pathlib import Path
import re
import shutil
import subprocess
import tempfile


RECORDS = {
    "RobotState": "robot_state.h",
    "MotionRequest": "motion_plan.h",
    "MotionPlan": "motion_plan.h",
    "NavigationCore": "navigation_logic.h",
    "ObstacleProfile": "obstacle_profile.h",
    "BarcodeDecoder": "barcode_decode.h",
    "TerrainHeight": "terrain_height.h",
    "EncoderCounter": "encoder.h",
    "EncoderReading": "encoder.h",
    "MotionFeedback": "motion_feedback.h",
    "PIDConfig": "PID.h",
    "PIDController": "PID.h",
    "imu_sample_t": "imu_monitor.h",
    "imu_monitor_config_t": "imu_monitor.h",
    "imu_accel_calibration_t": "imu_monitor.h",
    "imu_monitor_t": "imu_monitor.h",
    "buddy4_snapshot_t": "buddy4_data.h",
    "buddy4_report_t": "buddy4_utk.h",
    "lsm303dlhc_t": "lsm303dlhc_utk.h",
    "buddy4_t": "buddy4_utk.h",
    "RuntimeProfile": "runtime_profile.h",
    "Buddy1Link": "buddy1.h",
    "RobotCommand": "robot_protocol.h",
    "Buddy4CalibrationStatus": "buddy4_runtime.h",
    "OfflineTest": "offline_test.h",
    "MqttReceiver": "mqtt_receive.h",
    "BarcodeMapping": "robot_actions.h",
}
PRIVATE_RECORDS = {
    "ManualControlState": ("manual_test.c", "control", False),
    "BarcodeEdge": ("barcode.c", "BarcodeEdge", True),
    "AuditFaultState": ("robot_shared.c", "fault_state", False),
    "Buddy1BridgeFlags": ("buddy1_kernel.c", "flags", False),
    "Buddy1ConsoleState": ("buddy1_kernel.c", "input", False),
    "Buddy1NetworkState": ("buddy1_network.c", "state", False),
    "BarcodeHistory": ("barcode.c", "history", False),
    "PerceptionScanState": ("task_perception.c", "scan", False),
    "LineHistory": ("robot_navigation.c", "history", False),
    "LocalButtonState": ("robot_navigation.c", "buttons", False),
    "DiagnosticField": ("robot_diagnostics.c", "DiagnosticField", True),
    "DiagnosticQueueState": ("robot_diagnostics.c", "queue", False),
    "DiagnosticPreviousState": ("robot_diagnostics.c", "previous", False),
}

STRUCT_RE = re.compile(r"typedef\s+struct\s*\{([^{}]*)\}\s*(\w+)\s*;", re.S)
BIT_RE = re.compile(r":\s*(?:\d+|BUDDY1_COMMAND_LENGTH_BITS)(?=\s*;)")
COMMENT_RE = re.compile(r"/\*.*?\*/|//[^\n]*", re.S)


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()


def compiler_path(requested: str | None) -> str:
    if requested:
        return requested
    on_path = shutil.which("arm-none-eabi-gcc")
    if on_path:
        return on_path
    candidates = sorted((Path.home() / ".pico-sdk" / "toolchain").glob(
        "*/bin/arm-none-eabi-gcc.exe"))
    if not candidates:
        raise FileNotFoundError("Pass --compiler /path/to/arm-none-eabi-gcc")
    return str(candidates[-1])


def record_source(header: str, wanted: str) -> str:
    for match in STRUCT_RE.finditer(header):
        if match.group(2) == wanted:
            return match.group(0)
    raise ValueError(f"Record {wanted} not found")


def private_sources(app: Path) -> dict[str, str]:
    result = {}
    for name, (filename, variable, named) in PRIVATE_RECORDS.items():
        text = (app / filename).read_text()
        if named:
            result[name] = record_source(text, variable)
        else:
            match = re.search(r"(struct\s*\{[^{}]+\})\s+" + re.escape(variable) +
                              r"\s*(?:;|=)", text)
            if not match:
                raise ValueError(f"Cannot find private {filename}:{variable}")
            result[name] = "typedef " + match.group(1) + " " + name + ";"
    return result


def contract(record: str, name: str, ctype: str, bits: int | None,
             count: int | None, comment: str) -> str:
    """Human-readable declared contracts; widths themselves come from source."""
    if count is not None:
        if name == "scan_distances":
            return "13 x 9-bit values (0 invalid, 1..400 cm); three zero padding bits"
        if name == "fine_distances":
            return "5 x 9-bit medians (0 unknown, 1..400 cm); three zero pad bits; 5-degree steps"
        if name == "widths":
            return "9 x 18-bit unsigned widths, 0..200000 us or um; six zero padding bits"
        if ctype == "char":
            return f"At most {count - 1} encoded bytes plus NUL; byte strings, not numeric state"
        return comment or f"{count} addressable elements; see source contract"
    if record == "RuntimeProfile":
        return {"port": "1..65535 TCP port", "auth": "0 open, 1 WPA2 personal"}.get(name, comment)
    if record == "RobotCommand":
        return {"kind": "three diagnostic/configuration operations; opcode 3 rejected",
                "code": "39 Code39 symbols plus NONE, invalid codes rejected",
                "action": "seven agreed actions, value 7 rejected",
                "period_offset": "0..9900 ms; telemetry period = 100 + offset",
                "auto_scan_enabled": "explicit stopped-scan opt-in, 0 or 1",
                "auto_scan_period_offset": "0..118; minimum interval = 1000 + 500*n ms"}[name]
    if name in ("wifi_phase",):
        return "seven connection phases, 0..6"
    if name == "fine_start_offset":
        return "0 absent; 1..101 -> first fine angle 30..130 degrees, five medians at 5-degree spacing"
    if name == "wifi_elapsed_sec":
        return "0..4294967 seconds from full uint32 millisecond difference / 1000"
    if name in ("current_action", "action"):
        return "seven robot actions, 0..6"
    if name in ("last_barcode", "data", "code"):
        return "39 Code39 symbols plus NONE, requiring six bits"
    if name in ("nav_state",) or (record == "NavigationCore" and name == "state"):
        return "nine assessment plus three optional manual navigation states, 0..11"
    if name == "line_state":
        return "six line states, 0..5"
    if record == "DiagnosticField":
        return {"bits":"wire field width, 1..32", "minimum":"signed lower bound -18000..0; int16 sufficient", "maximum":"full uint32 upper range, up to4294967295"}[name]
    if record == "DiagnosticQueueState":
        return {"head":"0..31 ring index", "tail":"0..31 ring index", "used":"0..32 queue count"}[name]
    if record == "DiagnosticPreviousState":
        return {"nav":"0..11 plus uninitialized15", "faults":"five faults plus uninitialized63", "line":"six states plus uninitialized7", "imu_flags":"eight independent flags", "imu_state":"seven defined state bits", "link":"wifi/mqtt2 + phase3; uninitialized31"}[name]
    if name == "scan_phase":
        return "four scan phases, 0..3"
    if name in ("hump_state",):
        return "three hump states, 0..2"
    if name in ("motion_event",):
        return "eight motion events, 0..7 including incomplete hump"
    if name == "state" and record == "buddy4_snapshot_t":
        return "hump:2 + event:3 + impact:1 + completion:1; no stored spare bit"
    if name == "flags" and record == "buddy4_snapshot_t":
        return "eight defined validity/calibration/stale/error/overrun/experimental flags"
    if name == "mode":
        return "four stop/speed/distance/turn modes, 0..3"
    if name in ("phase", "offline_phase"):
        return "four offline test phases, 0..3"
    if name in ("offline_stop_reason", "offline_delay_reset_reason"):
        return "seven retained stop reasons, 0..6"
    if name == "offline_delay_seconds":
        return "0..7 displayed seconds, saturating"
    if name == "offline_delay_resets":
        return "0..15 countdown restarts, saturating"
    if "fraction" in name:
        return "signed remainder +/- (counts_per_metre - 1), at most +/-4294967294"
    if name in ("left_speed_dcms", "right_speed_dcms", "left_target_dcms", "right_target_dcms",
                "left_dcms", "right_dcms"):
        return "-1000..1000 tenths cm/s (0.1 cm/s precision)"
    if name in ("base_speed_dcms", "speed_dcms"):
        return "0..1000 tenths cm/s (motion request requires nonzero)"
    if name in ("left_pwm", "right_pwm"):
        return "-100..100 signed percent; internal actuator state, excluded from full MQTT frame"
    if name == "distance_mm":
        return "-60000..60000 mm, 1 mm precision"
    if name == "angle_ddeg":
        return "-3600..3600 tenths of degree"
    if name in ("pitch_cd", "previous_pitch_cd"):
        return "-9000..9000 centidegrees, 0.01 degree precision"
    if name == "roll_cd":
        return "-18000..18000 centidegrees, 0.01 degree precision"
    if name == "heading_cd":
        return "0..35999 centidegrees, 0.01 degree precision"
    if name == "turn_ddps":
        return "-7200..7200 tenths degree/s"
    if name in ("current_height_mm",):
        return "-1000..1000 mm, experimental height"
    if name == "current_peak_height_mm":
        return "0..1000 mm, experimental height; local console only"
    if name == "roll_track_width_mm":
        return "0 off, 1..400 mm accepted, above 400 rejects every sample; saturating setter"
    if name == "kinc_imu_height_mm":
        return "0 or 10..300 mm, other values disable KINc; saturating setter"
    if name == "test_encoder_tracker":
        return "IMU-only test build only; absent from the measured full-system layout"
    if name in ("last_height_mm", "maximum_height_mm", "last_completed_hump_height_mm",
                "maximum_hump_height_mm"):
        return "0..1000 mm, experimental height"
    if name in ("height_um", "current_hump_height_um"):
        return "-1000000..1000000 um, bounded integration/geometric estimate"
    if name in ("peak_um", "peak_hump_height_um"):
        return "0..1000000 um"
    if name == "vertical_velocity_um_s":
        return "-500000000..500000000 um/s, bounded arithmetic state"
    if name in ("ax_mg", "ay_mg", "az_mg", "accel_bias_x_mg", "accel_bias_y_mg"):
        return "-4096..4096 mg; includes negated raw endpoint"
    if name == "accel_bias_z_mg":
        return "-5096..3096 mg after removal of 1000 mg gravity"
    if "mag_offset" in name or name in ("mx_mgauss", "my_mgauss", "mz_mgauss"):
        return "signed 17-bit common magnetic-axis contract; offset setter clamps -65536..65535 mG"
    if name.startswith("sum_a"):
        return "sum of at most 65535 samples x +/-4096 mg; signed 29 bits"
    if name.startswith("square_a"):
        return "sum of at most 65535 samples x 4096^2 mg^2; unsigned 40 bits"
    if name == "acceleration_mg":
        return "0..14188 mg, corrected vector magnitude"
    if name == "forward_acceleration_mg":
        return "-8191..8191 mg"
    if name in ("vertical_acceleration_mg", "previous_vertical_acceleration_mg"):
        return "-1000..13188 mg, direct signed numeric representation"
    if "alpha_milli" in name:
        return "0..1000 thousandths, resolution 0.001"
    if name in ("climb_pitch_cd", "descend_pitch_cd", "level_pitch_cd", "acceleration_level_pitch_cd"):
        return "0..9000 centidegrees"
    if name == "acceleration_level_roll_cd":
        return "0..18000 centidegrees"
    if name == "turn_threshold_ddps":
        return "0..7200 tenths degree/s"
    if name in ("impact_threshold_mg", "stationary_threshold_mg"):
        return "0..14188 mg"
    if name == "acceleration_threshold_mg":
        return "0..8191 mg"
    if name == "hump_level_abort_ms":
        return "0..4095 ms"
    if name == "maximum_hump_duration_ms":
        return "0..65535 ms, direct uint16 (firmware sets 15000)"
    if name == "hump_level_wait_us":
        return "0..4095000 us (4095 ms duration limit)"
    if name == "hump_elapsed_us":
        return "0..65534999 us; stored only below the uint16 ms duration limit"
    if name == "maximum_dt_us":
        return "100..50000 us, direct uint16 numeric representation"
    if name == "collision_hold_ms":
        return "0..65535 ms, full configurable uint16 range"
    if name in ("front_distance_cm", "closest_distance_cm", "closest_cm", "left_clearance_cm", "right_clearance_cm"):
        return "0 invalid/unavailable; 1..400 cm, 1 cm precision"
    if name in ("scan_angle_deg", "closest_angle_deg", "closest_angle"):
        return "0..180 degrees, 1 degree precision"
    if name == "apparent_width_cm":
        return "0..800 cm acoustic span; width_valid remains false pending calibration"
    if name == "previous_ab":
        return "four quadrature levels, 0..3"
    if name in ("left_bad_samples", "right_bad_samples"):
        return "0..3 consecutive bad samples, saturating"
    if name == "line_confirmations":
        return "0..4 consecutive reacquisition samples, saturating at 4"
    if name == "stage":
        return "navigation stages 0..7, including terminal stage"
    if name == "offset_mm":
        return "225..450 mm validated navigation offset (body 50..500 mm / 2 + 200 mm)"
    if name == "index" and record == "BarcodeDecoder":
        return "0..9 barcode elements"
    if name == "used" and record == "MqttReceiver":
        return "0..64 received bytes; legacy parser excluded from full network owner"
    if record == "Buddy1ConsoleState" and name == "used":
        return "0..1151 collected USB bytes (1152-byte line capacity includes termination)"
    if record == "Buddy1NetworkState" and name in ("command_used", "command_expected"):
        return "0..2 binary diagnostic command bytes"
    if record == "AuditFaultState":
        return "five independent stall/encoder/IMU/no-echo/WiFi bits; unused bits rejected"
    if record == "PerceptionScanState":
        return {"stage": "four scan phases 0..3", "index": "0..13 ray iterator (13 terminal)",
                "visited": "one visited bit for each of 13 rays", "count": "0..3 median samples",
                "attempts": "0..5 acquisition attempts", "failures": "0..3 saturating no-echo failures",
                "d0": "0 invalid, 1..400 cm", "d1": "0 invalid, 1..400 cm",
                "d2": "0 invalid, 1..400 cm"}.get(name, "boolean 0/1")
    if record == "LineHistory":
        return {"same": "0..2 stable samples", "previous": "two binary line sensor levels",
                "stable": "two binary line sensor levels", "junction_ticks": "0..10 marker hold ticks"
                }.get(name, "boolean 0/1")
    if record == "LocalButtonState" and name.endswith("_count"):
        return "0..4 debounce samples, saturating at 4"
    if name == "previous_error":
        return "-200000..200000 milliunits"
    if name == "integral_term":
        return "-100000000..100000000 microunits"
    if name in ("output_min", "output_max"):
        return "-100000..100000 milliunits"
    if "gain" in name or (record == "PIDConfig" and name in ("kp", "ki", "kd")):
        return "0..65535 fixed-point gain; step 0.001, physical range 0..65.535"
    if name == "ip_addr":
        return "32-bit IPv4 numeric address; zero unavailable"
    if name == "height_source":
        return "0 acceleration fallback; 1 pitch + encoder path length"
    if bits == 1:
        return "boolean 0/1"
    if "sequence" in name:
        return "full-range wrapping publication/request sequence; consumers compare modulo width"
    if name in ("sample_count", "invalid_transitions", "left_invalid", "right_invalid",
                "left_encoder_invalid", "right_encoder_invalid"):
        return "0..65535, saturating sample/error counter"
    if "count" in name and ("encoder" in name or name in ("count", "left_count", "right_count")):
        return "full-range modulo-2^32 quadrature total; unspecified encoder resolution"
    if name.endswith("_mm"):
        return "signed full-range int32 boot-relative odometry; saturates at endpoints"
    if ctype == "uint64_t" and bits is None:
        return "64-bit hardware microsecond timestamp, no uptime wrap imposed"
    if ctype == "uint32_t" and bits is None:
        return "full-range uint32 modular time or saturating diagnostic counter; see member/source"
    if ctype in ("ID",):
        return "framework-owned kernel object identifier; preserve ABI"
    if ctype in RECORDS:
        return "nested measured application record (do not add aggregate sizes twice)"
    return comment or "See defining header/source for full-range numeric/framework contract"


def inventory(app: Path) -> list[dict]:
    rows = []
    sources = [(name, header, record_source((app / header).read_text(), name))
               for name, header in RECORDS.items()]
    sources += [(name, PRIVATE_RECORDS[name][0], source)
                for name, source in private_sources(app).items()]
    for name, header, source in sources:
        body = source[source.index("{") + 1:source.rindex("}")]
        # Comments are attached before removal only for any unspecified contracts.
        body = COMMENT_RE.sub("", body).replace("BUDDY1_COMMAND_LENGTH_BITS", "2")
        if name == "buddy4_t":
            # Conditional-compilation lines are not members (IMU-only odometry tracker).
            body = re.sub(r"^[ \t]*#.*$", "", body, flags=re.M)
        for statement in body.split(";"):
            statement = " ".join(statement.split())
            if not statement:
                continue
            match = re.fullmatch(r"(.+?)\s+(\w+(?:\s*\[\s*\d+\s*\])?(?:\s*,\s*\w+)*)"
                                 r"(?:\s*:\s*(\d+))?", statement)
            if not match:
                raise ValueError(f"Cannot inventory {name}: {statement!r}")
            ctype, declarations, width = match.groups()
            for declaration in declarations.split(","):
                item = re.fullmatch(r"\s*(\w+)(?:\s*\[\s*(\d+)\s*\])?\s*", declaration)
                member, array = item.groups()
                bits, count = int(width) if width else None, int(array) if array else None
                rows.append(dict(record=name, header=header, member=member, c_type=ctype,
                                 bitfield_bits=bits, array_elements=count,
                                 contract=contract(name, member, ctype, bits, count, "")))
    return rows


def wire_inventory(root: Path) -> list[dict]:
    rows, offset = [], 0
    for name, count in re.findall(r"ROBOT_FIELD\((\w+),\s*(\d+)\)",
                                 (root / "app_program/robot_wire_fields.def").read_text()):
        bits = int(count)
        rows.append(dict(field=name, bit_offset=offset, bits=bits))
        offset += bits
    if offset != 1075:
        raise ValueError(f"Full wire schema changed: expected 1075 bits, got {offset}; update evidence")
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler")
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    app = root / "app_program"
    out = (args.output_dir or root / "validation").resolve()
    out.mkdir(parents=True, exist_ok=True)
    compiler = compiler_path(args.compiler)
    version = subprocess.check_output([compiler, "--version"], text=True).splitlines()[0]
    flags = ["-std=gnu11", "-mcpu=cortex-m0plus", "-mthumb", "-mfloat-abi=soft",
             "-ffreestanding", "-D_PICO_RP2040_", "-DCNF_SMP=1", "-DBUDDY1=1"]
    includes = [root / "include", root / "config", root / "kernel/knlinc"]
    # Private records, including task-lifetime locals, are copied verbatim.
    private = "\n".join(private_sources(app).values()) + "\n"
    extra_names = list(PRIVATE_RECORDS)
    all_names = list(RECORDS) + extra_names
    probe = "#include <stdatomic.h>\n" + "".join(
        f'#include "{h}"\n' for h in sorted(set(RECORDS.values()))) + private
    for name in all_names:
        probe += f"unsigned char audit_size_{name}[sizeof({name})];\n"
        probe += f"unsigned char audit_align_{name}[_Alignof({name})];\n"
    for name, ctype in (("atomic_uchar", "atomic_uchar"), ("atomic_ushort", "atomic_ushort"),
                        ("atomic_uint", "atomic_uint")):
        probe += f"unsigned char audit_size_{name}[sizeof({ctype})];\n"
    measurements = {}
    # Keep all writes within the output workspace. A Windows indexer can briefly
    # hold new header handles after compilation; ignore only cleanup races.
    with tempfile.TemporaryDirectory(prefix="representation_", dir=out,
                                     ignore_cleanup_errors=True) as tmp_name:
        tmp = Path(tmp_name)
        for profile in ("current", "scalar_reference"):
            headers = tmp / profile
            headers.mkdir()
            for path in app.glob("*.h"):
                text = path.read_text()
                if profile == "scalar_reference":
                    text = BIT_RE.sub("", text)
                (headers / path.name).write_text(text)
            source = tmp / f"{profile}.c"
            source.write_text(probe if profile == "current" else BIT_RE.sub("", probe))
            assembly = out / f"representation_{profile}_arm.s"
            command = [compiler, *flags, "-I" + str(headers), *["-I" + str(p) for p in includes],
                       "-S", str(source), "-o", str(assembly)]
            result = subprocess.run(command, text=True, capture_output=True)
            if result.returncode:
                raise RuntimeError(result.stderr)
            values = re.findall(r"\.size\s+audit_(size|align)_(\w+),\s*(\d+)", assembly.read_text())
            measurements[profile] = {(kind, name): int(value) for kind, name, value in values}
    sizes = []
    for name in all_names:
        current = measurements["current"][("size", name)]
        scalar = measurements["scalar_reference"][("size", name)]
        sizes.append(dict(record=name, header=RECORDS[name] if name in RECORDS else PRIVATE_RECORDS[name][0],
                          scalar_reference_bytes=scalar, current_bytes=current,
                          saved_bytes=scalar - current,
                          saving_percent=round((scalar - current) * 100 / scalar, 2),
                          current_alignment=measurements["current"][("align", name)]))
    arrays = [dict(record="ObstacleScanArray", reference="uint16_t[13]", current="uint8_t[15]",
                   scalar_reference_bytes=26, current_bytes=15, meaningful_bits=117, padding_bits=3),
              dict(record="BarcodeWidthArray", reference="uint32_t[9]", current="uint8_t[21]",
                   scalar_reference_bytes=36, current_bytes=21, meaningful_bits=162, padding_bits=6),
              dict(record="BarcodeActionTable", reference="uint8_t[39]", current="uint8_t[15]",
                   scalar_reference_bytes=39, current_bytes=15, meaningful_bits=117, padding_bits=3)]
    arrays.append(dict(record="DiagnosticPacketQueue", reference="uint8_t[32][48]", current="uint8_t[32][48]",
                       scalar_reference_bytes=1536,current_bytes=1536,meaningful_bits=12288,padding_bits=0))
    fields = inventory(app)
    wire = wire_inventory(root)
    golden = bytes.fromhex((root / "tests/full_protocol_golden.hex").read_text())
    word = int.from_bytes(golden, "little")
    raw_values = {f["field"]: (word >> f["bit_offset"]) & ((1 << f["bits"]) - 1)
                  for f in wire}
    json_reference = json.dumps(raw_values, separators=(",", ":")).encode()
    artifacts = {"method": "Cortex-M0+ compiler .size symbols of sizeof(type), no execution needed",
                 "source_hash_encoding": "crlf_to_lf",
                 "compiler": version, "compiler_executable": compiler, "compiler_flags": flags,
                 "reference_transform": "Only remove : N bitfield widths from copied application headers; "
                    "preserve scalar base types/member order/nested records/arrays/strings; not historical firmware",
                 "reference_limitations": "Per-record sizes cannot be summed: aggregates contain other listed "
                    "records. Framework/SDK/stacks and object instance counts excluded. Packed arrays are unchanged "
                    "by the scalar-header transform and compared separately against addressable scalar arrays.",
                 "header_sha256": {str(p.relative_to(root)).replace('\\', '/'): sha(p)
                                   for p in sorted(app.glob("*.h"))},
                 "private_source_sha256": {"app_program/" + f: sha(app / f)
                                           for f in sorted({v[0] for v in PRIVATE_RECORDS.values()})},
                 "sizes": sizes, "explicit_arrays": arrays,
                 "atomic_container_bytes": {name: measurements["current"][("size", name)]
                                            for name in ("atomic_uchar", "atomic_ushort", "atomic_uint")},
                 "fields": fields, "full_wire_fields": wire,
                 "full_wire_bits": 1075, "full_wire_bytes": 135, "full_wire_padding_bits": 5, "heartbeat_bits": 84,
                 "heartbeat_bytes": 11, "heartbeat_padding_bits": 4,
                 "commands": {"status_bits": 3, "status_bytes": 1, "status_padding_bits": 5,
                              "scan_bits": 3, "scan_bytes": 1, "scan_padding_bits": 5,
                              "rate_bits": 16, "rate_bytes": 2,
                              "map_bits": 11, "map_bytes": 2, "map_padding_bits": 5,
                              "imu_calibration_bits":4,"imu_calibration_bytes":1,"imu_calibration_padding_bits":4,
                              "auto_scan_bits":12,"auto_scan_bytes":2,"auto_scan_padding_bits":4}}
    artifacts["same_field_message_comparison"] = {
        "fixture": "tests/full_protocol_golden.hex", "binary_bytes": len(golden),
        "compact_json_bytes": len(json_reference),
        "binary_reduction_percent": round((1 - len(golden) / len(json_reference)) * 100, 2),
        "reference": "JSON object of identical ordered raw field/value pairs, separators=(',',':'); "
                     "not a historical capture; MQTT topic/TCP/IP/link headers excluded"}
    # Keep existing whole-firmware evidence separate and explicit about what it measures.
    manifest = root / "validation/firmware_manifest.json"
    if manifest.exists():
        fw = json.loads(manifest.read_text())
        artifacts["linked_firmware_snapshot"] = {k: fw[k] for k in (
            "verified_utc", "elf_sha256", "static_main_ram_bytes", "main_ram_bytes",
            "remaining_main_ram_for_kernel_allocations_bytes", "separate_core1_stack_sram_bytes",
            "flash_image_bytes", "reserved_config_bytes", "limitation") if k in fw}
        artifacts["linked_firmware_snapshot"]["note"] = (
            "Separate current-image measurement only; no equivalent whole-firmware "
            "scalar-reference build is claimed. Rerun after final link.")
    debug_spec = importlib.util.spec_from_file_location("audit_debug_protocol", root / "debug_protocol.py")
    debug = importlib.util.module_from_spec(debug_spec)
    debug_spec.loader.exec_module(debug)
    diagnostic_fields = []
    for kind, (subsystem, event, schema) in debug.SCHEMAS.items():
        offset = 0
        for scope, descriptors in (("header",debug.HEADER),("payload",schema)):
            for name,bits,minimum,maximum in descriptors:
                diagnostic_fields.append(dict(kind=kind,subsystem=subsystem,event=event,scope=scope,
                    field=name,offset_bits=offset,bits=bits,minimum=minimum,maximum=maximum))
                offset += bits
    arrays[-1]["meaningful_bits"] = max(debug.WIRE_BITS.values()) * 32
    arrays[-1]["padding_bits"] = 1536 * 8 - arrays[-1]["meaningful_bits"]
    artifacts["diagnostic_wire_fields"] = diagnostic_fields
    artifacts["diagnostic_wire_sizes"] = {str(kind):dict(meaningful_bits=debug.WIRE_BITS[kind],
        bytes=debug.WIRE_BYTES[kind],padding_bits=debug.WIRE_BYTES[kind]*8-debug.WIRE_BITS[kind]) for kind in debug.SCHEMAS}
    artifacts["diagnostic_queue"] = dict(capacity=32,max_frame_bytes=48,packet_storage_bytes=1536,
        note="Fixed worst-case buffers; actual wire frames are17..48bytes; framework mutex/atomic containers and metadata separate")
    (out / "representation.json").write_text(json.dumps(artifacts, indent=2) + "\n")
    for filename, rows in (("representation.csv", sizes), ("representation_fields.csv", fields),
                           ("representation_wire_fields.csv", artifacts["full_wire_fields"]),
                           ("diagnostic_wire_fields.csv", diagnostic_fields)):
        with (out / filename).open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    print(f"Measured {len(sizes)} ARM records, inventoried {len(fields)} members, "
          f"wire {artifacts['full_wire_bits']} bits / {artifacts['full_wire_bytes']} bytes")
    for row in sizes:
        print(f"{row['record']:24} {row['scalar_reference_bytes']:4} -> "
              f"{row['current_bytes']:4} bytes ({row['saved_bytes']:+d} saved)")


if __name__ == "__main__":
    main()
