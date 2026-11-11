"""Run already-built native tests and capture reproducible, bounded evidence.

Build first with tests/Makefile. This runner never connects to/programs a robot.
"""
import datetime
import json
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
TESTS = ROOT / "tests"
NATIVE = """test_control_cadence test_oled_preemption test_lsm303_driver test_robot_diagnostics test_diagnostic_scan test_mqtt_manual test_manual_assessment test_sonar_gate test_navigation_integration test_barcode_capture test_terrain_height
test_config_record test_runtime_profile test_full_protocol test_buddy1_bridge
test_buddy1_network test_buddy1_network_manual test_offline_test test_wifi_retry test_encoder test_fixed_math
test_imu_numeric test_robot_protocol test_motion_feedback test_speed_loop
test_mqtt_receive test_pid test_robot_state test_imu_monitor test_buddy4_codec
test_robot_shared test_mqtt_publish test_buddy4_runtime buddy4_layout_report""".split()
NATIVE += ["test_imu_recalibration", "test_manual_actuation", "test_servo_output", "test_scan_scheduler"]
NATIVE += ["test_servo_wide", "test_servo_restricted", "test_diagnostic_scan_settled", "test_diagnostic_scan_bench"]
NATIVE += ["test_edge_focus"]
NATIVE += ["test_motor_output"]
NATIVE += ["test_line_follow_test"]
NATIVE += ["test_obstacle_profiling"]
NATIVE += ["test_width_sweep", "test_mission_bypass"]
NATIVE += ["test_scan_profile", "test_scan_profile_wide", "test_avoid_logic", "test_adaptive_bypass", "test_probe_perception"]
NATIVE += ["test_body_scan", "test_body_scan_wide", "test_body_scan_local", "test_body_scan_floor", "test_body_scan_wide_floor"]
PYTHON = ["test_debug_protocol.py", "test_full_protocol.py", "test_robot_protocol.py", "test_dashboard.py",
          "test_decode_imu.py", "../tools/check_minimum_bits.py"]
PYTHON += ["test_release.py"]
PYTHON += ["test_line_protocol.py"]
PYTHON += ["test_coarse_protocol.py"]
PYTHON += ["../tools/test_capture_heading_sonar.py"]


def main():
    results = []
    for name in NATIVE + PYTHON:
        command = ([sys.executable, name] if name in PYTHON else
                   [str(TESTS / (name + (".exe" if sys.platform == "win32" else "")))])
        started = time.monotonic()
        try:
            run = subprocess.run(command, cwd=TESTS, capture_output=True, text=True,
                                 timeout=90, encoding="utf-8", errors="replace",
                                 env=dict(os.environ, PYTHONIOENCODING="utf-8"))
            code, output = run.returncode, run.stdout + run.stderr
        except (OSError, subprocess.TimeoutExpired) as exc:
            code, output = -1, str(exc)
        result = dict(test=name, exit_code=code, elapsed_seconds=round(time.monotonic()-started, 3),
                      output=output[-16000:], passed=code == 0)
        results.append(result)
        print(f'{"PASS" if code == 0 else "FAIL"} {name}', flush=True)
        if code:
            print(output, flush=True)
    report = dict(utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                  native_programs=len(NATIVE), python_programs=len(PYTHON),
                  all_passed=all(item["passed"] for item in results), results=results,
                  scope="Host models/concurrency/codecs and desktop unit tests; no physical robot")
    destination = ROOT / "validation/host-tests.json"
    destination.parent.mkdir(exist_ok=True)
    destination.write_text(json.dumps(report, indent=2), encoding="utf-8")
    raise SystemExit(0 if report["all_passed"] else 1)


if __name__ == "__main__":
    main()
