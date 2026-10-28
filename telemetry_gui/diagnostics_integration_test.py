"""Real isolated-loopback broker + Qt + actual C diagnostic vectors.

All robot data is synthetic. The Pico source bit only exercises GUI gating.
No LAN broker, USB port, real robot topic or actuator is accessed.
"""
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from pathlib import Path
import shutil
import socket
import subprocess
import tempfile
import time
from unittest.mock import patch

from PySide6.QtWidgets import QApplication
from common import Settings, new_client, wire, debug_wire
from dashboard import Dashboard, configure_font
from sensor_logging import MAX_RECORDS, MAX_EXPORT_BYTES, SUBSYSTEMS
from test_telemetry import sample_data

ROOT = Path(__file__).resolve().parents[1]
GUI = Path(__file__).resolve().parent
SESSION = 0x12345678


def main():
    executable = ROOT / "tests" / ("test_robot_diagnostics.exe" if os.name == "nt" else "test_robot_diagnostics")
    if not executable.is_file():
        raise RuntimeError("Build the native diagnostics tests first with tools/test_full_system.ps1")
    vectors_run = subprocess.run([str(executable), "--vectors"], cwd=ROOT, check=True,
                                 capture_output=True, text=True, timeout=15)
    vectors = [bytes.fromhex(line.strip()) for line in vectors_run.stdout.splitlines() if line.strip()]
    decoded = [debug_wire.decode_diagnostic(packet) for packet in vectors]
    by_kind = {packet["kind"]: packet for packet in decoded}
    assert {1, 2, 3, 4, 5, 8, 10, 11, 12} <= set(by_kind), "Rebuild the current C diagnostics vectors"
    assert all(packet["session_id"] == SESSION and packet["uptime_ms"] == 1000 for packet in decoded)
    next_debug_sequence = [max(packet["sequence"] for packet in decoded) + 1]
    broker_executable = shutil.which("mosquitto") or r"C:\Program Files\mosquitto\mosquitto.exe"
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    results = []
    with tempfile.TemporaryDirectory(prefix="diagnostics-integration-", dir=GUI) as folder:
        temporary = Path(folder)
        config = temporary / "mosquitto.conf"
        config.write_text(f"listener {port} 127.0.0.1\nallow_anonymous true\npersistence false\n", encoding="utf-8")
        process = subprocess.Popen([broker_executable, "-c", str(config)], stdout=subprocess.DEVNULL,
                                   stderr=subprocess.DEVNULL,
                                   creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)
        app = QApplication.instance() or QApplication([])
        configure_font(app)
        window = Dashboard()
        settings = Settings(host="127.0.0.1", port=port,
                            telemetry_topic="isolated/debug/telemetry",
                            heartbeat_topic="isolated/debug/heartbeat",
                            command_topic="isolated/debug/command")
        fixture = new_client(settings, "synthetic-diagnostics-fixture")
        full_enabled, heartbeat_enabled = [True], [True]
        next_full, next_heartbeat, started = [0.0], [0.0], time.monotonic()
        full_sequence, heartbeat_sequence = [0], [0]
        ranges = [160, 160] + [round(40 / math.sin(math.radians(angle)))
                               for angle in range(50, 131, 10)] + [160, 160]

        def uptime():
            return (1000 + int((time.monotonic() - started) * 1000)) & 0xffffffff

        def pump():
            now = time.monotonic()
            if fixture.is_connected():
                if full_enabled[0] and now >= next_full[0]:
                    data = sample_data(source="pico", manual_test_enabled=1, session_id=SESSION,
                        sequence=full_sequence[0], uptime_ms=uptime(), running=0, nav_state=9,
                        action="STOP", safety_stop=0, motor_stopped=1, motion_busy=0,
                        left_speed=0, right_speed=0, left_target=0, right_target=0,
                        pitch_deg=0.3, roll_deg=-0.5, heading_deg=123.45,
                        height_valid=1, height_source=1, profile_valid=0, profile_ready=1,
                        width_valid=0, diagnostic_scan=0, scan_status=4, scan_phase=0,
                        scan_valid_rays=13, profile_sequence=17, profile_age_ms=100,
                        scan_distances_cm=ranges, apparent_width_available=0,
                        apparent_width_cm=0, closest_distance_cm=40, distance=40,
                        left_clearance_cm=100, right_clearance_cm=100, start_blockers=0)
                    frame = wire.encode_telemetry(data)
                    assert len(frame) == wire.FULL_BYTES
                    fixture.publish(settings.telemetry_topic, frame, retain=False)
                    full_sequence[0] = (full_sequence[0] + 1) & 65535
                    next_full[0] = now + 0.1
                if heartbeat_enabled[0] and now >= next_heartbeat[0]:
                    fixture.publish(settings.heartbeat_topic,
                        wire.encode_heartbeat(SESSION, heartbeat_sequence[0], uptime()), retain=False)
                    heartbeat_sequence[0] = (heartbeat_sequence[0] + 1) & 65535
                    next_heartbeat[0] = now + 0.1
            app.processEvents()
            time.sleep(0.01)

        def until(predicate, label, seconds=5):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                pump()
                if predicate():
                    return
            raise AssertionError("Timed out: " + label)

        def pump_for(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                pump()

        def publish_debug(kind, fields, severity="DEBUG", *, session=SESSION, stamp=None, retained=False):
            packet = debug_wire.encode_diagnostic(kind, fields, session_id=session,
                sequence=next_debug_sequence[0], uptime_ms=uptime() if stamp is None else stamp,
                severity=severity, dropped=3)
            next_debug_sequence[0] = (next_debug_sequence[0] + 1) & 65535
            fixture.publish(settings.telemetry_topic, packet, retain=retained)
            return packet

        def records(event=None, source="pico_debug"):
            return [row for row in window.debug_logs.records if row["source"] == source
                    and (event is None or row["event"] == event)]

        def passed(label):
            results.append(label)
            print("PASS:", label, flush=True)

        export_evidence = []
        try:
            deadline = time.monotonic() + 4
            while True:
                if process.poll() is not None:
                    raise RuntimeError("Isolated Mosquitto exited before accepting connections")
                try:
                    with socket.create_connection(("127.0.0.1", port), timeout=0.1):
                        break
                except OSError:
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(0.03)
            fixture.connect(settings.host, port, 15)
            fixture.loop_start()
            window.start_connection(settings)
            window.show()
            with patch.object(window, "isActiveWindow", return_value=True):
                until(lambda: window.state.robot_status(time.monotonic()) == "ONLINE"
                      and window.state.data.get("session_id") == SESSION, "synthetic robot online")
                until(lambda: window.manual_start.isEnabled(), "local-permission manual START readiness")
                for packet in vectors:
                    fixture.publish(settings.telemetry_topic, packet, retain=False)
                until(lambda: len(records()) >= len(vectors), "actual C diagnostic vectors received")
                motor = records("wheel_feedback")[-1]["fields"]
                imu = records("orientation_health")[-1]["fields"]
                raw_imu = records("raw_sensor_axes")[-1]["fields"]
                assert motor["left_pwm_percent"] == -20 and motor["left_target_dcms"] == -123
                assert imu["pitch_cd"] == -1234 and imu["read_errors"] == 11
                assert raw_imu["ax_mg"] == -4096 and raw_imu["mz_mgauss"] == 2088
                passed("Actual C-produced diagnostic vectors cross Mosquitto and preserve signed PWM, IMU units and error counters")

                publish_debug(6, dict(angle_deg=90, phase=1, raw_cm=0, attempt=3), "WARNING")
                publish_debug(7, dict(angle_deg=90, phase=1, filtered_cm=37, valid_samples=3, attempts=4))
                publish_debug(9, dict(opcode=0, operation=1, outcome=0, command_sequence=42), "INFO")
                orientation = {name: imu[name] for name, _, _, _ in debug_wire.SCHEMAS[4][2]}
                orientation.update(flags=0, height_valid=0, age_ms=65535)
                publish_debug(4, orientation, "WARNING")
                until(lambda: bool(records("raw_echo")) and bool(records("filtered_ray"))
                      and {row["subsystem"] for row in records()} == set(SUBSYSTEMS), "all diagnostic subsystems")
                assert records("raw_echo")[-1]["fields"]["valid"] is False
                assert "rejection" in records("raw_echo")[-1]["fields"]
                assert records("filtered_ray")[-1]["fields"]["filtered_cm"] == 37
                passed("Every subsystem reaches GUI logs; missing raw echoes, filtered sonar and invalid IMU samples retain explicit validity")

                panel = window.debug_panel
                panel.subsystem.setCurrentText("imu")
                panel.severity.setCurrentText("WARN")
                until(lambda: "orientation_health" in panel.text.toPlainText()
                      and "wheel_feedback" not in panel.text.toPlainText(), "IMU warning filter")
                assert panel.selected() and all(row["subsystem"] == "imu" and row["severity"] in ("WARN", "ERROR")
                                                for row in panel.selected())
                assert "wheel_feedback" not in panel.text.toPlainText()
                passed("Subsystem and severity controls filter real received diagnostics")
                panel.subsystem.setCurrentIndex(0)
                panel.severity.setCurrentText("DEBUG")
                pump_for(0.3)
                panel.pause.setChecked(True)
                paused_text, count = panel.text.toPlainText(), len(records("raw_echo"))
                publish_debug(6, dict(angle_deg=110, phase=1, raw_cm=42, attempt=1))
                until(lambda: len(records("raw_echo")) > count, "collection while display paused")
                assert panel.text.toPlainText() == paused_text
                panel.pause.setChecked(False)
                until(lambda: '"angle_deg":110' in panel.text.toPlainText(), "resumed log display")
                passed("Pause freezes only the view; diagnostic collection continues and resume displays new samples")

                # Export through the actual background worker; no native file dialog is opened.
                for suffix, chosen in (("jsonl", "JSON Lines (*.jsonl)"), ("csv", "CSV (*.csv)")):
                    destination = temporary / ("received-debug." + suffix)
                    with patch("debug_log_panel.QFileDialog.getSaveFileName", return_value=(str(destination), chosen)):
                        panel.export_button.click()
                    until(lambda: destination.is_file() and panel.export_button.isEnabled(), "background " + suffix + " export")
                    if suffix == "jsonl":
                        rows = [json.loads(line) for line in destination.read_text(encoding="utf-8").splitlines()]
                    else:
                        with destination.open(encoding="utf-8", newline="") as stream:
                            rows = list(csv.DictReader(stream))
                        assert all(isinstance(json.loads(row["fields"]), dict) for row in rows)
                    assert rows and destination.stat().st_size <= MAX_EXPORT_BYTES
                    export_evidence.append(dict(format=suffix, records=len(rows), bytes=destination.stat().st_size))
                passed("Background JSONL and CSV exports contain parseable selected records within the file-size bound")

                rejected = window.debug_logs.diagnostic_rejected
                raw_fields = dict(angle_deg=90, phase=0, raw_cm=40, attempt=1)
                publish_debug(6, raw_fields, session=SESSION + 1)
                until(lambda: window.debug_logs.diagnostic_rejected > rejected, "wrong-boot rejection")
                rejected = window.debug_logs.diagnostic_rejected
                publish_debug(6, raw_fields, stamp=(uptime() - 11000) & 0xffffffff)
                until(lambda: window.debug_logs.diagnostic_rejected > rejected, "old diagnostic timestamp rejection")
                passed("Wrong-boot and stale diagnostic frames are rejected without replacing live full telemetry")

                # A retained publish to an existing subscription does not retain its
                # RETAIN flag; resubscribe so the broker sends an actual retained frame.
                full_enabled[0] = False
                window.client.unsubscribe(settings.telemetry_topic)
                pump_for(0.12)
                retained_packet = publish_debug(6, raw_fields, retained=True)
                pump_for(0.1)
                retained_seen = []
                receive_debug = window.debug_logs.ingest_diagnostic
                def observe_retained(packet, state, now=None, retained=False):
                    retained_seen.append(bool(retained))
                    return receive_debug(packet, state, now, retained)
                rejected = window.debug_logs.diagnostic_rejected
                with patch.object(window.debug_logs, "ingest_diagnostic", side_effect=observe_retained):
                    window.client.subscribe(settings.telemetry_topic)
                    until(lambda: window.debug_logs.diagnostic_rejected > rejected, "retained diagnostic rejection")
                assert True in retained_seen
                fixture.publish(settings.telemetry_topic, b"", retain=True)  # remove only our isolated retained test record
                full_enabled[0] = True
                until(lambda: window.state.received_at is not None and time.monotonic() - window.state.received_at < 0.2,
                      "live snapshot after retained test")
                passed("An actual broker-retained diagnostic is rejected after resubscription")

                until(lambda: window.scan_plot.analysis.width_available, "finite-face advisory width")
                span = window.scan_plot.analysis.acoustic_span_cm
                assert 64 <= span <= 70
                plot = window.scan_plot
                plot.scale_combo.setCurrentIndex(plot.scale_combo.findData(50))
                assert plot.view_range_cm() == 50
                plot.scale_combo.setCurrentIndex(plot.scale_combo.findData(100))
                assert plot.view_range_cm() == 100
                assert "uncalibrated" in plot.summary.text().lower()
                assert plot.analysis.estimated_width_cm is not None
                assert "uncalibrated" in window.values["estimated_object_width"].text()
                assert "sampled echoes" in window.values["sampled_acoustic_span"].text()
                assert "calibration required" in window.values["physical_object_width"].text()
                assert not window.state.data["width_valid"] and not window.manual.active
                window.setup_toggle.setChecked(False)
                window.main_tabs.setCurrentIndex(1)
                window.resize(1800, 1200)
                window.workspace_split.setSizes([720, 290])
                window.timer.stop()
                window.source.setText("SYNTHETIC SENSOR / DEBUG TEST — no physical robot")
                window.setWindowTitle("SYNTHETIC diagnostics integration — no physical robot")
                app.processEvents()
                preview = GUI / "debug-dashboard-preview.png"
                assert window.grab().save(str(preview), "PNG")
                window.timer.start(100)
                passed("Native GUI renders a synthetic finite-face span near67cm with zoom, manual strip and sensor logs; physical-width validity remains false")

                full_enabled[0] = heartbeat_enabled[0] = False
                pump_for(0.2)  # drain preceding full/HB frames before the baseline
                baseline = (window.state.sequence, window.state.received_at, window.state.heartbeat_at)
                deadline, next_debug = time.monotonic() + 3.3, 0.0
                while time.monotonic() < deadline:
                    if time.monotonic() >= next_debug:
                        publish_debug(6, raw_fields)
                        next_debug = time.monotonic() + 0.1
                    pump()
                assert (window.state.sequence, window.state.received_at, window.state.heartbeat_at) == baseline
                assert window.state.robot_status(time.monotonic()) == "OFFLINE"
                assert not window.manual_start.isEnabled() and not window.manual.active
                assert all(not button.isEnabled() for button in window.manual_buttons.values())
                passed("Continuing fresh diagnostics cannot refresh full-frame sequence, measurement age or heartbeat; robot goes offline and manual controls stay disabled")

                for index in range(MAX_RECORDS + 50):
                    window.debug_logs.add("system", "DEBUG", "synthetic_buffer_bound", {"sample":index})
                assert len(window.debug_logs.records) == MAX_RECORDS and window.debug_logs.evicted >= 50
                assert max(len(json.dumps(row, ensure_ascii=True, allow_nan=False).encode("utf-8"))
                           for row in window.debug_logs.records) <= 2048
                passed("GUI log storage remains bounded at2000 records with per-record size limits and oldest-record eviction")

            report = dict(executed_utc=datetime.now(timezone.utc).isoformat(),
                scope="Synthetic PC fixture + actual C-encoder vectors + isolated127.0.0.1 Mosquitto + offscreen Qt; no physical robot, LAN broker, USB or actuator",
                all_passed=True, telemetry_bytes=wire.FULL_BYTES, wire_version=wire.WIRE_VERSION,
                c_vector_count=len(vectors), c_vector_kinds=sorted(by_kind),
                c_vector_executable_sha256=hashlib.sha256(executable.read_bytes()).hexdigest(),
                exports=export_evidence, synthetic_acoustic_span_cm=round(span, 3),
                preview=preview.relative_to(ROOT).as_posix(), results=results)
            destination = ROOT / "validation/diagnostics-gui-integration.json"
            destination.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
            print(f"{len(results)} diagnostics GUI/broker checks passed.", flush=True)
        finally:
            window.close()
            fixture.disconnect()
            fixture.loop_stop()
            process.terminate()
            process.wait(timeout=5)


if __name__ == "__main__":
    main()
