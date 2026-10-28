"""Render labelled synthetic GUI previews without network, USB or robot access."""
import json
import os
import time
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import patch

from PySide6.QtWidgets import QApplication
from dashboard import Dashboard, configure_font
from test_dashboard_layout import put_synthetic_data
from sensor_workflows import CalibrationDialog


def main():
    app = QApplication.instance() or QApplication([])
    configure_font(app)
    with patch("dashboard.list_ports.comports", return_value=[]):
        window = Dashboard()
    put_synthetic_data(window)
    window.state.data.update(feature_revision=1, auto_scan_enabled=1, auto_scan_period_ms=2000,
        auto_scan_state=1, scan_duration_ms=4900, scan_elapsed_ms=0, scan_progress=18,
        servo_pwm_status=1, servo_pulse_us=1444, wifi_connected=1, mqtt_connected=1,
        wifi_phase=3, ip_addr=0xc0a81249, imu_calibration_status=3, imu_calibration_progress=200,
        imu_calibration_sequence=1, imu_calibration_reason=0, imu_calibration_retained=0,
        imu_calibration_bias_x=5, imu_calibration_bias_y=-8, imu_calibration_bias_z=2,
        manual_result_valid=0)
    window.tick()
    window.timer.stop()
    window.source.setText("SYNTHETIC PREVIEW · NO PHYSICAL ROBOT")
    window.debug_logs.clear()
    for subsystem, event, fields in (
        ("network", "synthetic_broker_link", {"connected":True, "heartbeat":"online"}),
        ("motor", "synthetic_feedback", {"target_cm_s":0, "measured_cm_s":0, "pwm":0}),
        ("ir", "synthetic_line_state", {"left":"white", "right":"white"}),
        ("imu", "synthetic_orientation", {"valid":True, "calibrated":True, "age_ms":5}),
        ("sonar", "synthetic_width_estimate", {"estimate_cm":38, "observed_span_cm":29,
                                               "physical_width_calibrated":False}),
        ("navigation", "synthetic_disarmed", {"motors_stopped":True})):
        window.debug_logs.add(subsystem, "INFO", event, fields, source="simulator",
                              session_id=1234, robot_uptime_ms=2000)
    window.debug_panel.refresh(time.monotonic() + 1)
    window.setWindowTitle("SYNTHETIC dashboard preview · no robot connection")
    folder = Path(__file__).resolve().parent
    sizes = ((1024, 768), (1366, 768))
    records = []
    for width, height in sizes:
        window.resize(width, height)
        for index, name in ((0, "overview"), (1, "ultrasonic"), (2, "imu"), (3, "logs"), (4, "connection")):
            window.main_tabs.setCurrentIndex(index)
            window.show()
            for _ in range(3):
                app.processEvents()
            target = folder / f"dashboard-{name}-{width}-preview.png"
            if not window.grab().save(str(target), "PNG"):
                raise RuntimeError("Could not save synthetic preview")
            records.append(dict(page=name, logical_size=[width, height], file=target.name,
                                actual_size=[window.width(), window.height()]))
    calibration = CalibrationDialog(window)
    calibration.layout().itemAt(0).widget().setText("SYNTHETIC CALIBRATION PREVIEW · no physical robot or calibration performed")
    calibration.show()
    for _ in range(3):
        app.processEvents()
    target = folder / "dashboard-calibration-preview.png"
    if not calibration.grab().save(str(target), "PNG"):
        raise RuntimeError("Could not save synthetic calibration preview")
    records.append(dict(page="calibration", logical_size=[calibration.width(), calibration.height()],
                        file=target.name, actual_size=[calibration.width(),calibration.height()]))
    for index,name in ((1,"sonar"),(2,"wheels"),(3,"ir")):
        calibration.tabs.setCurrentIndex(index)
        for _ in range(3): app.processEvents()
        target=folder/f"dashboard-calibration-{name}-preview.png"
        if not calibration.grab().save(str(target),"PNG"):
            raise RuntimeError("Could not save calibration workflow preview")
        records.append(dict(page="calibration-"+name,logical_size=[calibration.width(),calibration.height()],
                            file=target.name,actual_size=[calibration.width(),calibration.height()]))
    calibration.close()
    report = dict(executed_utc=datetime.now(timezone.utc).isoformat(),
                  scope="Synthetic offscreen Qt only; no real MQTT, USB, credentials, servo or motors",
                  previews=records)
    (folder.parent / "validation/gui-layout-preview.json").write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8")
    window.state.connected = False
    window.close()
    print(json.dumps(report))


if __name__ == "__main__":
    main()
