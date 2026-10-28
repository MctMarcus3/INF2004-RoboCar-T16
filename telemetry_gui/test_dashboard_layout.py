"""Offscreen layout and width presentation checks; no robot, USB or MQTT I/O."""
import math
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import time
import unittest
from unittest.mock import patch

from PySide6.QtCore import QRect, Qt
from PySide6.QtWidgets import QApplication, QGroupBox, QLabel, QPushButton, QScrollArea

from common import wire
from dashboard import Dashboard, configure_font
from test_telemetry import sample_data


def put_synthetic_data(window, *, wide=False):
    """Update a desktop-only fixture; it has no client and cannot publish."""
    now = time.monotonic()
    ranges = ([40] * 13 if wide else [round(40 / math.sin(math.radians(30 + 10 * index)))
              if 4 <= index <= 8 else 120 for index in range(13)])
    data = sample_data(source="simulator", running=0, nav_state=0, action="STOP",
        scan_status=4, scan_valid_rays=13, diagnostic_scan=0, scan_phase=0,
        scan_distances_cm=ranges, profile_ready=1, apparent_width_available=not wide,
        motor_stopped=1, motion_busy=0, distance=40, uptime_ms=2000,
        left_speed=0, right_speed=0, maximum_height_mm=0, current_height_mm=0)
    window.state.connection_changed(True, now)
    window.state.receive("heartbeat", dict(session_id=1234, sequence=1, status="online"), now)
    window.state.receive("telemetry", wire.decode_telemetry(wire.encode_telemetry(data)), now)
    window.tick()
    window.timer.stop()
    window.source.setText("SYNTHETIC PREVIEW · NO PHYSICAL ROBOT")
    return data


class DashboardLayoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        configure_font(cls.app)

    def setUp(self):
        with patch("dashboard.list_ports.comports", return_value=[]):
            self.window = Dashboard()
        self.window.timer.stop()

    def tearDown(self):
        self.window.state.connected = False
        self.window.close()

    def settle(self):
        for _ in range(3):
            self.app.processEvents()

    def test_pages_and_controls_fit_common_laptop_sizes_without_overlap(self):
        put_synthetic_data(self.window)
        self.window._manual_error = ("Permission lost; inspect fresh sensor data before enabling again. " * 6)
        self.window.manual_tick(time.monotonic())
        sizes = ((800, 600), (1024, 768), (1366, 768), (1920, 1080))
        for width, height in sizes:
            self.window.resize(width, height)
            self.window.show()
            for page in range(self.window.main_tabs.count()):
                with self.subTest(size=(width, height), page=page):
                    self.window.main_tabs.setCurrentIndex(page)
                    self.settle()
                    self.assertEqual((self.window.width(), self.window.height()), (width, height))
                    panel = self.window.manual_panel
                    self.assertTrue(panel.isVisible())
                    self.assertTrue(self.window.centralWidget().rect().contains(panel.geometry()))
                    buttons = [self.window.manual_start, self.window.manual_stop_button,
                               *self.window.manual_buttons.values()]
                    rectangles = [QRect(button.mapTo(panel, button.rect().topLeft()), button.size())
                                  for button in buttons]
                    for index, rect in enumerate(rectangles):
                        self.assertTrue(panel.rect().contains(rect))
                        for other in rectangles[index + 1:]:
                            self.assertFalse(rect.intersects(other))
                    current = self.window.main_tabs.currentWidget()
                    self.assertGreater(current.height(), 100)
                    for scroll in [current, *current.findChildren(QScrollArea)]:
                        if not isinstance(scroll, QScrollArea) or not scroll.isVisible():
                            continue
                        self.assertEqual(scroll.horizontalScrollBar().maximum(), 0,
                                         "A page should fit horizontally; extra details scroll vertically")
                    for card in current.findChildren(QGroupBox):
                        if not card.isVisible():
                            continue
                        grid = card.layout()
                        children = [grid.itemAt(index).widget() for index in range(grid.count())]
                        labels = [item for item in children if isinstance(item, QLabel)]
                        for index, label in enumerate(labels):
                            self.assertTrue(card.rect().contains(label.geometry()))
                            for other in labels[index + 1:]:
                                self.assertFalse(label.geometry().intersects(other.geometry()))

    def test_width_summary_separates_estimate_observation_and_physical_measurement(self):
        put_synthetic_data(self.window)
        self.assertIn("uncalibrated", self.window.values["estimated_object_width"].text())
        self.assertIn("sampled echoes", self.window.values["sampled_acoustic_span"].text())
        self.assertIn("calibration required", self.window.values["physical_object_width"].text())
        self.assertIn("Estimated object width", self.window.width_summary.text())
        self.assertFalse(self.window.state.data["width_valid"])

    def test_unbounded_object_has_reason_and_keeps_observed_span_separate(self):
        put_synthetic_data(self.window, wide=True)
        self.assertEqual(self.window.values["estimated_object_width"].text(), "Unresolved")
        self.assertIn("scan limit", self.window.width_summary.text())
        self.assertIn("sampled echoes", self.window.values["sampled_acoustic_span"].text())
        self.assertIn("rotate", self.window.scan_plot.details.text())

    def test_no_hardware_confirmation_controls_or_serial_confirmation_method(self):
        self.assertFalse(hasattr(self.window, "hardware_check"))
        self.assertFalse(hasattr(self.window, "hardware_button"))
        self.assertFalse(hasattr(self.window, "confirm_hardware_usb"))
        self.assertFalse(any("Confirm ultrasonic" in button.text()
                             for button in self.window.findChildren(QPushButton)))

    def test_sensor_ages_advance_between_mqtt_snapshots_without_mutating_received_data(self):
        put_synthetic_data(self.window)
        received = self.window.state.received_at
        original = dict(self.window.state.data)
        with patch("dashboard.time.monotonic", return_value=received + .2):
            self.window.tick()
        self.assertEqual(self.window.values["pitch_deg"].text(), "-12.34°")
        self.assertIn("Historical display only", self.window.values["pitch_deg"].toolTip())
        self.assertIn("RECEIVING", self.window.values["imu_readout_status"].text())
        self.assertGreaterEqual(int(self.window.values["imu_age_ms"].text().split()[0]), 204)
        self.assertFalse(self.window.imu_readouts.reading("pitch_deg", received+.2, True).current)
        self.assertEqual(self.window.values["left_speed"].text(), "0.0 cm/s")
        self.assertIn(self.window.values["line_left"].text(), ("LINE", "WHITE"))
        self.assertIn("Historical display only", self.window.values["left_speed"].toolTip())
        self.assertFalse(self.window.sensor_readouts.reading("line_left",received+.2,True).current)
        self.assertEqual(self.window.state.data, original)
        with patch("dashboard.time.monotonic", return_value=received + .4):
            self.window.tick()
        self.assertEqual(self.window.values["distance"].text(), "40 cm")
        self.assertIn("Historical display only", self.window.values["distance"].toolTip())
        self.assertGreaterEqual(int(self.window.values["range_age_ms"].text().split()[0]), 409)

    def test_invalid_imu_packet_keeps_number_and_marks_status_separately(self):
        put_synthetic_data(self.window)
        previous = self.window.values["pitch_deg"].text()
        data = dict(self.window.state.data, sequence=43, imu_flags=4, pitch_deg=0)
        self.window.state.receive("telemetry", data, time.monotonic())
        self.window.tick()
        self.assertEqual(self.window.values["pitch_deg"].text(), previous)
        self.assertIn("INVALID", self.window.values["imu_readout_status"].text())
        self.assertEqual(self.window.state.data["imu_flags"], 4)

    def test_1300ms_gap_holds_values_but_cannot_enable_manual_controls_or_scan(self):
        put_synthetic_data(self.window)
        self.window.state.data.update(source="pico",manual_test_enabled=1,nav_state=9)
        received=self.window.state.received_at
        with patch("dashboard.time.monotonic",return_value=received+1.3):
            self.window.tick()
        self.assertEqual(self.window.values["distance"].text(),"40 cm")
        self.assertEqual(self.window.values["left_speed"].text(),"0.0 cm/s")
        self.assertIn("DELAYED",self.window.values["motion_readout_status"].text())
        self.assertIn("DELAYED",self.window.values["range_readout_status"].text())
        self.assertFalse(self.window.manual_start.isEnabled())
        self.assertFalse(self.window.scan_button.isEnabled())

    def test_width_never_formats_a_missing_model_estimate_as_a_number(self):
        from dataclasses import replace
        from sonar_profile import analyze_profile
        analysis = replace(analyze_profile([120,120,120,120,43,41,40,41,43,120,120,120,120]),
                           estimated_width_cm=None)
        self.window.scan_plot.analysis = analysis
        with patch.object(self.window.scan_plot, "set_profile"):
            self.window.tick()
        self.assertEqual(self.window.values["estimated_object_width"].text(), "Unresolved")
        self.assertNotIn("flat-face / edge-angle estimate", self.window.width_summary.text())


if __name__ == "__main__":
    unittest.main()
