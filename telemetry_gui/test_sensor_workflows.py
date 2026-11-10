"""Synthetic feature command, acknowledgement, calibration and safety UI tests."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import time
import unittest
from unittest.mock import MagicMock, patch

from PySide6.QtCore import QRect
from PySide6.QtWidgets import QApplication, QScrollArea
from common import wire
from dashboard import Dashboard, configure_font
from sensor_workflows import AutoScanPanel, CalibrationDialog, calibration_readiness
from sonar_profile import analyze_profile
from test_dashboard_layout import put_synthetic_data


def feature_data(window):
    put_synthetic_data(window)
    now = time.monotonic()
    window.state.data.update(source="pico", feature_revision=1, auto_scan_enabled=0,
        auto_scan_period_ms=2000, auto_scan_state=0, scan_duration_ms=4900,
        scan_elapsed_ms=0, scan_progress=18, servo_pwm_status=1, servo_pulse_us=1444,
        wifi_connected=1, mqtt_connected=1, wifi_phase=3, ip_addr=0xc0a81249,
        imu_calibration_status=0, imu_calibration_progress=0, imu_calibration_sequence=0,
        imu_calibration_retained=1, imu_calibration_bias_x=5, imu_calibration_bias_y=-8,
        imu_calibration_bias_z=2, imu_calibration_reason=0, manual_result_valid=0)
    window.state.received_at = now
    window.client = MagicMock()
    window.client.publish.return_value.rc = 0
    return now


class SensorWorkflowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        configure_font(cls.app)

    def setUp(self):
        with patch("dashboard.list_ports.comports", return_value=[]):
            self.window = Dashboard()
        self.window.timer.stop()
        self.now = feature_data(self.window)

    def tearDown(self):
        if self.window.calibration_dialog:
            self.window.calibration_dialog.close()
        self.window.manual.reset()
        self.window.client = None
        self.window.close()

    def test_defaults_and_receiving_settings_never_publish(self):
        panel = AutoScanPanel()
        self.assertFalse(panel.enabled.isChecked())
        self.assertEqual(panel.interval.value(), 2)
        self.window.tick()
        self.window.client.publish.assert_not_called()
        self.assertIn("minimum interval 2.0", self.window.auto_scan.status.text())
        self.assertIn("4.90", self.window.auto_scan.status.text())
        self.assertIn("limited by acquisition", self.window.auto_scan.status.text())

    def test_autonomous_readiness_does_not_recommend_manual_firmware(self):
        # Actual reported mask: assessment build + invalid forward range.
        data = dict(self.window.state.data, manual_test_enabled=0, running=0,
                    start_blockers=129)
        text = self.window.display_value("start_blockers", 129, data, True)
        self.assertIn("Autonomous start blocked", text)
        self.assertIn("forward range invalid or stale", text)
        self.assertNotIn("flash", text)
        self.assertNotIn("bench", text)
        # A local autonomous start does not depend on a broker or the previous
        # motion-fault latch. The encoder/IMU/clearance/freshness gates remain.
        ignored = (1 << 0) | (1 << 2) | (1 << 12)
        self.assertIn("ready", self.window.display_value("start_blockers", ignored, data, True))
        for bit in (1, 3, 4, 5, 6, 7, 8, 9, 10, 11, 13):
            self.assertIn("blocked", self.window.display_value(
                "start_blockers", ignored | (1 << bit), data, True))
        self.assertEqual(self.window.display_value("start_blockers", 129, data, False), "— unavailable")
        self.window.client.publish.assert_not_called()

    def test_readiness_keeps_manual_firmware_scope_and_running_state_explicit(self):
        data = dict(self.window.state.data, manual_test_enabled=1, running=0)
        self.assertIn("robocar_mqtt_bench.uf2", self.window.display_value(
            "start_blockers", 129, data, True))
        data.update(manual_test_enabled=0, running=1)
        self.assertEqual(self.window.display_value("start_blockers", 513, data, True),
                         "Autonomy active · GP21 stops")
        self.assertIn("forward range invalid or stale", self.window.display_value(
            "start_blockers", 641, data, True))

    def test_scan_setting_is_explicit_binary_and_acknowledged_only_by_new_same_boot_data(self):
        # Codec shape is asserted by root's independent C/Python round trips.
        with patch("dashboard.encode_command", return_value=b"\x0c\x01") as encode:
            self.window.apply_auto_scan(True, 2000)
        encode.assert_called_once_with("SET_AUTO_SCAN", {"enabled":True, "period_ms":2000})
        call = self.window.client.publish.call_args
        self.assertEqual(call.kwargs, dict(qos=0, retain=False))
        panel = self.window.auto_scan
        self.assertIsNotNone(panel._pending)
        panel.update_snapshot(self.window.state.data, True, self.now, self.now+.01)
        self.assertIsNotNone(panel._pending)
        self.window.state.data["auto_scan_enabled"] = 1
        panel.update_snapshot(self.window.state.data, True, self.now+.1, self.now+.1)
        self.assertIsNone(panel._pending)
        self.assertIn("acknowledged", panel.status.text())

    def test_line_profile_is_identified_without_fake_mqtt_controls(self):
        self.window.state.data.update(nav_state=12, manual_test_enabled=0, start_blockers=1,
                                      running=0, range_valid=0)
        self.window.tick()
        self.assertIn("NO OBSTACLE PROTECTION", self.window.source.text())
        self.assertIn("Line test ready", self.window.values["start_blockers"].text())
        self.assertFalse(self.window.manual_start.isEnabled())
        self.assertFalse(self.window.manual_stop_button.isEnabled())
        self.assertIn("GP21", self.window.manual_stop_button.text())
        self.assertNotIn("Hold a direction", self.window.manual_panel.hold_caption.text())
        self.assertIn("line-test", self.window.manual_status.toolTip())
        self.window.state.data.update(nav_state=14, start_blockers=4097)
        self.window.tick()
        self.assertIn("restart robot", self.window.values["start_blockers"].text())
        self.window.client.publish.assert_not_called()

    def test_mission_coarse_progress_and_five_readings_do_not_claim_width(self):
        self.window.state.data.update(nav_state=5, running=1, diagnostic_scan=0,
            profile_ready=0, scan_status=2, scan_progress=2, scan_valid_rays=2)
        self.window.tick()
        self.assertIn("2 / 5", self.window.values["scan_progress"].text())
        self.assertEqual(self.window.auto_scan.progress.maximum(), 5)
        self.assertIn("COARSE SCANNING", self.window.values["scan_status"].text())
        self.assertIn("no completed scan", self.window.values["scan_30_cm"].text())
        ranges = [0]*13
        for i,cm in zip((0,3,6,9,12),(100,80,24,70,110)): ranges[i]=cm
        self.window.state.data.update(nav_state=0, running=0, safety_stop=1,
            profile_ready=1, profile_valid=0, profile_age_ms=0, scan_status=3,
            scan_progress=5, scan_valid_rays=5, scan_distances_cm=ranges)
        self.window.tick()
        self.assertIn("5/5 valid", self.window.values["scan_status"].text())
        self.assertIn("5 / 5", self.window.values["scan_progress"].text())
        self.assertEqual(self.window.values["scan_90_cm"].text(), "24 cm")
        self.assertIn("COARSE SCAN COMPLETE", self.window.values["act"].text())
        self.assertEqual(len(self.window.scan_plot.analysis.points),5)
        self.assertEqual(self.window.scan_plot.analysis.invalid_indices,())
        self.assertFalse(self.window.scan_plot.analysis.width_available)
        self.assertIn("Five-point",self.window.scan_plot.analysis.reason)
        self.assertIn("5/5",self.window.scan_plot.status.text())
        self.window.client.publish.assert_not_called()

    def test_stopped_scan_shows_edge_retry_after_grid(self):
        self.window.state.data.update(diagnostic_scan=1, scan_status=2,
                                      scan_phase=3, scan_progress=13)
        self.window.tick()
        self.assertIn("RECHECKING EDGE READINGS", self.window.values["scan_phase"].text())
        self.assertIn("13 / 18", self.window.values["scan_progress"].text())

    def test_saturated_scan_age_is_labelled_historical(self):
        self.window.state.data.update(profile_ready=1, profile_age_ms=65535)
        self.window.tick()
        self.assertIn("65.5 s or older", self.window.values["profile_age_ms"].text())

    def test_historical_no_echo_search_interval_is_visible_without_width(self):
        self.window.state.data.update(feature_revision=3, profile_ready=1, profile_age_ms=65535,
            scan_status=4, scan_progress=18, servo_pwm_status=1,
            scan_distances_cm=[0,0,0,22,21,21,20,21,21,22,0,0,0], scan_no_return_mask=4097,
            fine_start_deg=125, fine_distances_cm=[23,0,0,0,0], fine_no_return_mask=30)
        self.window.tick()
        self.assertIn("Historical · 30–60° · Search interval", self.window.values["profile_right_edge"].text())
        self.assertIn("Historical · 125–130°", self.window.values["profile_left_edge"].text())
        self.assertIn("Unresolved", self.window.values["estimated_object_width"].text())

    def test_coarse_failed_echo_and_detailed_scan_restore_correct_counts(self):
        ranges=[0]*13
        for i in (0,6,9,12): ranges[i]=50
        self.window.state.data.update(nav_state=0,running=0,diagnostic_scan=0,
            profile_ready=1,profile_age_ms=0,scan_status=4,scan_progress=5,
            scan_valid_rays=4,scan_distances_cm=ranges)
        self.window.tick()
        self.assertIn("4/5 valid",self.window.values["scan_status"].text())
        self.assertIn("no valid echo",self.window.values["scan_60_cm"].text())
        self.assertEqual(self.window.scan_plot.analysis.invalid_indices,(3,))
        self.window.state.data.update(scan_progress=18,scan_valid_rays=13,
                                      scan_distances_cm=[50]*13)
        self.window.tick()
        self.assertEqual(self.window.auto_scan.progress.maximum(),18)
        self.assertIn("13 / 13",self.window.values["scan_valid_rays"].text())
        self.assertNotIn("Five-point",self.window.scan_plot.analysis.reason)

    def test_line_profile_keeps_real_sensor_blockers_and_normal_controls_restore(self):
        data = dict(self.window.state.data, nav_state=12, manual_test_enabled=0)
        text = self.window.display_value("start_blockers", 2049, data, True)
        self.assertIn("IR line lost", text)
        self.window.state.data.update(nav_state=12, manual_test_enabled=0, start_blockers=1)
        self.window.tick()
        self.window.state.data.update(nav_state=0, manual_test_enabled=0, start_blockers=129)
        self.window.tick()
        self.assertIn("Manual MQTT", self.window.manual_panel.title())
        self.assertEqual(self.window.manual_stop_button.text(), "■ STOP")
        self.assertTrue(self.window.manual_stop_button.isEnabled())

    def test_scan_setting_timeout_does_not_auto_retry_or_restore_after_reboot(self):
        panel = self.window.auto_scan
        panel.queued(True, 2000, 1234, self.now, self.now)
        panel.update_snapshot(self.window.state.data, True, self.now+.1, self.now+3)
        self.assertIn("timed out", panel.status.text())
        self.assertIsNone(panel._pending)
        self.window.client.publish.assert_not_called()
        panel.queued(True, 2000, 1234, self.now, self.now)
        self.window.state.data["session_id"] = 1235
        panel.update_snapshot(self.window.state.data, True, self.now+.2, self.now+.2)
        self.assertIn("restarted", panel.status.text())
        self.window.client.publish.assert_not_called()

    def test_scan_pause_reasons_do_not_claim_2_second_completed_sweeps(self):
        panel = self.window.auto_scan
        expected = {2:"SCANNING",3:"manual",4:"autonomous",5:"moving",6:"not ready",7:"calibration"}
        for state, text in expected.items():
            self.window.state.data["auto_scan_state"] = state
            panel.update_snapshot(self.window.state.data, True, self.now, self.now)
            self.assertIn(text.lower(), panel.status.text().lower())
        self.assertIn("RAM-only", panel.findChildren(type(panel.status))[-1].text())

    def test_calibration_admission_rejects_movement_scan_legacy_and_auto_scan(self):
        baseline = dict(self.window.state.data)
        self.assertEqual(calibration_readiness(baseline, True), "")
        for change in (dict(running=1), dict(manual=1), dict(motor_stopped=0), dict(motion_busy=1),
                       dict(diagnostic_scan=1), dict(scan_status=2), dict(auto_scan_enabled=1),
                       dict(feature_revision=0), dict(imu_calibration_status=2)):
            self.assertTrue(calibration_readiness(dict(baseline, **change), True))
        self.assertTrue(calibration_readiness(baseline, False))
        self.window.state.data["imu_calibration_status"] = 2
        self.window.tick()
        self.assertFalse(self.window.scan_button.isEnabled())
        self.assertIn("calibration", self.window.scan_button.toolTip())

    def test_opening_calibration_does_not_publish_or_start_calibration(self):
        dialog = CalibrationDialog(self.window)
        self.window.calibration_dialog = dialog
        self.assertFalse(dialog.imu_start.isEnabled())
        self.window.client.publish.assert_not_called()
        dialog.level_check.setChecked(True)
        self.assertTrue(dialog.imu_start.isEnabled())
        with patch.object(self.window, "publish_feature_command", return_value=True) as publish:
            dialog.request_imu()
        publish.assert_called_once_with("CALIBRATE_IMU")
        self.assertIsNotNone(dialog._imu_pending)

    def test_calibration_result_shows_progress_failure_and_preserved_previous_parameters(self):
        dialog = CalibrationDialog(self.window)
        self.window.calibration_dialog = dialog
        for status, progress, expected in ((2,80,"ACQUIRING"),(3,200,"New calibration applied in RAM"),
                                           (4,70,"Previous valid calibration was retained")):
            self.window.state.data.update(imu_calibration_status=status, imu_calibration_progress=progress,
                                          imu_calibration_reason=4)
            dialog.refresh()
            self.assertEqual(dialog.imu_progress.value(), progress)
            self.assertIn(expected, dialog.imu_status.text())
        self.assertIn("Samples vary", dialog.imu_status.text())
        self.assertIn("5 mg / -8 mg / 2 mg", dialog.imu_result.text())

    def test_sonar_reference_compares_but_does_not_apply_unvalidated_offset(self):
        dialog = CalibrationDialog(self.window)
        self.window.calibration_dialog = dialog
        self.window.state.data["distance"] = 40
        dialog.reference_cm.setValue(50)
        dialog.compare_range()
        self.assertIn("error -10.0 cm", dialog.range_result.text())
        self.assertIn("No correction applied", dialog.range_result.text())
        self.window.client.publish.assert_not_called()

    def test_encoder_calculator_handles_wrap_and_never_drives(self):
        dialog = CalibrationDialog(self.window)
        self.window.calibration_dialog = dialog
        self.window.state.data.update(left_count=0xfffffff0,right_count=10)
        dialog.capture_wheels()
        self.window.state.data.update(left_count=984,right_count=2010)
        dialog.refresh()
        dialog.finish_wheels()
        self.assertIn("left 1000, right 2000", dialog.wheel_result.text())
        self.assertIn("NOT applied", dialog.wheel_result.text())
        self.window.client.publish.assert_not_called()

    def test_entire_sensor_overview_has_each_subsystem_and_no_fabricated_link_status(self):
        self.window.tick()
        self.assertEqual(self.window.main_tabs.tabText(0), "All sensors overview")
        for name in ("broker_state","robot_heartbeat","wifi_connected","mqtt_connected","left_target",
                     "right_target","left_count","right_count","line_left","line_right","barcode",
                     "imu_health","imu_calibration","hump_state","maximum_height_mm","range_age_ms",
                     "scan_progress","scan_duration_ms","estimated_object_width","state","fault_labels"):
            self.assertIn(name, self.window.values)
        self.assertEqual(self.window.values["ip_addr"].text(), "192.168.18.73")
        self.assertEqual(self.window.values["wifi_connected"].text(), "CONNECTED")
        self.window.state.data.pop("wifi_connected")
        self.window.tick()
        self.assertEqual(self.window.values["wifi_connected"].text(), "— unavailable")

    def test_servo_register_failure_suppresses_width_without_claiming_physical_motion(self):
        distances = [120,120,52,46,43,41,40,41,43,46,52,120,120]
        self.assertTrue(analyze_profile(distances, servo_pwm_status=1).width_available)
        for status in (2,3,4,5):
            result = analyze_profile(distances, servo_pwm_status=status)
            self.assertFalse(result.width_available)
            self.assertIn("servo_signal_fault", result.reason_codes)
            self.assertIn("physical movement", result.suggestion)

    def test_manual_rejection_requires_correlated_new_frame_and_preserves_actionable_reason(self):
        now = time.monotonic()
        self.window._manual_command_sequences[7] = ("ARM",1234,now)
        self.window.state.data.update(manual_result_valid=1,manual_result=4,manual_result_sequence=7)
        self.window.state.received_at = now-.01
        self.window.handle_manual_result(now)
        self.assertIsNone(self.window._manual_error)
        self.window.state.received_at = now+.01
        self.window.handle_manual_result(now+.01)
        self.assertIn("Robot rejected ARM", self.window._manual_error)
        self.assertIn("remote arming", self.window._manual_error)

    def test_calibration_dialog_pages_remain_accessible_at_laptop_size(self):
        dialog = CalibrationDialog(self.window)
        self.window.calibration_dialog = dialog
        dialog.resize(600,480)
        dialog.show()
        for index in range(dialog.tabs.count()):
            dialog.tabs.setCurrentIndex(index)
            for _ in range(3): self.app.processEvents()
            scroll = dialog.tabs.currentWidget()
            self.assertIsInstance(scroll, QScrollArea)
            self.assertEqual(scroll.horizontalScrollBar().maximum(), 0)
            self.assertTrue(dialog.rect().contains(dialog.tabs.geometry()))

    def test_sensor_menu_selects_specific_workflow_without_starting_it(self):
        menu=self.window.calibrate_button.menu()
        self.assertEqual(len(menu.actions()),4)
        for index,action in enumerate(menu.actions()):
            action.trigger()
            self.assertEqual(self.window.calibration_dialog.tabs.currentIndex(),index)
            self.assertFalse(self.window.calibration_dialog.range_trial.active)
        self.window.client.publish.assert_not_called()

    def test_passive_capture_waits_for_a_new_fresh_packet_without_button_flicker(self):
        dialog=CalibrationDialog(self.window)
        self.window.calibration_dialog=dialog
        data=self.window.state.data
        data.update(left_count=10,right_count=20,motion_age_ms=10,line_age_ms=10)
        with patch("sensor_workflows.time.monotonic",return_value=self.now+.22):
            dialog.refresh()
            self.assertTrue(dialog.wheel_start.isEnabled())
            self.assertTrue(dialog.ir_white.isEnabled())
            dialog.capture_wheels()
            self.assertIsNotNone(dialog._capture_pending)
            self.assertIsNone(dialog._wheel_baseline)
        self.window.state.received_at=self.now+.25
        with patch("sensor_workflows.time.monotonic",return_value=self.now+.26):
            dialog.refresh()
        self.assertEqual(dialog._wheel_baseline,(1234,10,20))
        self.assertIsNone(dialog._capture_pending)
        self.window.client.publish.assert_not_called()

    def test_range_trial_ui_collects_fresh_samples_and_retains_report_on_failure(self):
        dialog=CalibrationDialog(self.window)
        self.window.calibration_dialog=dialog
        self.window.state.data.update(distance=49,range_age_ms=10,uptime_ms=10000,sequence=50)
        with patch("sensor_workflows.time.monotonic",return_value=self.now):
            dialog.start_range_trial()
        for index in range(10):
            stamp=self.now+.2*(index+1)
            self.window.state.received_at=stamp
            self.window.state.data.update(sequence=51+index,uptime_ms=10200+200*index)
            with patch("sensor_workflows.time.monotonic",return_value=stamp):
                dialog.refresh()
        self.assertEqual(dialog.range_progress.value(),10)
        self.assertIn("error -1.0 cm",dialog.range_trial_status.text())
        self.assertFalse(dialog.range_trial.previous_result["applied"])
        self.assertFalse(dialog.range_trial.active)
        previous=dict(dialog.range_trial.previous_result)
        with patch("sensor_workflows.time.monotonic",return_value=stamp):
            dialog.start_range_trial()
            self.window.state.data["manual"]=1
            dialog.refresh()
        self.assertFalse(dialog.range_trial.active)
        self.assertEqual(dialog.range_trial.previous_result,previous)
        self.window.client.publish.assert_not_called()

    def test_ir_capture_checks_each_surface_without_changing_thresholds(self):
        dialog=CalibrationDialog(self.window)
        self.window.calibration_dialog=dialog
        self.window.state.data.update(l=0,r=0,line_age_ms=0)
        dialog.request_capture("ir_WHITE")
        self.window.state.data.update(l=1,r=0)
        dialog.request_capture("ir_BLACK")
        self.assertIn("Left: PASS",dialog.ir_result.text())
        self.assertIn("Right: NO CONTRAST",dialog.ir_result.text())
        self.window.client.publish.assert_not_called()

    def test_feature_rich_pages_fit_without_horizontal_overflow(self):
        self.window.state.data.update(auto_scan_enabled=1, auto_scan_state=3, start_blockers=16383,
                                      manual_result_valid=1, manual_result=7, manual_result_sequence=2)
        self.window.tick()
        self.window.timer.stop()
        for size in ((800,600),(1024,768),(1366,768)):
            self.window.resize(*size)
            self.window.show()
            for index in range(self.window.main_tabs.count()):
                self.window.main_tabs.setCurrentIndex(index)
                for _ in range(3): self.app.processEvents()
                current = self.window.main_tabs.currentWidget()
                for scroll in [current, *current.findChildren(QScrollArea)]:
                    if isinstance(scroll,QScrollArea) and scroll.isVisible():
                        self.assertEqual(scroll.horizontalScrollBar().maximum(),0,(size,index))
                self.assertTrue(self.window.manual_panel.isVisible())


if __name__ == "__main__":
    unittest.main()
