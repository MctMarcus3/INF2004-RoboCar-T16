"""Modelled GUI controls; never connect to or move a physical robot."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import time
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch
from PySide6.QtWidgets import QApplication
from common import TelemetryState, wire, debug_wire, FIRMWARE_ROOT
from dashboard import Dashboard
from manual_controls import ManualSession, encode_manual, decode_manual, readiness_message
from test_telemetry import sample_data


class ManualTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.window = Dashboard()
        self.window.client = MagicMock()
        self.window.client.publish.return_value.rc = 0
        self.focus = patch.object(self.window, "isActiveWindow", return_value=True)
        self.focus.start()
        self.now = time.monotonic()
        state = self.window.state
        state.connection_changed(True, self.now)
        state.receive("heartbeat", dict(session_id=1234, sequence=1, status="online"), self.now)
        state.receive("telemetry", wire.decode_telemetry(wire.encode_telemetry(sample_data(
            source="pico",manual_test_enabled=1, nav_state=0, running=0, action="STOP", uptime_ms=10000))), self.now)

    def tearDown(self):
        self.window.manual.reset()
        self.window.client = None
        self.window.close()
        self.focus.stop()

    def operations(self):
        return [decode_manual(call.args[1])["operation"]
                for call in self.window.client.publish.call_args_list]

    def armed(self):
        self.window.manual_check.setChecked(True)
        self.window.manual_arm()
        self.ack_arm(10)
        self.assertTrue(self.window.manual.active)

    def ack_arm(self, nav):
        state = self.window.state
        sent = self.window._manual_command_sequences[self.window._last_arm_sequence][2]
        state.received_at = sent + .001
        state.data.update(nav_state=nav, manual_result_valid=1, manual_result=0,
                          manual_result_sequence=self.window._last_arm_sequence)
        self.window.manual_tick(state.received_at)

    def test_golden_and_bounds(self):
        packet = encode_manual("ARM", 0x12345678, 65534, 1000)
        self.assertEqual(packet.hex(), (FIRMWARE_ROOT/"tests/manual_command_golden.hex").read_text().strip())
        self.assertEqual(decode_manual(packet), dict(operation="ARM", session=0x12345678,
                                                   sequence=65534, uptime_ms=1000))
        for bad in (packet[:-1], packet+b"\0", packet[:-1]+bytes([packet[-1]|128]), bytes(11)):
            with self.assertRaises(ValueError): decode_manual(bad)
        for values in (("ARM",0,0,0),("FORWARD",1,65536,0),("ARM",1,0,-1),("DRIVE",1,0,0)):
            with self.assertRaises(ValueError): encode_manual(*values)

    def test_assessment_and_simulator_do_not_enable_controls(self):
        self.window.manual_check.setChecked(True)
        for nav, source in ((0,"pico"),(8,"pico"),(9,"simulator")):
            self.window.state.data.update(nav_state=nav,source=source,manual_test_enabled=int(nav != 0))
            self.window.manual_arm()
            self.assertFalse(self.window.manual.arm_pending)
            self.assertTrue(self.window._manual_error)
            self.assertIn("ARM not sent", self.window.manual_status.text())
        self.window.client.publish.assert_not_called()

    def test_arm_requires_robot_ack_before_directions(self):
        self.window.manual_check.setChecked(True)
        self.window.manual_arm()
        self.assertEqual(self.operations(), ["ARM"])
        self.window.manual_press("FORWARD")
        self.assertEqual(self.operations(), ["ARM"])
        self.assertFalse(self.window.manual.active)
        self.window.state.data["nav_state"] = 10
        self.window.manual_tick(self.now)
        self.assertFalse(self.window.manual.active)
        self.ack_arm(10)
        self.assertTrue(self.window.manual.active)
        for call in self.window.client.publish.call_args_list:
            self.assertFalse(call.kwargs["retain"])
            self.assertEqual(call.kwargs["qos"],0)

    def test_hold_release_and_stop(self):
        self.armed()
        self.window.manual_buttons["FORWARD"].setDown(True)
        self.window.manual_press("FORWARD")
        self.window.manual_tick(self.now)
        self.assertEqual(self.operations()[-1], "FORWARD")
        self.window.manual_buttons["FORWARD"].setDown(False)
        self.window.manual_release("FORWARD")
        self.assertEqual(self.operations()[-1], "HOLD")
        self.window.manual_stop()
        self.assertEqual(self.operations()[-1], "STOP")
        self.assertFalse(self.window.manual.active)

    def test_focus_loss_stale_or_reboot_cannot_resume(self):
        self.armed()
        with patch.object(self.window, "isActiveWindow", return_value=False):
            self.window.manual_tick(self.now)
        self.assertFalse(self.window.manual.active)
        self.assertEqual(self.operations()[-1], "STOP")
        self.window.manual_tick(self.now)
        self.assertFalse(self.window.manual.active)
        self.window.state.data["nav_state"] = 9
        self.armed()
        self.window.manual_tick(self.now+1)
        self.assertFalse(self.window.manual.active)
        self.window.state.received_at = time.monotonic()
        self.window.state.data["nav_state"] = 9
        self.armed()
        self.window.state.data["session_id"] += 1
        self.window.manual_tick(time.monotonic())
        self.assertFalse(self.window.manual.active)

    def test_exact_lock_reasons_and_remote_arm_readiness(self):
        data = self.window.state.data
        data.update(nav_state=0, manual=0, manual_test_enabled=0)
        self.assertIn("assessment firmware", readiness_message(self.window.state, self.now))
        data.update(manual_test_enabled=1, start_blockers=(1 << 6) | (1 << 8))
        reason = readiness_message(self.window.state, self.now)
        self.assertIn("ultrasonic acquisition disabled", reason)
        self.assertIn("movement clearance", reason)
        data["start_blockers"] = 0
        self.assertIn("START / ENABLE", readiness_message(self.window.state, self.now))
        self.window.manual_tick(self.now)
        self.assertTrue(self.window.manual_start.isEnabled())
        data["telemetry_period_ms"] = 500
        self.window.manual_tick(self.now)
        self.assertFalse(self.window.manual_start.isEnabled())
        self.assertIn("200 ms", self.window.manual_status.toolTip())

    def test_pico_link_stop_is_visible_after_reconnect_without_an_active_session(self):
        self.window.state.data.update(nav_state=0, manual_result_valid=1, manual_result=12,
                                      manual_result_sequence=42)
        self.window.manual_tick(self.now)
        self.assertFalse(self.window.manual.active)
        self.assertIn("Pico Wi-Fi link dropped", self.window.manual_status.toolTip())
        self.window.client.publish.assert_not_called()

    def test_23cm_blocks_arm_even_with_local_permission_and_names_measured_clearance(self):
        self.window.state.data.update(nav_state=9,start_blockers=1<<8,distance=23,range_valid=1)
        self.window.manual_tick(self.now)
        self.assertFalse(self.window.manual_start.isEnabled())
        self.assertIn("23 cm",self.window.manual_status.toolTip())
        self.assertIn("23 cm",self.window.manual_panel.feedback_label.text())
        self.window.manual_arm()
        self.window.client.publish.assert_not_called()
        self.window.state.data.update(start_blockers=0,distance=40)
        self.window.manual_tick(self.now)
        self.assertTrue(self.window.manual_start.isEnabled())

    def test_stopped_scan_failure_is_visible_and_never_retried(self):
        self.window.state.data.update(nav_state=0,manual=0,running=0,motor_stopped=1,motion_busy=0,
            diagnostic_scan=0,scan_status=4,servo_pwm_status=1)
        self.window.client.publish.return_value.rc=4
        self.window.request_scan()
        self.assertEqual(self.window.scan_request.phase,"REJECTED")
        self.assertIn("not queued",self.window.scan_feedback.text())
        self.assertIsNone(self.window.scan_request.pending)
        self.assertEqual(self.window.client.publish.call_count,1)

    def test_stopped_scan_is_diagnostic_and_cannot_run_during_driving(self):
        data = self.window.state.data
        data.update(nav_state=0, manual=0, running=0, motor_stopped=1, motion_busy=0,
                    ultrasonic_enabled=1, diagnostic_scan=0)
        self.window.tick()
        self.assertTrue(self.window.scan_button.isEnabled())
        self.window.request_scan()
        call = self.window.client.publish.call_args
        self.assertEqual(call.args[1], b"\x04")
        self.assertFalse(call.kwargs["retain"])
        for changed in ({"diagnostic_scan":1}, {"running":1}, {"manual":1},
                        {"motor_stopped":0}, {"ultrasonic_enabled":0}, {"motion_busy":1}):
            before = dict(data)
            data.update(changed)
            self.window.tick()
            self.assertFalse(self.window.scan_button.isEnabled())
            data.clear()
            data.update(before)

    def test_partial_profile_shows_returns_but_unresolved_edges_hide_width(self):
        data = dict(profile_ready=1, profile_valid=0, profile_age_ms=100,
                    apparent_width_available=1)
        self.assertEqual(self.window.display_value("closest_distance_cm",80,data,True), "80 cm")
        self.assertEqual(self.window.display_value("apparent_width_cm",28,data,True), "28 cm")
        data["apparent_width_available"] = 0
        self.assertIn("unresolved", self.window.display_value("apparent_width_cm",28,data,True))
        self.assertIn("no valid", self.window.display_value("left_clearance_cm",0,data,True))
        data["profile_age_ms"] = 15001
        self.assertIn("expired", self.window.display_value("closest_distance_cm",80,data,True))

    def test_stop_ack_requires_new_live_same_boot_frame(self):
        state = self.window.state
        self.window._stop_pending = True
        self.window._stop_request = (1234, state.sequence, self.now)
        state.data.update(nav_state=0, motor_stopped=1)
        state.connected = False
        self.window.manual_tick(self.now)
        self.assertTrue(self.window._stop_pending)
        state.connected = True
        self.window.manual_tick(self.now)
        self.assertTrue(self.window._stop_pending)
        state.received_at = self.now + .1
        state.sequence = (state.sequence+1) & 65535
        self.window.manual_tick(self.now+.1)
        self.assertFalse(self.window._stop_pending)

    def test_imu_health_cannot_label_stale_source_sample_valid(self):
        text = self.window.display_value("imu_health",1,{"imu_flags":3,"imu_age_ms":101},True)
        self.assertIn("STALE", text)
        self.assertNotIn("VALID", text)

    def test_pending_arm_renews_only_hold_and_times_out_without_ack(self):
        self.window.manual_arm()
        self.assertEqual(self.operations(), ["ARM"])
        self.window.manual_tick(self.now+.2)
        self.assertEqual(self.operations(), ["ARM"])
        self.ack_arm(9)
        self.assertEqual(self.operations(), ["ARM", "HOLD"])
        self.assertTrue(self.window.manual.arm_pending)
        self.assertFalse(self.window.manual.active)
        self.window.state.received_at = self.now+1.1
        self.window.manual_tick(self.now+1.1)
        self.assertEqual(self.operations()[-1], "STOP")
        self.assertFalse(self.window.manual.active)
        self.assertFalse(self.window.manual.arm_pending)

    def test_disconnect_and_reconnect_in_one_tick_clear_manual_session(self):
        self.armed()
        generation = self.window.generation
        self.window.enqueue(generation, "connection", (False, "lost"))
        self.window.enqueue(generation, "connection", (True, "restored"))
        self.window.tick()
        self.assertFalse(self.window.manual.active or self.window.manual.arm_pending)
        self.assertFalse(any(button.isEnabled() for button in self.window.manual_buttons.values()))
        self.assertIn("ENABLE again", self.window.manual_status.toolTip())

    def test_motor_duty_display_uses_current_wheel_diagnostic(self):
        window = self.window
        fields = {name: 0 for name, *_ in debug_wire.SCHEMAS[2][2]}
        fields.update(left_pwm_percent=25, right_pwm_percent=-25)
        payload = debug_wire.encode_diagnostic(2, fields, session_id=1234, uptime_ms=10000)
        window.enqueue(window.generation, "packet", (window.settings.telemetry_topic, payload, False))
        window.tick()
        self.assertIn("+25% / -25%", window.manual_panel.feedback_label.text())
        window.state.data["uptime_ms"] = 11000
        window.tick()
        self.assertIn("waiting for wheel report", window.manual_panel.feedback_label.text())

    def test_only_matching_rejected_arm_reports_failure_and_disarms(self):
        self.window.manual_arm()
        sequence = self.window._last_arm_sequence
        self.window.handle_command_diagnostic(dict(fields=dict(opcode=3,operation=1,
            command_sequence=(sequence+1)&65535,outcome=1)))
        self.assertTrue(self.window.manual.arm_pending)
        self.assertIsNone(self.window._manual_error)
        self.window.handle_command_diagnostic(dict(fields=dict(opcode=3,operation=1,
            command_sequence=sequence,outcome=1)))
        self.assertFalse(self.window.manual.arm_pending)
        self.assertIn("rejected ARM", self.window._manual_error)
        self.assertEqual(self.operations()[-1], "STOP")

    def test_sender_clock_and_sequence_wrap(self):
        manual = ManualSession()
        manual.sequence = 65535
        first = decode_manual(manual.packet("ARM", self.window.state, self.now+.2))
        second = decode_manual(manual.packet("HOLD", self.window.state, self.now+.3))
        self.assertEqual((first["sequence"], second["sequence"]), (65535,0))
        self.assertTrue(10199 <= first["uptime_ms"] <= 10200)
        with self.assertRaises(ValueError): manual.packet("FORWARD", self.window.state, self.now+1)


if __name__ == "__main__":
    unittest.main()
