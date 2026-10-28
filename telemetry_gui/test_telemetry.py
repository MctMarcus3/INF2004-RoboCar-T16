"""Protocol, provisioning and liveness tests with no real robot required."""
import json
import os
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch
from common import Settings, TelemetryState, decode, encode_command, fault_labels, wire
from provision_robot import encode_profile, transact
from credential_store import forget_passwords, load_passwords, profile_identity, save_passwords, secret_path


def sample_data(**overrides):
    values = dict(session_id=1234, sequence=42, source="simulator",
                  action="LINE_FOLLOW", running=1, nav_state=2, line_state=1,
                  calibrated=1, valid=1, barcode="A",
                  left_speed=15.1, right_speed=14.9, left_target=15, right_target=15,
                  left_distance_mm=1000, right_distance_mm=-200, imu_flags=3,
                  pitch_deg=-12.34, roll_deg=1.25, heading_deg=123.45,
                  maximum_height_mm=42, current_height_mm=-3, last_height_mm=40,
                  range_valid=1, distance=80, range_age_ms=10, imu_age_ms=5,
                  profile_valid=1, profile_ready=1, width_valid=0, scan_phase=3,
                  scan_angle_deg=90, closest_distance_cm=40, closest_angle_deg=90,
                  apparent_width_cm=68, scan_distances_cm=[100,90,80,70,60,50,40,50,60,70,80,90,100],
                  line_age_ms=10, motion_age_ms=10, profile_age_ms=200, ultrasonic_enabled=1)
    values.update(overrides)
    return values


class ProfileTests(unittest.TestCase):
    def test_serial_contract_and_secret_exclusion(self):
        settings = Settings(host="broker.local", username="student", wifi_ssid="My WiFi")
        wire_profile = encode_profile(settings, "mqtt test password", "wifi test password")
        parts = wire_profile.decode().strip().split(" ")
        self.assertEqual(len(parts), 11)
        self.assertEqual(parts[0], "ROBOCFG1")
        self.assertEqual(bytes.fromhex(parts[1]).decode(), "My WiFi")
        self.assertEqual(bytes.fromhex(parts[2]).decode(), "wifi test password")
        self.assertEqual(parts[3], "1")
        self.assertEqual(bytes.fromhex(parts[4]).decode(), "broker.local")
        self.assertEqual(parts[5], "1883")
        self.assertEqual(bytes.fromhex(parts[7]).decode(), "mqtt test password")
        self.assertLess(len(wire_profile), 1600)
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder:
            assert Path(folder).resolve().parent == Path(__file__).resolve().parent
            path = Path(folder)/"development.json"
            settings.save(path)
            document = path.read_text()
            self.assertNotIn("wifi test password", document)
            self.assertNotIn("mqtt test password", document)
            self.assertNotIn("password", document.lower())
            self.assertEqual(Settings.load(path), settings)

    def test_open_network_and_maximum_lengths(self):
        settings = Settings(host="b"*127, username="u"*63, wifi_ssid="s"*32,
                            telemetry_topic="t"*47, heartbeat_topic="h"*47, command_topic="c"*47)
        self.assertLess(len(encode_profile(settings, "p"*63, "w"*63)), 1600)
        self.assertIn(b" - 0 ", encode_profile(Settings(host="broker.local", wifi_ssid="Open", wifi_auth=0)))
        with self.assertRaises(ValueError):
            encode_profile(Settings(host="broker.local", wifi_ssid="Open", wifi_auth=0), "", "not empty")

    def test_invalid_profiles(self):
        for settings in (Settings(host="http://broker"), Settings(port=True), Settings(port=0),
                         Settings(telemetry_topic="a"*48), Settings(heartbeat_topic="robot/telemetry"),
                         Settings(wifi_auth=2), Settings(wifi_ssid="a"*33), Settings(username="x"*64)):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                settings.validate()
        for settings in (Settings(wifi_ssid="wifi"), Settings(host="localhost", wifi_ssid="wifi"),
                         Settings(host="::1", wifi_ssid="wifi"),
                         Settings(host="broker.local", wifi_ssid="wifi", tls=True)):
            with self.subTest(host=settings.host), self.assertRaises(ValueError):
                encode_profile(settings, "", "valid password")
        with self.assertRaises(ValueError):
            encode_profile(Settings(host="broker.local", wifi_ssid="wifi"), "", "short")

    def test_profile_file_rejects_secrets_unknowns_and_nonobjects(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder:
            assert Path(folder).resolve().parent == Path(__file__).resolve().parent
            path = Path(folder)/"profile.json"
            for value in ([], {"password":"secret"}, {"wifi_password":"secret"}, {"unknown":"field"}):
                path.write_text(json.dumps(value))
                with self.assertRaises(ValueError):
                    Settings.load(path)

    def test_serial_exact_ack_and_partial_lines(self):
        connection = MagicMock()
        connection.__enter__.return_value = connection
        connection.read.side_effect = [b"Sensor log\nROBO", b"CFG OK RAM\n"]
        with patch("provision_robot.serial.Serial", return_value=connection):
            self.assertEqual(transact("COMtest", b"test\n", b"ROBOCFG"), "ROBOCFG OK RAM")
        connection.write.assert_called_once_with(b"test\n")
        connection = MagicMock()
        connection.__enter__.return_value = connection
        connection.read.return_value = b"ROBOSAVE ERROR\n"
        with patch("provision_robot.serial.Serial", return_value=connection), self.assertRaises(ValueError):
            transact("COMtest", b"ROBOSAVE\n", b"ROBOSAVE")

    def test_serial_rejects_misleading_ack_without_echoing_secrets(self):
        connection = MagicMock()
        connection.__enter__.return_value = connection
        connection.read.side_effect = [b"ROBOCFG OK super-secret\n", b"ROBOCFG OK RAM\n"]
        with patch("provision_robot.serial.Serial", return_value=connection):
            self.assertEqual(transact("COMtest", b"test\n", b"ROBOCFG"), "ROBOCFG OK RAM")

    @unittest.skipUnless(os.name == "nt", "Windows account password storage")
    def test_windows_protected_password_storage_and_profile_binding(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder:
            assert Path(folder).resolve().parent == Path(__file__).resolve().parent
            path = Path(folder)/"profile.json"
            settings = Settings(host="broker.local", username="student", wifi_ssid="Home")
            settings.save(path)
            identity = profile_identity(settings)
            save_passwords(path, identity, "mqtt test password", "wifi test password")
            ciphertext = secret_path(path).read_bytes()
            self.assertNotIn(b"mqtt test password", ciphertext)
            self.assertNotIn(b"wifi test password", ciphertext)
            self.assertEqual(load_passwords(path, identity),
                             {"mqtt_password":"mqtt test password", "wifi_password":"wifi test password"})
            other_identity = profile_identity(Settings(host="assessment.local", username="student", wifi_ssid="Home"))
            with self.assertRaises(ValueError):
                load_passwords(path, other_identity)
            forget_passwords(path)
            self.assertIsNone(load_passwords(path, identity))

    @unittest.skipUnless(os.name == "nt", "Windows native GUI credential workflow")
    def test_gui_profile_restore_and_target_change_clears_passwords(self):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from PySide6.QtWidgets import QApplication
        from dashboard import Dashboard, configure_font
        app = QApplication.instance() or QApplication([])
        configure_font(app)
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder:
            assert Path(folder).resolve().parent == Path(__file__).resolve().parent
            path = Path(folder)/"profile.json"
            settings = Settings(host="broker.local", username="student", wifi_ssid="Home")
            settings.save(path)
            save_passwords(path, profile_identity(settings), "mqtt test password", "wifi test password")
            window = Dashboard(settings, path)
            try:
                self.assertEqual(window.inputs["password"].text(), "mqtt test password")
                self.assertEqual(window.inputs["wifi_password"].text(), "wifi test password")
                window.inputs["host"].setText("assessment.local")
                self.assertEqual(window.inputs["password"].text(), "")
                self.assertEqual(window.inputs["wifi_password"].text(), "wifi test password")
                window.inputs["wifi_ssid"].setText("School")
                self.assertEqual(window.inputs["wifi_password"].text(), "")
            finally:
                window.close()


class BinaryTests(unittest.TestCase):
    def test_full_snapshot_engineering_round_trip(self):
        packet = wire.encode_telemetry(sample_data())
        self.assertEqual(len(packet), wire.FULL_BYTES)
        self.assertNotEqual(packet[:1], b"{")
        values = decode(packet, "telemetry")
        self.assertEqual(values["source"], "simulator")
        self.assertAlmostEqual(values["pitch_deg"], -12.34)
        self.assertEqual(values["left_distance_mm"], 1000)
        self.assertEqual(values["right_distance_mm"], -200)
        self.assertEqual(values["scan_distances_cm"][6], 40)
        self.assertEqual(values["maximum_height_mm"], 42)
        self.assertEqual(values["width_valid"], 0)

    def test_binary_bounds_padding_and_json_rejection(self):
        packet = wire.encode_telemetry(sample_data())
        version_mask = (1 << dict(wire.FULL_FIELDS)["version"])-1
        malformed = [b"{}", b"[]", b"\xff", b"", packet[:-1], packet+b"\0",
                     bytes(((packet[0] & ~version_mask),))+packet[1:]]
        if wire.FULL_BITS % 8:
            malformed.append(packet[:-1]+bytes((packet[-1] | 128,)))
        for bad in malformed:
            with self.subTest(length=len(bad)), self.assertRaises(ValueError):
                decode(bad, "telemetry")
        for changes in ({"distance":401}, {"pitch_deg":90.01}, {"scan_distances_cm":[0]*12},
                        {"telemetry_period_ms":10001}):
            with self.assertRaises(ValueError):
                wire.encode_telemetry(sample_data(**changes))

    def test_diagnostic_only_and_rate_limits(self):
        self.assertEqual(encode_command("REQUEST_STATUS"), b"\0")
        self.assertEqual(decode(encode_command("SET_TELEMETRY_RATE", 500), "command"),
                         {"command":"SET_TELEMETRY_RATE", "value_ms":500})
        for name in ("START", "RUN", "STOP", "LEFT", "UTURN_L"):
            with self.assertRaises(ValueError):
                encode_command(name)
        for value in (True, 99, 10001, "500"):
            with self.assertRaises(ValueError):
                encode_command("SET_TELEMETRY_RATE", value)

    def test_fault_labels(self):
        self.assertEqual(fault_labels(None), "Unknown")
        self.assertIn("IMU", fault_labels(4))
        self.assertIn("No echo", fault_labels(8))
        self.assertEqual(fault_labels(0), "No reported faults")


class StateTests(unittest.TestCase):
    @staticmethod
    def packet(sequence, session=10, **extra):
        return dict(sequence=sequence, session_id=session, **extra)

    def test_liveness_is_not_telemetry_or_broker_connection(self):
        state = TelemetryState()
        self.assertEqual(state.robot_status(100), "UNKNOWN")
        state.connected, state.connected_at = True, 0
        state.receive("telemetry", self.packet(1), 1)
        self.assertEqual(state.robot_status(2), "UNKNOWN")
        self.assertEqual(state.robot_status(3), "OFFLINE")
        state.receive("heartbeat", self.packet(1, status="online"), 4)
        self.assertEqual(state.robot_status(6.9), "ONLINE")
        self.assertEqual(state.robot_status(7), "OFFLINE")
        state.connected = False
        self.assertEqual(state.robot_status(7), "UNKNOWN")

    def test_retained_and_duplicate_heartbeats_cannot_refresh_liveness(self):
        state = TelemetryState()
        state.connected, state.connected_at = True, 0
        self.assertFalse(state.receive("heartbeat", self.packet(1, status="online"), 1, True))
        self.assertEqual(state.robot_status(4), "OFFLINE")
        self.assertTrue(state.receive("heartbeat", self.packet(1, status="online"), 5))
        self.assertFalse(state.receive("heartbeat", self.packet(1, status="online"), 7))
        self.assertEqual(state.robot_status(8), "OFFLINE")
        self.assertEqual(state.retained, 1)

    def test_sequence_wrap_gap_old_reboot_and_retired_session(self):
        state = TelemetryState()
        state.receive("telemetry", self.packet(65535), 0)
        state.receive("telemetry", self.packet(0), 1)
        state.receive("telemetry", self.packet(3), 2)
        self.assertEqual(state.missing, 2)
        self.assertFalse(state.receive("telemetry", self.packet(2), 3))
        self.assertEqual(state.received_at, 2)
        state.receive("telemetry", self.packet(0, 11), 4)
        self.assertEqual(state.sequence, 0)
        self.assertEqual(state.reboots, 1)
        self.assertFalse(state.receive("telemetry", self.packet(4, 10), 5))
        self.assertEqual(state.session, 11)

    def test_lwt_marks_offline_but_old_online_stays_rejected(self):
        state = TelemetryState()
        state.connected = True
        state.receive("heartbeat", self.packet(100, status="online"), 0)
        state.receive("heartbeat", self.packet(0, status="offline"), 1)
        self.assertEqual(state.robot_status(1), "OFFLINE")
        self.assertFalse(state.receive("heartbeat", self.packet(99, status="online"), 2))
        self.assertEqual(state.robot_status(2), "OFFLINE")

    def test_slow_configured_telemetry_period_has_appropriate_freshness(self):
        state = TelemetryState()
        state.connected = True
        state.receive("telemetry", self.packet(1, telemetry_period_ms=10000), 0)
        self.assertTrue(state.telemetry_fresh(25))
        self.assertFalse(state.telemetry_fresh(30))

    def test_long_outage_reconnect_reestablishes_sequence_baseline(self):
        state = TelemetryState()
        state.connection_changed(True, 0)
        state.receive("telemetry", self.packet(1), 1)
        state.connection_changed(False, 2)
        state.connection_changed(True, 10000)
        self.assertTrue(state.receive("telemetry", self.packet(40000), 10001))
        self.assertEqual(state.sequence, 40000)
        self.assertEqual(state.robot_status(10001), "UNKNOWN")

    def test_reconnect_requires_new_full_frame_even_after_live_heartbeat(self):
        state = TelemetryState()
        state.connection_changed(True, 0)
        state.receive("telemetry", self.packet(1), .1)
        state.receive("heartbeat", self.packet(1, status="online"), .1)
        state.connection_changed(False, .2)
        state.connection_changed(True, .3)
        state.receive("heartbeat", self.packet(2, status="online"), .4)
        self.assertEqual(state.robot_status(.4), "ONLINE")
        self.assertFalse(state.telemetry_fresh(.4))
        self.assertIsNone(state.received_at)
        state.receive("telemetry", self.packet(2), .5)
        self.assertTrue(state.telemetry_fresh(.5))

    def test_full_and_heartbeat_independent_sequences_reordered_across_boots(self):
        for heartbeat_first in (False, True):
            with self.subTest(heartbeat_first=heartbeat_first):
                state = TelemetryState()
                state.connection_changed(True, 0)
                state.receive("telemetry", self.packet(100), .1)
                state.receive("heartbeat", self.packet(60000, status="online"), .1)
                # Independent MQTT topics can deliver the new boot's full/HB in
                # either order. Neither can borrow liveness from the retired boot.
                first = "heartbeat" if heartbeat_first else "telemetry"
                second = "telemetry" if heartbeat_first else "heartbeat"
                packets = dict(telemetry=self.packet(1, 11),
                               heartbeat=self.packet(0, 11, status="online"))
                state.receive(first, packets[first], .2)
                self.assertFalse(state.telemetry_fresh(.2) and state.robot_status(.2) == "ONLINE")
                self.assertFalse(state.receive("heartbeat", self.packet(60001, status="online"), .25))
                state.receive(second, packets[second], .3)
                self.assertTrue(state.telemetry_fresh(.3))
                self.assertEqual(state.robot_status(.3), "ONLINE")
                self.assertEqual(state.session, 11)
                self.assertEqual(state.reboots, 1)
                # A lost pair of heartbeat packets must stop the ONLINE claim;
                # fresh full frames never act as a heartbeat substitute.
                state.receive("telemetry", self.packet(2, 11), 3.3)
                self.assertTrue(state.telemetry_fresh(3.3))
                self.assertEqual(state.robot_status(3.3), "OFFLINE")
                state.receive("heartbeat", self.packet(3, 11, status="online"), 3.4)
                self.assertEqual(state.robot_status(3.4), "ONLINE")

    def test_heartbeat_lock_diagnostics_preserve_rejection_evidence(self):
        from manual_controls import readiness_message
        state = TelemetryState()
        state.connection_changed(True, 0)
        state.receive("telemetry", self.packet(1), .1)
        state.receive("heartbeat", self.packet(0, status="online"), .1, retained=True)
        message = readiness_message(state, .2, "class/heartbeat")
        self.assertIn("Live telemetry is arriving", message)
        self.assertIn("class/heartbeat", message)
        self.assertIn("1 retained", message)
        state.receive("heartbeat", self.packet(1, status="online"), .3)
        state.receive("heartbeat", self.packet(1, status="online"), 1)
        self.assertIn("expired (3.0 s old)", readiness_message(state, 3.3))
        diagnostics = state.topic_diagnostics(3.3)
        self.assertEqual(diagnostics["messages"]["heartbeat"], dict(accepted=1, retained=1, old=1))
        self.assertEqual(diagnostics["messages"]["telemetry"]["accepted"], 1)
        self.assertEqual(diagnostics["heartbeat_sequence"], 1)
        diagnostics["messages"]["heartbeat"]["accepted"] = 999
        self.assertEqual(state.message_counts["heartbeat"]["accepted"], 1)
        state.receive("heartbeat", self.packet(0, status="offline"), 3.4)
        self.assertIn("last will", readiness_message(state, 3.4))


if __name__ == "__main__":
    unittest.main()
