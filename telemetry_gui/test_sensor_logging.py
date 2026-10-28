"""Bounded logging and diagnostic isolation; no real robot or network."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import MagicMock
from PySide6.QtWidgets import QApplication
from common import TelemetryState, wire, debug_wire
from debug_log_panel import DebugLogPanel
from sensor_logging import DebugLogStore, MAX_EXPORT_BYTES
from test_telemetry import sample_data


class LogTests(unittest.TestCase):
    def test_memory_filter_and_secret_exclusion(self):
        store = DebugLogStore(capacity=3)
        for index in range(5):
            store.add("imu", "WARN" if index == 4 else "INFO", "sample", {"pitch":index,
                      "wifi_password":"do not export", "credentials":{"token":"hidden"}, "ssid":"private", "profile_sequence":3, "profile_valid":1})
        self.assertEqual(len(store.records), 3)
        self.assertEqual(store.evicted, 2)
        self.assertEqual(len(store.filtered("imu", "WARN")), 1)
        self.assertEqual(store.filtered("motors"), [])
        self.assertEqual(store.records[-1]["fields"]["profile_sequence"], 3)
        self.assertEqual(store.records[-1]["fields"]["profile_valid"], 1)
        self.assertNotIn("do not export", json.dumps(list(store.records)))
        self.assertNotIn("private", json.dumps(list(store.records)))
        store.clear()
        self.assertFalse(store.records)

    def test_all_sensor_snapshots_and_rate_limit(self):
        store = DebugLogStore()
        data = sample_data()
        store.ingest_telemetry(data, 0)
        self.assertEqual({row["subsystem"] for row in store.records}, {"motors","line","imu","sonar","navigation"})
        for index in range(100):
            store.ingest_telemetry(data, index / 1000)
        self.assertEqual(len(store.records), 5)
        store.ingest_telemetry(data, 1)
        self.assertEqual(len(store.records), 10)
        data["imu_flags"] = 0
        store.ingest_telemetry(data, 1.25)
        self.assertEqual(store.filtered("imu")[-1]["severity"], "WARN")

    @staticmethod
    def live_state(now=5):
        state = TelemetryState()
        state.connection_changed(True, now)
        state.receive("heartbeat", dict(session_id=1, sequence=1, status="online"), now)
        state.receive("telemetry", wire.decode_telemetry(wire.encode_telemetry(sample_data(
            source="pico", session_id=1, sequence=7, uptime_ms=10000))), now)
        return state

    @staticmethod
    def diagnostic(**changes):
        packet = dict(session_id=1, sequence=1, uptime_ms=10000, subsystem="ultrasonic",
                      severity="DEBUG", event="raw_echo", fields={"raw_cm":37}, dropped=2)
        packet.update(changes)
        return packet

    def test_diagnostics_never_refresh_liveness_or_telemetry(self):
        store, state = DebugLogStore(), self.live_state()
        before = (state.received_at, state.heartbeat_at, state.sequence)
        self.assertTrue(store.ingest_diagnostic(self.diagnostic(), state, 5))
        self.assertEqual(before, (state.received_at, state.heartbeat_at, state.sequence))
        self.assertEqual(store.records[-1]["subsystem"], "sonar")
        self.assertEqual(store.records[-1]["fields"]["firmware_log_drops"], 2)
        self.assertFalse(store.ingest_diagnostic(self.diagnostic(sequence=2), state, 8.1))
        self.assertEqual(state.robot_status(8.1), "OFFLINE")

    def test_diagnostic_replay_retained_boot_and_old_timestamp_rejected(self):
        store, state = DebugLogStore(), self.live_state()
        self.assertFalse(store.ingest_diagnostic(self.diagnostic(), state, 5, retained=True))
        self.assertFalse(store.ingest_diagnostic(self.diagnostic(session_id=2), state, 5))
        self.assertTrue(store.ingest_diagnostic(self.diagnostic(), state, 5))
        self.assertFalse(store.ingest_diagnostic(self.diagnostic(), state, 5))
        self.assertFalse(store.ingest_diagnostic(self.diagnostic(sequence=2, uptime_ms=0xffffffff-1000), state, 5))
        self.assertTrue(store.ingest_diagnostic(self.diagnostic(sequence=2), state, 5))

    def test_jsonl_csv_exports_are_bounded_parseable_snapshots(self):
        store = DebugLogStore()
        for index in range(2200):
            store.add("motors", "INFO", "wheel_feedback", {"sequence":index,"left_pwm":25,"right_pwm":-25})
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder:
            for csv_format, name in ((False,"events.jsonl"),(True,"events.csv")):
                path = Path(folder) / name
                count, size = store.export_rows(store.filtered(), path, csv_format)
                self.assertEqual(count, 2000)
                self.assertEqual(size, path.stat().st_size)
                self.assertLessEqual(size, MAX_EXPORT_BYTES)
                if not csv_format:
                    rows = [json.loads(line) for line in path.read_text().splitlines()]
                    self.assertEqual(rows[0]["fields"]["sequence"], 200)

    def test_pause_only_freezes_view_not_collection(self):
        app = QApplication.instance() or QApplication([])
        store = DebugLogStore()
        panel = DebugLogPanel(store)
        store.add("line", "INFO", "line_change", {"l":1,"r":0})
        panel.refresh(1)
        initial = panel.text.toPlainText()
        panel.pause.setChecked(True)
        store.add("imu", "WARN", "invalid_sample")
        panel.refresh(2)
        self.assertEqual(panel.text.toPlainText(), initial)
        self.assertEqual(len(store.records), 2)
        panel.pause.setChecked(False)
        panel.refresh(3)
        self.assertIn("invalid_sample", panel.text.toPlainText())
        panel.pause.setChecked(True)
        panel.clear()
        self.assertEqual(panel.text.toPlainText(), "")
        self.assertEqual(len(store.records), 0)
        panel.close()
        app.processEvents()


if __name__ == "__main__":
    unittest.main()
