"""Broker subscription feedback in the real GUI, with no network or robot."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch
from PySide6.QtWidgets import QApplication
from common import Settings
from dashboard import Dashboard


class SubscriptionFeedbackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        with patch("dashboard.list_ports.comports", return_value=[]):
            self.window = Dashboard()
        self.window.timer.stop()
        self.client = MagicMock()
        self.client.subscribe.return_value = (0, 77)
        with patch("dashboard.new_client", return_value=self.client):
            self.window.start_connection(Settings())

    def tearDown(self):
        self.window.close()

    def connect(self):
        self.client.on_connect(self.client, None, None, SimpleNamespace(is_failure=False), None)
        self.window.tick()

    def test_suback_rejection_explains_disabled_controls(self):
        self.connect()
        reasons = [SimpleNamespace(value=0, is_failure=False), SimpleNamespace(value=128, is_failure=True)]
        self.client.on_subscribe(self.client, None, 77, reasons, None)
        self.window.tick()
        self.assertFalse(self.window.manual_start.isEnabled())
        self.assertIn("subscription failed", self.window.manual_status.text())
        self.assertIn("robot/heartbeat", self.window.manual_status.toolTip())
        self.assertTrue(self.window.manual_stop_button.isEnabled())
        self.assertIn("Subscriptions", self.window.status.toolTip())

    def test_subscribe_enqueue_failure_does_not_claim_robot_connected(self):
        self.client.subscribe.return_value = (4, None)
        self.connect()
        self.assertTrue(self.window.state.connected)
        self.assertEqual(self.window.state.robot_status(0), "UNKNOWN")
        self.assertFalse(self.window.manual_start.isEnabled())
        self.assertIn("subscription failed", self.window.manual_status.text())

    def test_missing_suback_entry_is_a_failure_for_that_topic(self):
        self.connect()
        self.client.on_subscribe(self.client, None, 77, [0], None)
        self.window.tick()
        self.assertEqual(self.window._subscription_results["robot/heartbeat"], ("missing SUBACK result", True))


if __name__ == '__main__':
    unittest.main()
