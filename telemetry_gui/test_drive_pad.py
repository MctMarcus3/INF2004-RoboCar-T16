"""Signal and layout tests only: no MQTT, USB or physical robot access."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import unittest
from pathlib import Path

from PySide6.QtCore import QEvent, Qt
from PySide6.QtGui import QFont, QFontDatabase
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from drive_pad import DrivePad


class DrivePadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        font = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts" / "segoeui.ttf"
        if font.is_file():
            identifier = QFontDatabase.addApplicationFont(str(font))
            families = QFontDatabase.applicationFontFamilies(identifier)
            if families:
                cls.app.setFont(QFont(families[0], 9))

    def setUp(self):
        self.pad = DrivePad()
        self.pad.resize(704, 150)
        self.pad.show()
        self.app.processEvents()
        self.events = []
        self.pad.direction_pressed.connect(lambda op: self.events.append(("press", op)))
        self.pad.direction_released.connect(lambda op: self.events.append(("release", op)))
        self.pad.arm_requested.connect(lambda: self.events.append(("arm",)))
        self.pad.stop_requested.connect(lambda: self.events.append(("stop",)))

    def tearDown(self):
        self.pad.close()
        self.app.processEvents()

    def armed(self):
        self.pad.set_indicator(armed=True, reason="Hold an arrow to move.")

    def test_default_locked_stop_available_without_extra_checkbox(self):
        self.assertFalse(self.pad.start_button.isEnabled())
        self.assertTrue(self.pad.stop_button.isEnabled())
        self.assertFalse(self.pad.session_check.isVisible())
        self.assertTrue(all(not item.isEnabled() for item in self.pad.buttons.values()))
        self.assertIn("heartbeat", self.pad.status_label.text())
        QTest.mouseClick(self.pad.stop_button, Qt.MouseButton.LeftButton)
        self.assertEqual(self.events, [("stop",)])

    def test_start_reports_intent_without_setting_opt_in_or_moving(self):
        self.pad.set_indicator(armed=False, can_start=True)
        QTest.mouseClick(self.pad.start_button, Qt.MouseButton.LeftButton)
        self.assertEqual(self.events, [("arm",)])
        self.assertFalse(self.pad.session_check.isChecked())
        self.assertTrue(all(not item.isEnabled() for item in self.pad.buttons.values()))

    def test_every_arrow_reports_hold_and_release_even_for_quick_click(self):
        self.armed()
        for operation, button in self.pad.buttons.items():
            with self.subTest(operation=operation):
                self.events.clear()
                QTest.mousePress(button, Qt.MouseButton.LeftButton)
                self.assertEqual(self.events, [("press", operation)])
                QTest.mouseRelease(button, Qt.MouseButton.LeftButton)
                self.assertEqual(self.events, [("press", operation), ("release", operation)])

    def test_disarming_cancels_held_request_once(self):
        self.armed()
        QTest.mousePress(self.pad.buttons["FORWARD"], Qt.MouseButton.LeftButton)
        self.pad.set_indicator(armed=False, reason="Robot heartbeat expired; reconnect.")
        QTest.mouseRelease(self.pad.buttons["FORWARD"], Qt.MouseButton.LeftButton)
        self.assertEqual(self.events, [("press", "FORWARD"), ("release", "FORWARD")])
        self.assertFalse(self.pad.buttons["FORWARD"].isDown())

    def test_hiding_cancels_held_request(self):
        self.armed()
        QTest.mousePress(self.pad.buttons["LEFT"], Qt.MouseButton.LeftButton)
        self.pad.hide()
        self.app.processEvents()
        self.assertEqual(self.events, [("press", "LEFT"), ("release", "LEFT")])

    def test_button_disabled_by_controller_cancels_held_request(self):
        self.armed()
        QTest.mousePress(self.pad.buttons["RIGHT"], Qt.MouseButton.LeftButton)
        self.pad.buttons["RIGHT"].setEnabled(False)
        self.assertEqual(self.events, [("press", "RIGHT"), ("release", "RIGHT")])

    def test_pointer_leaving_and_focus_loss_cancel_only_once(self):
        self.armed()
        button = self.pad.buttons["BACKWARD"]
        QTest.mousePress(button, Qt.MouseButton.LeftButton)
        self.app.sendEvent(button, QEvent(QEvent.Type.Leave))
        button.pressed.emit()  # Qt may emit this on re-entry without a new click.
        self.app.sendEvent(button, QEvent(QEvent.Type.FocusOut))
        QTest.mouseRelease(button, Qt.MouseButton.LeftButton)
        self.assertEqual(self.events, [("press", "BACKWARD"), ("release", "BACKWARD")])

    def test_stop_releases_hold_before_disarm_intent(self):
        self.armed()
        QTest.mousePress(self.pad.buttons["FORWARD"], Qt.MouseButton.LeftButton)
        self.pad.stop_button.click()
        self.assertEqual(self.events, [("press", "FORWARD"), ("release", "FORWARD"), ("stop",)])

    def test_status_and_long_reason_do_not_expand_compact_layout(self):
        self.pad.set_indicator(armed=False, pending=True, reason="Press GP20 to grant local permission. " * 30)
        self.app.processEvents()
        self.assertEqual(self.pad.height(), 150)
        self.assertIn("ENABLING", self.pad.state_badge.text())
        self.assertLessEqual(len(self.pad.status_label.text()), 220)
        self.assertGreater(len(self.pad.status_label.toolTip()), 220)
        controls = [self.pad.start_button, self.pad.stop_button, *self.pad.buttons.values()]
        for control in controls:
            point = control.mapTo(self.pad, control.rect().topLeft())
            rect = control.rect().translated(point)
            self.assertTrue(self.pad.rect().contains(rect), control.text())
        rects = [control.rect().translated(control.mapTo(self.pad, control.rect().topLeft())) for control in controls]
        for index, rect in enumerate(rects):
            for other in rects[index + 1:]:
                self.assertFalse(rect.intersects(other))

    def test_armed_indicator_distinguishes_ready_and_driving(self):
        self.pad.set_indicator(armed=True)
        self.assertEqual(self.pad.state_badge.text(), "ARMED · READY")
        self.pad.set_indicator(armed=True, direction="LEFT")
        self.assertEqual(self.pad.state_badge.text(), "DRIVING · LEFT")
        self.assertEqual(self.pad.state_badge.property("state"), "driving")


if __name__ == "__main__":
    unittest.main()
