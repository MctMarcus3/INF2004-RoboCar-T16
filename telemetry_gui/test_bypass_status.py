"""Adaptive bypass status: firmware cross-check, wording and the dashboard card.

No robot, USB or MQTT I/O. The firmware vectors come from the host-built
tests/test_avoid_logic (built by tests/Makefile).
"""
import os
import re
import subprocess
import sys
import time
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
ROOT = Path(__file__).resolve().parents[1]
sys.path.append(str(ROOT))  # after this folder: "dashboard" must be the GUI module
import debug_protocol
import bypass_status as b


def diagnostic(operation, value, session=7):
    packet = debug_protocol.encode_diagnostic(
        9, dict(opcode=3, operation=operation, outcome=3, command_sequence=value), session_id=session)
    return debug_protocol.decode_diagnostic(packet)


def enum_names(header, name):
    source = (ROOT / "app_program" / header).read_text(encoding="utf-8")
    source = re.sub(r"/\*.*?\*/", "", source, flags=re.S)
    body = re.search(r"\{([^{}]*)\}\s*" + name + r"\s*;", source).group(1)
    return [item.split("=")[0].strip() for item in body.split(",") if item.strip()]


class FirmwareContractTests(unittest.TestCase):
    def test_enumerations_match_the_firmware(self):
        self.assertEqual([n.removeprefix("AV_") for n in enum_names("avoid_logic.h", "AvoidState")], list(b.STATES))
        self.assertEqual(len(enum_names("avoid_logic.h", "AvoidPlan")), len(b.PLANS))
        self.assertEqual(len(enum_names("avoid_logic.h", "AvoidGuard")), len(b.GUARDS))
        reasons = enum_names("avoid_logic.h", "AvoidReason")
        self.assertEqual(len(reasons), len(b.REASONS))
        self.assertEqual(len(b.STATE_TEXT), len(b.STATES))
        # Every reason from the first stop reason on is shown as a stop.
        self.assertEqual(set(b.STOP_REASONS), set(range(reasons.index("AVR_SCAN_INVALID"), len(reasons))))
        header = (ROOT / "app_program/avoid_logic.h").read_text(encoding="utf-8")
        operations = {int(value): name.lower() for name, value in re.findall(r"AVOID_OP_(\w+) = (\d+)", header)}
        self.assertEqual(operations, b.OPERATIONS)
        scan = (ROOT / "app_program/scan_profile.h").read_text(encoding="utf-8")
        sides = re.findall(r"\b(SCAN_SIDE_\w+)\b,?\s*/\*", scan)
        self.assertEqual(len(sides), len(b.SIDE_EVIDENCE))

    def test_operations_avoid_existing_evidence_codes(self):
        # 9..23 stop reasons, 24..32 sweep endings, 40..54 navigation faults.
        self.assertFalse(set(b.OPERATIONS) & (set(range(8, 33)) | set(range(40, 55))))

    def test_firmware_vectors_decode(self):
        exe = ROOT / "tests" / ("test_avoid_logic.exe" if os.name == "nt" else "test_avoid_logic")
        if not exe.exists():
            self.skipTest("build tests/test_avoid_logic first")
        status = b.BypassStatus()
        for line in subprocess.check_output([str(exe), "--vectors"], text=True).splitlines():
            operation, value = map(int, line.split())
            self.assertTrue(status.ingest(diagnostic(operation, value), 1.0))
        f = status.fields
        self.assertEqual((b.STATES[f["state"]], f["side"], f["plan"], f["guard"], f["confidence"]),
                         ("PEEK_IN", 2, 4, 1, 3))
        self.assertEqual((f["reason"], f["event_seq"], f["line_early"]), (3, 201, 1))
        self.assertEqual((f["closest_cm"], f["closest_deg"]), (23, 95))
        self.assertEqual((f["width_state"], f["width_max_cm"]), (1, 37))
        self.assertEqual((f["left"], f["right"]), (4, 2))
        self.assertEqual((f["lateral_mm"], f["along_mm"]), (361, -60))
        self.assertEqual((f["edge_lo_cm"], f["edge_hi_cm"], f["end_lo_cm"], f["end_hi_cm"]), (10, 17, 13, 26))
        self.assertEqual((f["peek_cm"], f["peek_class"], f["peek_kind"]), (12, 1, 2))


class WordingTests(unittest.TestCase):
    def setUp(self):
        self.status = b.BypassStatus()

    def feed(self, operation, value, at=1.0, session=7):
        return self.status.ingest(diagnostic(operation, value, session), at)

    def test_nothing_reported_is_unavailable(self):
        for name, _ in b.CARD_FIELDS:
            self.assertEqual(self.status.display(name, 0.0)[0], b.UNAVAILABLE)

    def test_measured_estimate_and_unavailable_are_worded_apart(self):
        self.feed(33, 6 | (2 << 5) | (4 << 7) | (3 << 10) | (2 << 13))  # LATERAL, right, bounded step, medium
        self.feed(35, 22 | (18 << 9))
        self.feed(36, 0)
        self.feed(37, 0 | (2 << 3))
        self.feed(38, 2000 + 160)
        self.feed(39, 2000)
        self.feed(57, 10)  # blocked at 10 cm, no clear look yet
        show = lambda name: self.status.display(name, 1.5)[0]
        self.assertIn("Sideways step", show("bypass_state"))
        self.assertEqual(show("bypass_decision"), "Bypass on the RIGHT")
        self.assertIn("22 cm · measured", show("bypass_closest"))
        self.assertIn("unresolved", show("bypass_width"))
        self.assertNotIn("cm", show("bypass_width"))
        self.assertIn("L: not observed", show("bypass_sides"))
        self.assertIn("R: quiet beyond the echo · tentative", show("bypass_sides"))
        self.assertIn("> 10 cm", show("bypass_edge"))
        self.assertEqual(show("bypass_length"), b.UNAVAILABLE)
        self.assertIn("estimate", show("bypass_position"))
        self.assertEqual(show("bypass_confidence"), "medium")
        self.feed(57, 10 | (16 << 8))
        self.assertIn("10–16 cm from the line · measured bracket", show("bypass_edge"))
        self.feed(36, 1 | (37 << 2))
        self.assertIn("≤ 37 cm · estimate", show("bypass_width"))
        self.feed(59, 12 | (1 << 9) | (2 << 11))
        self.assertIn("way back to the line: blocked (nearest echo 12 cm)", show("bypass_look"))
        self.feed(59, 0 | (2 << 9) | (1 << 11))
        self.assertIn("lane past the obstacle: clear (no echo)", show("bypass_look"))

    def test_stop_reason_and_handover(self):
        self.feed(33, 19 | (1 << 5) | (2 << 7))
        self.feed(34, 15 | (4 << 5))
        text = self.status.display("bypass_reason", 1.0)[0]
        self.assertTrue(text.startswith("STOPPED · Line not found"))
        self.assertEqual(self.status.display("bypass_state", 1.0)[0], "STOPPED")
        self.assertFalse(self.status.active)
        self.feed(33, 18)
        self.feed(34, 2 | (5 << 5) | (1 << 13))
        text = self.status.display("bypass_reason", 1.0)[0]
        self.assertTrue(text.startswith("Line reacquired"))
        self.assertIn("ignored", text)
        self.assertIn("Line reacquired", self.status.summary())

    def test_stale_while_active_and_session_change(self):
        self.feed(33, 9, at=10.0)
        self.assertTrue(self.status.active)
        self.assertNotIn("stale", self.status.display("bypass_state", 12.0)[0])
        self.assertIn("report stale", self.status.display("bypass_state", 10.0 + b.STALE_SECONDS + 1)[0])
        self.feed(35, 30, at=20.0)
        self.feed(33, 2, at=21.0, session=8)  # robot rebooted: earlier values are dropped
        self.assertNotIn("closest_cm", self.status.fields)
        self.assertEqual(self.status.display("bypass_state", 21.0, session=9)[0], b.UNAVAILABLE)

    def test_other_diagnostics_and_bad_values_are_ignored(self):
        stop = debug_protocol.decode_diagnostic(debug_protocol.encode_diagnostic(
            9, dict(opcode=3, operation=13, outcome=3, command_sequence=5), session_id=7))
        self.assertEqual(self.status.ingest(stop, 1.0), ())
        self.assertEqual(self.status.ingest(diagnostic(54, 3), 1.0), ())      # navigation fault code
        accepted = debug_protocol.decode_diagnostic(debug_protocol.encode_diagnostic(
            9, dict(opcode=3, operation=33, outcome=0, command_sequence=5), session_id=7))
        self.assertEqual(self.status.ingest(accepted, 1.0), ())               # a command result, not evidence
        self.assertEqual(self.feed(33, 31), ())                               # state out of range
        self.assertEqual(self.feed(38, 5000), ())
        self.assertIsNone(self.status.updated)
        for operation, value in ((33, 31), (34, 30), (35, 500), (36, 3), (37, 7), (59, 3 << 9), (60, 0)):
            with self.assertRaises(ValueError):
                b.decode_item(operation, value)


class DashboardCardTests(unittest.TestCase):
    def test_card_shows_reported_status(self):
        from PySide6.QtWidgets import QApplication, QGroupBox
        from dashboard import Dashboard, configure_font
        app = QApplication.instance() or QApplication([])
        configure_font(app)
        window = Dashboard()
        try:
            window.timer.stop()
            titles = [box.title() for box in window.findChildren(QGroupBox)]
            self.assertTrue(any("Obstacle bypass" in title for title in titles))
            window.tick()
            self.assertEqual(window.values["bypass_state"].text(), b.UNAVAILABLE)
            for operation, value in ((33, 11 | (1 << 5) | (3 << 7) | (1 << 10) | (3 << 13)), (35, 21 | (18 << 9)),
                                     (36, 0), (58, 12), (34, 3 | (1 << 5))):
                window.handle_command_diagnostic(diagnostic(operation, value))
            window.tick()
            self.assertIn("checking the obstacle has ended", window.values["bypass_state"].text())
            self.assertIn("21 cm · measured", window.values["bypass_closest"].text())
            self.assertIn("unresolved", window.values["bypass_width"].text())
            self.assertIn("> 12 cm · still alongside", window.values["bypass_length"].text())
            # No telemetry is flowing in this fixture: every reported value says so.
            self.assertEqual(window.values["bypass_decision"].text(), "Bypass on the LEFT · link stale")
            logged = [row for row in window.debug_logs.records if row.get("event") == "bypass_status"]
            self.assertTrue(logged)
        finally:
            window.closed = True
            window.close()
            time.sleep(0)


if __name__ == "__main__":
    unittest.main()
