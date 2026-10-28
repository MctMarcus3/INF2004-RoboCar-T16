"""Stable firmware outcomes translate into actionable, bounded GUI feedback."""
import unittest

from manual_controls import MANUAL_RESULT_REASONS, manual_result_message


class ManualOutcomeTests(unittest.TestCase):
    def test_all_twelve_results_are_distinct_and_actionable(self):
        self.assertEqual(len(MANUAL_RESULT_REASONS), 12)
        self.assertEqual(len(set(MANUAL_RESULT_REASONS)), 12)
        for code in range(12):
            message = manual_result_message(code)
            self.assertTrue(message)
            self.assertLess(len(message), 220)
        self.assertIn("accepted", manual_result_message(0))
        self.assertIn("GP20", manual_result_message(4))
        self.assertIn("too late", manual_result_message(3))
        self.assertIn("not armed", manual_result_message(9))
        self.assertIn("bench.uf2", manual_result_message(11))

    def test_health_rejections_explain_current_independent_blockers(self):
        message = manual_result_message(7, (1 << 7) | (1 << 8) | (1 << 13))
        self.assertIn("range invalid or stale", message)
        self.assertIn("clearance must exceed 25 cm", message)
        self.assertIn("scan is in progress", message)
        self.assertNotIn("password", message)

    def test_invalid_outcomes_never_look_accepted(self):
        for value in (-1, 12, 15, True, None, "0"):
            self.assertIn("Unknown", manual_result_message(value))


if __name__ == "__main__":
    unittest.main()
