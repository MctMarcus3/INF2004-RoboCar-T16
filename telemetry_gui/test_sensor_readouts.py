"""Presentation cache tests; no hardware, connection or control permission."""
import unittest
from sensor_readouts import ImuReadouts, SensorReadouts


def sample(**updates):
    data = dict(session_id=1, sequence=1, imu_flags=3, imu_age_ms=5,
                pitch_deg=1.25, roll_deg=-2.5, heading_deg=100.0,
                turn_rate_dps=.5, current_height_mm=4, maximum_height_mm=8,
                height_valid=1)
    data.update(updates)
    return data


class ImuReadoutTests(unittest.TestCase):
    def setUp(self):
        self.view = ImuReadouts()

    def test_numbers_remain_while_age_crosses_control_deadline(self):
        self.view.update(sample(), 10)
        self.assertTrue(self.view.reading("pitch_deg", 10.05, True).current)
        held = self.view.reading("pitch_deg", 10.2, True)
        self.assertEqual(held.value, 1.25)
        self.assertEqual(held.age_ms, 205)
        self.assertFalse(held.current)
        self.assertEqual(self.view.status(10.2, True, sample()), "RECEIVING · last valid values")

    def test_invalid_packet_does_not_replace_or_refresh_last_valid_sample(self):
        self.view.update(sample(), 10)
        invalid = sample(sequence=2, imu_flags=4, pitch_deg=99)
        self.view.update(invalid, 10.2)
        self.assertEqual(self.view.reading("pitch_deg", 10.3, True).value, 1.25)
        self.assertEqual(self.view.reading("pitch_deg", 10.3, True).age_ms, 305)
        self.assertIn("INVALID", self.view.status(10.3, True, invalid))
        self.assertIsNone(self.view.reading("pitch_deg", 13.01, True))

    def test_new_boot_erases_history(self):
        self.view.update(sample(), 10)
        self.view.update(sample(session_id=2, imu_flags=0), 10.2)
        self.assertIsNone(self.view.reading("pitch_deg", 10.3, True))

    def test_held_values_do_not_imply_live_link_or_calibrated_height(self):
        self.view.update(sample(), 9.9)
        self.assertIsNotNone(self.view.reading("current_height_mm", 9.9, True))
        self.view.update(sample(sequence=2, height_valid=0), 10)
        self.assertIsNone(self.view.reading("current_height_mm", 10.1, True))
        self.assertFalse(self.view.reading("pitch_deg", 10.01, False).current)
        self.assertIn("STALE LINK", self.view.status(10.1, False, sample()))
        self.assertIn("CALIBRATING", self.view.status(10.1, True, sample(imu_calibration_status=2)))

    def test_completed_maximum_survives_current_height_reset(self):
        self.view.update(sample(sequence=1, height_valid=1), 10)
        self.view.update(sample(sequence=2, height_valid=0,
                                maximum_height_mm=18), 10.2)
        self.assertIsNone(self.view.reading("current_height_mm", 10.2, True))
        self.assertEqual(self.view.reading("maximum_height_mm", 10.2, True).value, 18)
        self.view.update(sample(session_id=2, sequence=1, height_valid=0,
                                maximum_height_mm=0), 11)
        self.assertIsNone(self.view.reading("maximum_height_mm", 11, True))

    def test_source_age_and_nonfinite_samples_are_not_accepted(self):
        self.view.update(sample(imu_age_ms=101), 10)
        self.assertIsNone(self.view.reading("pitch_deg", 10, True))
        self.view.update(sample(sequence=2, pitch_deg=float('nan')), 10.2)
        self.assertIsNone(self.view.reading("pitch_deg", 10.2, True))
        self.assertIsNotNone(self.view.reading("roll_deg", 10.2, True))

    def test_motion_and_hump_labels_hold_without_alternating_to_error_text(self):
        self.view.update(sample(hump_state=0, motion_event=2, height_source=1), 10)
        self.assertEqual(self.view.reading("motion_event", 10.2, True).value, 2)
        self.assertFalse(self.view.reading("motion_event", 10.2, True).current)
        self.view.update(sample(sequence=2, imu_flags=0), 10.3)
        self.assertEqual(self.view.reading("hump_state", 10.4, True).value, 0)
        self.assertEqual(self.view.reading("height_source", 10.4, True).value, 1)


if __name__ == '__main__':
    unittest.main()
