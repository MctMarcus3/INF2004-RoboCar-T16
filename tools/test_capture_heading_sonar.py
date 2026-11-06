import unittest
from capture_heading_sonar import angle_delta, sample


class HeadingCaptureTests(unittest.TestCase):
    def setUp(self):
        self.data = dict(source="pico", session_id=123, sequence=5, motor_stopped=1,
            scan_angle_deg=90, servo_pwm_status=1, servo_pulse_us=1444,
            imu_flags=3, imu_age_ms=20, heading_deg=359, turn_rate_dps=0,
            range_valid=1, range_age_ms=40, distance=50)

    def test_wrap_in_both_directions(self):
        self.assertEqual(angle_delta(1, 359), 2)
        self.assertEqual(angle_delta(359, 1), -2)

    def test_current_centred_stopped_pose(self):
        row = sample(self.data, 2, True)
        self.assertTrue(row["usable_pose"])
        self.assertEqual((row["range_cm"], row["range_state"]), (50, "valid"))

    def test_invalid_or_old_range_never_becomes_empty_space(self):
        for patch in (dict(range_valid=0), dict(range_age_ms=301), dict(distance=0)):
            row = sample(dict(self.data, **patch), 2, True)
            self.assertTrue(row["usable_pose"])
            self.assertIsNone(row["range_cm"])
            self.assertEqual(row["range_state"], "unknown")

    def test_untrusted_or_wrong_pose_rejects_range(self):
        for patch in (dict(source="simulator"), dict(running=1), dict(motor_stopped=0),
                      dict(auto_scan_enabled=1), dict(diagnostic_scan=1), dict(scan_status=2),
                      dict(scan_angle_deg=30), dict(imu_flags=0), dict(imu_age_ms=101)):
            row = sample(dict(self.data, **patch), 2, True)
            self.assertFalse(row["usable_pose"])
            self.assertIsNone(row["range_cm"])
        self.assertFalse(sample(self.data, 2, False)["usable_pose"])


if __name__ == "__main__":
    unittest.main()
