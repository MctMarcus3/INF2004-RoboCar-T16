"""Bench sideways width sweep: telemetry round trip and dashboard interpretation."""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import robot_protocol
from operator_requests import StoppedScanRequest
from sonar_profile import sweep_result, sweep_running


def telemetry(**fields):
    base = dict(source="pico", feature_revision=3, manual_test_enabled=1, profile_ready=1,
                scan_targeted=1, scan_status=3, scan_valid_rays=2, apparent_width_available=1,
                apparent_width_cm=12, right_clearance_cm=283, left_clearance_cm=280,
                closest_distance_cm=30, closest_angle_deg=90, scan_duration_ms=24280)
    base.update(fields)
    return robot_protocol.decode_telemetry(robot_protocol.encode_telemetry(base))


class WidthSweepDisplayTests(unittest.TestCase):
    def test_complete_sweep_round_trips(self):
        result = sweep_result(telemetry())
        self.assertTrue(result["complete"])
        self.assertEqual((result["width_cm"], result["right_edge_mm"], result["left_edge_mm"]), (12, 82, 79))
        self.assertEqual(result["start_cm"], 30)
        self.assertAlmostEqual(result["duration_s"], 24.28)

    def test_edge_left_of_start_is_still_reported(self):
        result = sweep_result(telemetry(right_clearance_cm=194, left_clearance_cm=390))
        self.assertEqual((result["right_edge_mm"], result["left_edge_mm"]), (-7, 189))

    def test_partial_sweep_has_no_width(self):
        result = sweep_result(telemetry(scan_status=4, scan_valid_rays=1, apparent_width_available=0,
                                        apparent_width_cm=0, left_clearance_cm=0))
        self.assertFalse(result["complete"])
        self.assertIsNone(result["width_cm"])
        self.assertIsNone(result["left_edge_mm"])

    def test_head_scan_and_mission_frames_are_not_sweeps(self):
        self.assertIsNone(sweep_result(telemetry(manual_test_enabled=0)))
        self.assertIsNone(sweep_result(telemetry(scan_targeted=0)))
        self.assertIsNone(sweep_result(telemetry(profile_ready=0)))
        self.assertIsNone(sweep_result(telemetry(fine_start_deg=60, fine_distances_cm=[30, 30, 30, 30, 30])))

    def test_running_flag_and_bench_timeout(self):
        running = telemetry(diagnostic_scan=1, scan_status=2, profile_ready=0)
        self.assertTrue(sweep_running(running))
        self.assertFalse(sweep_running(telemetry(diagnostic_scan=1, scan_status=2, manual_test_enabled=0)))
        request = StoppedScanRequest()
        request.queued(running, 0.0, 0.0)
        request.update(running, True, 1.0, 1.0)
        self.assertEqual(request.phase, "SCANNING")
        self.assertIn("sideways width sweep", request.message)
        request.update(running, True, 45.0, 45.0)  # past the head-scan 40 s, within the sweep 60 s
        self.assertEqual(request.phase, "SCANNING")
        done = telemetry(profile_sequence=1)
        request.update(done, True, 46.0, 46.0)
        self.assertEqual(request.phase, "COMPLETE")
        self.assertIn("2/2 edges", request.message)


if __name__ == "__main__":
    unittest.main()
