"""Measured sample span versus an explicitly assumed edge-midpoint estimate."""
import math
import random
import unittest

from sonar_profile import ANGLES, analyze_profile


def face(depth=40, first=4, last=8):
    return [round(depth / math.sin(math.radians(angle)))
            if first <= index <= last else 150 for index, angle in enumerate(ANGLES)]


class WidthEstimateTests(unittest.TestCase):
    def test_near_50cm_across_a_wide_sweep_flags_bearing_uncertainty(self):
        # Synthetic fill between the five reported bearings in the screenshot.
        samples = [54, 53, 52, 51, 51, 50, 50, 51, 51, 51, 52, 52, 52]
        result = analyze_profile(samples, age_ms=65535)
        self.assertTrue(result.nearly_equal_ranges)
        self.assertFalse(result.width_available)
        self.assertIn("historical", result.reason)
        self.assertIn("50 cm", result.suggestion)

    def test_bounded_box_has_separate_sampled_span_and_edge_estimate(self):
        result = analyze_profile(face())
        self.assertTrue(result.width_available)
        self.assertAlmostEqual(result.observed_span_cm, result.acoustic_span_cm)
        self.assertGreater(result.estimated_width_cm, result.acoustic_span_cm)
        self.assertAlmostEqual(result.estimated_width_cm,
                               80 * math.tan(math.radians(25)), delta=1)
        low, high = result.sampling_span_interval_cm
        self.assertLessEqual(low, result.estimated_width_cm)
        self.assertLessEqual(result.estimated_width_cm, high)
        self.assertIn("midpoints", result.confidence)

    def test_wide_wall_shows_observed_span_but_never_a_width(self):
        samples = [round(40 / math.sin(math.radians(angle))) for angle in ANGLES]
        result = analyze_profile(samples)
        self.assertGreater(result.observed_span_cm, 100)
        self.assertIsNone(result.estimated_width_cm)
        self.assertIsNone(result.acoustic_span_cm)

    def test_missing_boundary_suppresses_estimate_even_with_foreground_points(self):
        samples = face()
        samples[9] = 0
        result = analyze_profile(samples)
        self.assertGreater(result.observed_span_cm, 0)
        self.assertIsNone(result.estimated_width_cm)
        self.assertIn("missing_neighbour_left", result.reason_codes)

    def test_stale_or_scanning_profile_does_not_present_current_dimensions(self):
        for flags in (dict(current=False), dict(scanning=True), dict(age_ms=15001)):
            with self.subTest(flags=flags):
                result = analyze_profile(face(), **flags)
                self.assertIsNone(result.estimated_width_cm)
                self.assertIsNone(result.observed_span_cm)

    def test_equal_nearest_returns_prefer_central_object_like_firmware(self):
        samples = [150] * 13
        samples[0:3] = [30, 30, 30]  # Larger side group must not steal selection.
        samples[6] = 30
        result = analyze_profile(samples)
        self.assertEqual([p.index for p in result.foreground.points], [6])
        self.assertFalse(result.width_available)
        self.assertIsNone(result.estimated_width_cm)

    def test_translated_target_keeps_finite_edge_estimate(self):
        for first, last in ((2, 5), (5, 9), (4, 8)):
            result = analyze_profile(face(first=first, last=last))
            self.assertTrue(result.width_available)
            self.assertTrue(math.isfinite(result.estimated_width_cm))
            self.assertGreater(result.estimated_width_cm, 0)

    def test_noisy_angular_samples_never_create_negative_or_out_of_bracket_width(self):
        generator = random.Random(16)
        for _ in range(2000):
            result = analyze_profile([generator.randrange(401) for _ in ANGLES])
            if result.estimated_width_cm is not None:
                self.assertTrue(math.isfinite(result.estimated_width_cm))
                low, high = result.sampling_span_interval_cm
                self.assertGreaterEqual(result.estimated_width_cm, low)
                self.assertLessEqual(result.estimated_width_cm, high)

    def test_recovered_pwm_does_not_validate_angles_from_a_faulted_sweep(self):
        result = analyze_profile(face(), servo_pwm_status=1, scan_pwm_fault=True)
        self.assertFalse(result.width_available)
        self.assertIsNone(result.estimated_width_cm)
        self.assertIn("scan_pwm_fault", result.reason_codes)
        self.assertIn("earlier angle", result.reason)

    def test_edge_brackets_retain_the_observed_neighbour_slots(self):
        result = analyze_profile(face())
        self.assertEqual([edge.side for edge in result.boundaries], ["right", "left"])
        for edge in result.boundaries:
            self.assertEqual(abs(edge.inner.index - edge.outer.index), 1)
            self.assertGreater(edge.outer.forward_cm, edge.inner.forward_cm)
            low, high = edge.lateral_interval_cm
            self.assertLessEqual(low, edge.midpoint_right_cm)
            self.assertLessEqual(edge.midpoint_right_cm, high)

    def test_missing_ray_does_not_create_a_segment_or_invent_an_edge(self):
        samples = face()
        samples[9] = 0
        result = analyze_profile(samples)
        self.assertEqual([edge.side for edge in result.boundaries], ["right"])
        for first, second in result.adjacent_segments:
            self.assertEqual(second.index, first.index + 1)
            self.assertNotIn(9, (first.index, second.index))

    def test_expired_equal_range_scan_keeps_both_freshness_and_motion_hint(self):
        samples = [71] * 13
        samples[11] = 0
        result = analyze_profile(samples, age_ms=25719)
        self.assertFalse(result.current)
        self.assertIsNone(result.estimated_width_cm)
        self.assertIn("expired", result.reason)
        self.assertIn("projected arc", result.reason)
        self.assertIn("Watch the sensor itself rotate", result.suggestion)
        self.assertIn("Auto scan", result.suggestion)

    def test_small_equal_range_pattern_never_labels_projected_arc_as_width(self):
        for distance in (2, 40, 71, 141, 400):
            with self.subTest(distance=distance):
                result = analyze_profile([distance] * 13)
                self.assertTrue(result.nearly_equal_ranges)
                self.assertFalse(result.width_available)
                self.assertIsNone(result.estimated_width_cm)


if __name__ == "__main__":
    unittest.main()
