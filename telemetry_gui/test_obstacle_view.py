"""Synthetic geometry/offscreen widget checks; no physical sensor/broker I/O."""
import math
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from pathlib import Path
import unittest

from PySide6.QtGui import QFont, QFontDatabase
from PySide6.QtWidgets import QApplication
from obstacle_view import ObstacleView, ScanPlot
from sonar_profile import ANGLES, analyze_profile


def box_face(depth=40, first=4, last=8, background=120):
    return [round(depth / math.sin(math.radians(angle))) if first <= index <= last else background
            for index, angle in enumerate(ANGLES)]


def current_data(**overrides):
    data = dict(scan_distances_cm=box_face(), profile_ready=1, profile_age_ms=150,
                scan_status=4, scan_valid_rays=13, ultrasonic_enabled=1,
                apparent_width_available=0, width_valid=0)
    data.update(overrides)
    return data


class GeometryTests(unittest.TestCase):
    def test_flat_box_face_uses_projected_depth_and_observed_background_edges(self):
        profile = analyze_profile(box_face())
        self.assertTrue(profile.width_available)
        self.assertEqual([p.index for p in profile.foreground.points], list(range(4, 9)))
        self.assertAlmostEqual(profile.acoustic_span_cm, 2 * 40 * math.tan(math.radians(20)), delta=1)
        self.assertEqual(profile.edge_angle_intervals, ((60, 70), (110, 120)))
        lower, upper = profile.sampling_span_interval_cm
        self.assertEqual(lower, profile.acoustic_span_cm)
        self.assertGreater(upper, lower)
        self.assertIn("uncalibrated", profile.confidence)

    def test_sloped_face_does_not_require_a_constant_slant_range(self):
        samples = [120] * 13
        for index in range(4, 9):
            angle = math.radians(ANGLES[index])
            samples[index] = round(40 / (math.sin(angle) - .1 * math.cos(angle)))
        profile = analyze_profile(samples)
        self.assertTrue(profile.width_available)
        self.assertEqual(len(profile.foreground.points), 5)

    def test_broad_wall_has_thirteen_echoes_but_no_bounded_width(self):
        samples = [round(40 / math.sin(math.radians(angle))) for angle in ANGLES]
        profile = analyze_profile(samples)
        self.assertEqual(len(profile.points), 13)
        self.assertFalse(profile.width_available)
        self.assertIn("scan_limit_left", profile.reason_codes)
        self.assertIn("scan_limit_right", profile.reason_codes)
        self.assertIn("beyond both sides", profile.suggestion)

    def test_equal_ranges_never_prove_servo_movement_or_physical_width(self):
        profile = analyze_profile([40] * 13)
        self.assertFalse(profile.width_available)
        self.assertTrue(profile.nearly_equal_ranges)
        self.assertIn("rotate", profile.suggestion)
        self.assertIn("can produce", profile.suggestion)

    def test_two_objects_stay_separate_and_nearest_is_highlighted(self):
        samples = [200] * 13
        for index in (4, 5):
            samples[index] = 40
        for index in (8, 9):
            samples[index] = 60
        profile = analyze_profile(samples)
        self.assertTrue(profile.width_available)
        self.assertEqual([point.index for point in profile.foreground.points], [4, 5])
        self.assertTrue(any([point.index for point in group.points] == [8, 9] for group in profile.groups))

    def test_missing_neighbour_is_not_treated_as_free_background(self):
        samples = box_face()
        samples[9] = 0
        profile = analyze_profile(samples)
        self.assertFalse(profile.width_available)
        self.assertIn("missing_neighbour_left", profile.reason_codes)
        self.assertIn(9, profile.invalid_indices)

    def test_internal_hole_splits_the_foreground_without_interpolation(self):
        samples = box_face()
        samples[6] = 0
        profile = analyze_profile(samples)
        self.assertFalse(profile.width_available)
        self.assertLess(len(profile.foreground.points), 5)
        self.assertFalse(any(5 in [p.index for p in group.points] and 7 in [p.index for p in group.points]
                             for group in profile.groups))

    def test_one_near_return_cannot_be_ignored_to_measure_the_far_wall(self):
        samples = [200] * 13
        samples[6] = 30
        profile = analyze_profile(samples)
        self.assertEqual(profile.foreground.nearest_cm, 30)
        self.assertFalse(profile.width_available)
        self.assertIn("single_ray", profile.reason_codes)

    def test_invalid_and_malformed_samples_do_not_invent_width(self):
        for samples in ([0] * 13, [True] * 13, [float("nan")] * 13,
                        [float("inf")] * 13, [-1] * 13, [401] * 13, [40] * 12):
            with self.subTest(samples=samples):
                self.assertFalse(analyze_profile(samples).width_available)

    def test_stale_disabled_unfinished_profiles_suppress_current_width(self):
        for state in (dict(current=False), dict(age_ms=15001), dict(ready=False),
                      dict(scanning=True), dict(hardware_enabled=False)):
            with self.subTest(state=state):
                profile = analyze_profile(box_face(), **state)
                self.assertFalse(profile.current)
                self.assertFalse(profile.width_available)


class WidgetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        font_path = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts/segoeui.ttf"
        if font_path.is_file():
            identifier = QFontDatabase.addApplicationFont(str(font_path))
            families = QFontDatabase.applicationFontFamilies(identifier)
            if families:
                cls.app.setFont(QFont(families[0], 9))

    def setUp(self):
        self.view = ObstacleView()
        self.view.resize(600, 570)

    def tearDown(self):
        self.view.close()

    def test_partial_snapshot_can_show_supported_advisory_span(self):
        self.view.set_profile(current_data(), True)
        self.assertTrue(self.view.valid)
        self.assertTrue(self.view.analysis.width_available)
        self.assertIn("13/13", self.view.status.text())
        self.assertIn("PARTIAL", self.view.status.text())
        self.assertIn("uncalibrated", self.view.summary.text())
        self.assertIn("advisory", self.view.details.text())
        self.assertEqual(len(self.view.distances), 13)

    def test_legacy_api_and_zoom_controls_render(self):
        self.assertIs(ScanPlot, ObstacleView)
        self.view.set_scan(box_face(), True)
        self.assertTrue(self.view.valid)
        self.view.scale_combo.setCurrentIndex(2)
        self.assertEqual(self.view.view_range_cm(), 50)
        self.view.rays_check.setChecked(True)
        self.view.show()
        self.app.processEvents()
        self.assertFalse(self.view.grab().isNull())
        self.view.set_scan([], False)
        self.assertFalse(self.view.valid)

    def test_stale_view_never_relabels_previous_span_as_current(self):
        self.view.set_profile(current_data(profile_age_ms=16000), True)
        self.assertFalse(self.view.valid)
        self.assertFalse(self.view.analysis.width_available)
        self.assertIn("expired", self.view.summary.text())
        self.assertIn("not current", self.view.status.text())

    def test_wide_or_fixed_sensor_pattern_has_a_specific_hint(self):
        self.view.set_profile(current_data(scan_distances_cm=[40] * 13), True)
        self.assertTrue(self.view.valid)
        self.assertFalse(self.view.analysis.width_available)
        self.assertIn("scan limit", self.view.summary.text())
        self.assertIn("sensor itself rotate", self.view.details.text())

    def test_point_annotations_fit_without_overlapping_in_narrow_view(self):
        self.view.resize(360, 500)
        for detail in (self.view.summary, self.view.details, self.view.limit):
            detail.hide()
        self.view.labels_combo.setCurrentIndex(1)  # Angle + slant range.
        self.view.set_profile(current_data(), True)
        self.view.show()
        self.app.processEvents()
        self.view.grab()
        area = self.view.canvas._geometry()[0]
        rects = self.view.canvas._annotation_rects
        self.assertGreater(len(rects), 0)
        for index, rect in enumerate(rects):
            self.assertTrue(area.contains(rect))
            self.assertFalse(any(rect.intersects(other) for other in rects[index + 1:]))
        self.assertEqual(len(self.view.canvas._hits), 5)  # Focus omits distant background.

    def test_estimated_width_and_sampled_span_are_separate_visible_dimensions(self):
        self.view.resize(850, 660)
        for detail in (self.view.summary, self.view.details, self.view.limit):
            detail.hide()
        self.view.set_profile(current_data(), True)
        self.view.show()
        self.app.processEvents()
        self.view.grab()
        labels = self.view.canvas._dimension_labels
        self.assertTrue(any(label.startswith("Sampled span") for label in labels))
        self.assertTrue(any(label.startswith("Est. width") for label in labels))
        self.view.set_profile(current_data(profile_age_ms=25000), True)
        self.app.processEvents()
        self.view.grab()
        self.assertEqual(self.view.canvas._dimension_labels, [])
        self.assertGreater(len(self.view.canvas._hits), 0)  # Historical points remain inspectable.

    def test_missing_rays_are_never_replaced_by_interpolated_hits(self):
        samples = box_face()
        samples[6] = 0
        self.view.set_profile(current_data(scan_distances_cm=samples), True)
        self.view.show()
        self.app.processEvents()
        self.view.grab()
        self.assertNotIn(6, [point.index for _, point, _ in self.view.canvas._hits])


if __name__ == "__main__":
    unittest.main()
