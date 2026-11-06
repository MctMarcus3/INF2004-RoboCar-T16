import unittest
from sonar_profile import analyze_detailed_profile, analyze_profile


class DetailedEdgeRefinementTests(unittest.TestCase):
    def data(self, coarse, fine, mask=0, fine_mask=0, start=85):
        return dict(scan_distances_cm=coarse, scan_no_return_mask=mask,
            fine_start_deg=start, fine_distances_cm=fine, fine_no_return_mask=fine_mask,
            feature_revision=3, profile_ready=1, profile_age_ms=0, scan_status=4,
            ultrasonic_enabled=1, servo_pwm_status=1, scan_pwm_fault=0)

    def test_recorded_right_edge_narrows_without_inventing_other_edge(self):
        data = self.data([0,0,0,0,0,0,0,50,49,48,47,47,48],
                         [0,0,50,49,49],127,3)
        before = analyze_profile(data['scan_distances_cm'], no_return_mask=127)
        after = analyze_detailed_profile(data)
        self.assertEqual(before.boundaries[0].angle_interval, (90,100))
        self.assertEqual(after.boundaries[0].angle_interval, (90,95))
        self.assertFalse(after.width_available)

    def test_recorded_left_edge_uses_newer_fine_no_returns(self):
        data = self.data([46,46,46,46,47,48,49,0,0,0,0,88,89],
                         [49,49,0,0,0],896,28)
        after = analyze_detailed_profile(data)
        left = next(b for b in after.boundaries if b.side == 'left')
        self.assertEqual(left.angle_interval, (90,95))
        self.assertTrue(left.inferred)
        self.assertFalse(after.width_available)

    def test_bounded_target_refines_one_boundary(self):
        data = self.data([150,150,150,150,50,50,50,50,50,150,150,150,150],
                         [150,150,50,50,50],start=55)
        after = analyze_detailed_profile(data)
        self.assertEqual(after.edge_angle_intervals, ((60,65),(110,120)))
        self.assertTrue(after.width_available)
        self.assertTrue(after.adjacent_segments)

    def test_invalid_fine_sample_supersedes_older_coarse_hit(self):
        data = self.data([150,150,150,150,50,50,50,50,50,150,150,150,150],
                         [150,150,50,0,50],start=55)
        after = analyze_detailed_profile(data)
        self.assertFalse(after.width_available)
        self.assertIn('missing_neighbour_right',after.reason_codes)

    def test_uniform_frontal_scan_still_unresolved(self):
        data = self.data([102,101,100,100,101,101,101,101,101,101,101,100,101],
                         [101,101,100,100,101],start=50)
        self.assertFalse(analyze_detailed_profile(data).width_available)


if __name__ == '__main__':
    unittest.main()
