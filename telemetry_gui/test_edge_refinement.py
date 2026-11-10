import unittest
from scan_geometry import ScanGeometry, analyze_geometry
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
        data = self.data([150,150,150,0,50,50,50,50,50,150,150,150,150],
                         [150,150,50,0,50],start=55)
        after = analyze_detailed_profile(data)
        self.assertFalse(after.width_available)
        self.assertIn('missing_neighbour_right',after.reason_codes)

    def test_missed_fine_echo_keeps_independent_measured_grid_brackets(self):
        data = self.data([150,150,150,150,50,50,50,50,50,150,150,150,150],
                         [150,150,50,0,50],start=55)
        result = analyze_detailed_profile(data)
        self.assertIn("coarse_grid_fallback", result.reason_codes)
        self.assertEqual(result.edge_angle_intervals, ((60,70),(110,120)))
        self.assertAlmostEqual(result.estimated_width_cm, 45.92, places=2)
        self.assertFalse(analyze_detailed_profile(data, current=False).width_available)

    def test_conflicting_fine_evidence_blocks_grid_fallback(self):
        coarse = [150,150,150,150,50,50,50,50,50,150,150,150,150]
        for fine, no_returns in (([150,150,50,95,0], 0), ([150,150,0,0,50], 8)):
            with self.subTest(fine=fine, no_returns=no_returns):
                data = self.data(coarse, fine, fine_mask=no_returns, start=55)
                result = analyze_detailed_profile(data)
                self.assertNotIn("coarse_grid_fallback", result.reason_codes)
                self.assertFalse(result.width_available)

    def test_uniform_frontal_scan_still_unresolved(self):
        data = self.data([102,101,100,100,101,101,101,101,101,101,101,100,101],
                         [101,101,100,100,101],start=50)
        self.assertFalse(analyze_detailed_profile(data).width_available)

    def test_additional_probes_resolve_width_only_when_both_edges_are_bracketed(self):
        data = self.data([200,200,200,200,0,81,80,81,0,200,200,200,200],
                         [81,80,80,80,81], start=80)
        for probes in ({}, {75:200}, {75:200,105:0}):
            self.assertFalse(analyze_detailed_profile(dict(data, edge_probes=probes)).width_available)
        result = analyze_detailed_profile(dict(data, edge_probes={75:200,105:200}))
        self.assertEqual(result.edge_angle_intervals, ((75,80),(100,105)))
        self.assertGreater(result.estimated_width_cm, result.observed_span_cm)
        self.assertIn("2 stopped edge probes", result.reason)

    def test_two_sided_probe_only_scan_keeps_supported_edges_across_repeats(self):
        grid = [200,200,200,200,200,21,20,21,200,200,200,200,200]
        data = self.data(grid, [0]*5, start=0)
        for probes, intervals in (
            ({75:200,105:200}, ((75,80),(100,105))),
            ({75:0,105:200}, ((70,80),(100,105))),
            ({75:200,105:401}, ((75,80),(100,110))),
        ):
            with self.subTest(probes=probes):
                result = analyze_detailed_profile(dict(data, edge_probes=probes))
                self.assertTrue(result.width_available, result.reason)
                self.assertEqual(result.edge_angle_intervals, intervals)
                self.assertFalse(result.inferred_edges)
        data['scan_distances_cm'][8] = 0
        result = analyze_detailed_profile(dict(data, edge_probes={75:200,105:0}))
        self.assertFalse(result.width_available)
        self.assertEqual(result.edge_angle_intervals, ((75,80),))

    def test_inward_probes_do_not_close_an_edge_at_the_travel_limit(self):
        data = self.data([12]*11 + [84,84], [0]*5, start=0)
        data["edge_probes"] = {35:84, 45:12, 135:84}
        result = analyze_detailed_profile(data)
        self.assertIn("scan_limit_right", result.reason_codes)
        self.assertEqual(result.edge_angle_intervals, ((130,135),))
        self.assertFalse(result.width_available)
        for angles, side in (((30,90,150),"right"), ((150,90,30),"left")):
            result = analyze_geometry(data, ScanGeometry(angles,30))
            self.assertIn("scan_limit_"+side, result.reason_codes)
            self.assertNotIn(side, {edge.side for edge in result.boundaries})
            self.assertFalse(result.width_available)

    def test_outer_no_echo_is_a_search_interval_across_unknowns(self):
        # Approximate the reported 20 cm scene, keeping unshown rays unknown.
        data = self.data([0,0,0,22,21,21,20,21,21,22,0,0,0],
                         [23,0,0,0,0], mask=4097, fine_mask=30, start=125)
        for age in (0, 65535):
            result = analyze_detailed_profile(dict(data, profile_age_ms=age))
            self.assertFalse(result.width_available)
            self.assertEqual([(edge.side, edge.angle_interval) for edge in result.boundaries],
                             [("left", (125, 130))])
            self.assertEqual([(edge.side, edge.angle_interval, edge.inferred) for edge in result.edge_candidates],
                             [("right", (30, 60), True)])
        self.assertFalse(analyze_detailed_profile(dict(data, scan_no_return_mask=0)).edge_candidates)
        self.assertFalse(analyze_detailed_profile(dict(data, scan_pwm_fault=1)).edge_candidates)


if __name__ == '__main__':
    unittest.main()
