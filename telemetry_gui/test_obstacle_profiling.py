"""Stage 3 geometry, real C fixtures and synthetic Qt; no robot I/O."""
import math
import os
os.environ.setdefault("QT_QPA_PLATFORM","offscreen")
from pathlib import Path
import subprocess
import time
import unittest
from unittest.mock import patch
from PySide6.QtWidgets import QApplication
from common import wire
from dashboard import Dashboard, configure_font
from sonar_profile import analyze_targeted_profile

ROOT = Path(__file__).resolve().parents[1]


class ObstacleProfilingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        configure_font(cls.app)
        run = subprocess.run([str(ROOT/"tests"/("test_diagnostic_scan"+(".exe" if os.name=="nt" else "")))],
                             capture_output=True,text=True,check=True)
        cls.frames = [wire.decode_telemetry(bytes.fromhex(line.split()[1]))
                      for line in run.stdout.splitlines() if line.startswith("PROFILE_PACKET ")]
        for d in cls.frames: d["profile_age_ms"] = 0
        cls.refined = [wire.decode_telemetry(bytes.fromhex(line.split()[1]))
                       for line in run.stdout.splitlines() if line.startswith("REFINED_PACKET ")]
        for d in cls.refined: d["profile_age_ms"] = 0

    def test_actual_c_acquisition_profile_encode_and_pc_geometry_agree(self):
        self.assertEqual(len(self.frames),3)
        d=self.frames[0]
        p=analyze_targeted_profile(d)
        self.assertTrue(p.current and p.width_available and d["apparent_width_available"])
        self.assertLessEqual(abs(p.estimated_width_cm-d["apparent_width_cm"]),1)
        self.assertEqual(p.edge_angle_intervals,((80,85),(95,100)))
        self.assertEqual((d["closest_angle_deg"],d["closest_distance_cm"]),(90,40))
        self.assertFalse(d["running"] or d["width_valid"] or d["profile_valid"])
        self.assertLess(p.sampling_span_interval_cm[0],p.estimated_width_cm)
        self.assertGreater(p.sampling_span_interval_cm[1],p.estimated_width_cm)

    def test_missing_fine_echo_is_not_a_background_edge(self):
        d=self.frames[1]
        p=analyze_targeted_profile(d)
        self.assertFalse(p.width_available or d["apparent_width_available"])
        self.assertIn("missing_neighbour_right",p.reason_codes)
        self.assertEqual(d["closest_distance_cm"],40)

    def test_actual_c_recenter_fault_rejects_the_completed_width(self):
        d=self.frames[2]
        self.assertTrue(d["scan_pwm_fault"])
        self.assertFalse(d["apparent_width_available"])
        self.assertEqual(d["scan_status"],4)
        self.assertFalse(analyze_targeted_profile(d).width_available)

    def test_uploaded_wide_box_log_does_not_invent_the_missing_edge(self):
        d=dict(self.frames[0],scan_distances_cm=[25,0,0,23,0,0,23,0,0,24,0,0,83],
               fine_distances_cm=[23,23,23,23,24],closest_distance_cm=23,apparent_width_available=0)
        p=analyze_targeted_profile(d)
        self.assertFalse(p.width_available)
        self.assertIn("no_background_right",p.reason_codes)
        self.assertIsNotNone(p.observed_span_cm)

    def test_actual_c_follow_up_uses_measured_brackets_and_preserves_invalid_holes(self):
        complete, missing = self.refined
        p = analyze_targeted_profile(complete)
        self.assertEqual(complete["scan_progress"], 16)
        self.assertTrue(complete["apparent_width_available"] and p.width_available)
        self.assertEqual(p.edge_angle_intervals, ((40, 50), (120, 130)))
        self.assertLessEqual(abs(complete["apparent_width_cm"] - p.estimated_width_cm), 1)
        self.assertFalse(complete["running"] or complete["profile_valid"] or complete["width_valid"])
        unresolved = analyze_targeted_profile(missing)
        self.assertFalse(missing["apparent_width_available"] or unresolved.width_available)
        self.assertIn("missing_neighbour_right", unresolved.reason_codes)
        self.assertEqual([(edge.side, edge.angle_interval) for edge in unresolved.edge_candidates],
                         [("right", (40, 60))])
        self.assertFalse(analyze_targeted_profile(missing, current=False).edge_candidates)

    def test_invalid_fine_replaces_an_older_duplicate_coarse_reading(self):
        d=dict(self.frames[0],fine_distances_cm=[150,40,0,40,150])
        p=analyze_targeted_profile(d)
        self.assertFalse(p.width_available)
        self.assertNotIn(90,[q.angle_deg for q in p.points])

    def test_coarse_edge_brackets_make_a_wider_sampling_interval(self):
        narrow=analyze_targeted_profile(self.frames[0])
        wide=analyze_targeted_profile(dict(self.frames[0],fine_distances_cm=[41,40,40,40,41]))
        self.assertTrue(wide.width_available)
        self.assertEqual(wide.edge_angle_intervals,((60,80),(100,120)))
        self.assertGreater(wide.sampling_span_interval_cm[1]-wide.sampling_span_interval_cm[0],
                           narrow.sampling_span_interval_cm[1]-narrow.sampling_span_interval_cm[0])

    def test_staleness_scanning_and_signal_faults_suppress_current_estimates(self):
        for change in (dict(profile_age_ms=15001),dict(profile_ready=0,scan_status=2),
                       dict(scan_pwm_fault=1),dict(servo_pwm_status=2)):
            with self.subTest(change=change):
                p=analyze_targeted_profile(dict(self.frames[0],**change))
                self.assertFalse(p.current or p.width_available)

    def test_narrow_target_reference_at_sixty_ranges(self):
        for depth in range(5,301,5):
            d=dict(self.frames[0],fine_distances_cm=[400,depth,depth,depth,400],
                   scan_distances_cm=[400,0,0,400,0,0,depth,0,0,400,0,0,400])
            p=analyze_targeted_profile(d)
            self.assertTrue(p.width_available)
            expected=2*depth*math.sin(math.radians(85))*math.tan(math.radians(7.5))
            self.assertAlmostEqual(p.estimated_width_cm,expected,places=8)

    def test_dashboard_stage_three_summary_and_width_dimension(self):
        with patch("dashboard.list_ports.comports",return_value=[]): window=Dashboard()
        window.timer.stop()
        try:
            d=self.frames[0]
            now=time.monotonic()
            window.state.connection_changed(True,now)
            window.state.receive("heartbeat",dict(session_id=d["session_id"],sequence=1,status="online"),now)
            window.state.receive("telemetry",d,now)
            window.resize(1366,1000)
            window.show()
            window.main_tabs.setCurrentIndex(1)
            window.tick()
            self.app.processEvents()
            self.assertIn("location + width",window.values["profiling_status"].text())
            self.assertIn("90°",window.values["profile_location"].text())
            self.assertIn("40 cm",window.values["profile_location"].text())
            self.assertIn("y 40.0",window.values["profile_position"].text())
            self.assertIn("uncalibrated",window.values["profile_width"].text())
            self.assertIn("7.0",window.values["profile_width_bracket"].text())
            window.scan_plot.canvas.grab()
            self.assertTrue(any("Est. width" in s for s in window.scan_plot.canvas._dimension_labels))
            window.source.setText("SYNTHETIC STAGE 3 · NO PHYSICAL ROBOT")
            self.assertTrue(window.grab().save(str(ROOT/"validation/profiling-synthetic.png")))
            window.state.receive("telemetry",self.frames[1],time.monotonic())
            window.tick()
            self.assertIn("Unresolved",window.values["profile_width"].text())
            self.assertIn("40 cm",window.values["profile_location"].text())
            detailed=dict(self.frames[0],sequence=28,scan_targeted=0,scan_progress=18,
                scan_distances_cm=[150,150,150,150,50,50,50,50,50,150,150,150,150],
                fine_start_deg=55, fine_distances_cm=[150,150,50,0,50])
            window.state.receive("telemetry",detailed,time.monotonic())
            window.tick()
            self.assertIn("original grid", window.values["profile_width"].text())
            self.assertIn("60–70°", window.values["profile_right_edge"].text())
            self.assertIn("110–120°", window.values["profile_left_edge"].text())
            window.state.receive("telemetry", self.refined[1], time.monotonic())
            window.tick()
            self.assertIn("40–60° · Possible", window.values["profile_right_edge"].text())
            self.assertIn("120–130° · Observed", window.values["profile_left_edge"].text())
            self.assertIn("Unresolved", window.values["profile_width"].text())
            window.scan_plot.canvas.grab()
        finally:
            window.manual.reset()
            window.close()


if __name__=="__main__": unittest.main()
