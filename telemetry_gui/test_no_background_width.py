"""Real acquisition/C wire fixtures, malformed evidence and native Qt labels."""
import math
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch
from PySide6.QtWidgets import QApplication
from common import wire
from dashboard import Dashboard
from sonar_profile import ANGLES, analyze_profile, analyze_targeted_profile

ROOT = Path(__file__).resolve().parents[1]


class NoBackgroundWidthTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        run = subprocess.run([str(ROOT/"tests/test_diagnostic_scan")],capture_output=True,text=True,check=True)
        cls.frames = [wire.decode_telemetry(bytes.fromhex(line.split()[1]))
                      for line in run.stdout.splitlines() if line.startswith("OPEN_SPACE_PACKET ")]

    def full_scan(self):
        values = [round(40/math.sin(math.radians(a))) if 4 <= i <= 8 else 0
                  for i,a in enumerate(ANGLES)]
        mask = sum(1 << i for i,v in enumerate(values) if not v)
        return values,mask

    def test_real_c_scan_retains_no_return_type_without_publishing_clearance(self):
        self.assertEqual(len(self.frames),2)
        d = dict(self.frames[0],profile_age_ms=0)
        self.assertEqual(d["feature_revision"],3)
        self.assertEqual(d["scan_no_return_mask"],sum(1 << i for i in (0,3,9,12)))
        self.assertEqual(d["fine_no_return_mask"],17)
        self.assertEqual(d["fine_distances_cm"],[0,40,40,40,0])
        a = analyze_targeted_profile(d)
        self.assertTrue(a.width_available)
        self.assertEqual(a.inferred_edges,("right","left"))
        self.assertLessEqual(abs(a.estimated_width_cm-d["apparent_width_cm"]),1)
        self.assertIn("Low confidence",a.confidence)
        for key in ("profile_valid","width_valid","left_clearance_cm","right_clearance_cm","running"):
            self.assertFalse(d[key],key)

    def test_real_c_malformed_echo_does_not_become_a_no_return_edge(self):
        d = dict(self.frames[1],profile_age_ms=0)
        self.assertFalse(d["scan_no_return_mask"] & (1 << 3))
        self.assertFalse(d["apparent_width_available"])
        self.assertFalse(analyze_targeted_profile(d).width_available)

    def test_full_scan_without_background_has_tentative_edge_brackets(self):
        values,mask = self.full_scan()
        a = analyze_profile(values,no_return_mask=mask)
        self.assertTrue(a.width_available)
        self.assertEqual(a.edge_angle_intervals,((60,70),(110,120)))
        self.assertEqual(a.inferred_edges,("right","left"))
        self.assertTrue(all(p.range_cm > 0 for p in a.points))
        self.assertAlmostEqual(a.estimated_width_cm,80*math.tan(math.radians(25)),delta=1)

    def test_one_isolated_no_return_or_an_unknown_slot_cannot_close_an_edge(self):
        values,mask = self.full_scan()
        for remove in (2,3,9,10):
            with self.subTest(remove=remove):
                a = analyze_profile(values,no_return_mask=mask & ~(1 << remove))
                self.assertFalse(a.width_available)
        self.assertFalse(analyze_profile(values).width_available)

    def test_all_missing_samples_do_not_invent_an_object(self):
        a = analyze_profile([0]*13,no_return_mask=(1 << 13)-1)
        self.assertFalse(a.width_available)
        self.assertIsNone(a.foreground)

    def test_constant_range_cluster_with_two_clean_boundaries_retains_tentative_span(self):
        # A finite target can give similar distances throughout its acoustic
        # detection window. This evidence brackets detection, not physical size.
        values = [0,0,0,0,100,100,100,100,100,0,0,0,0]
        mask = sum(1 << i for i,v in enumerate(values) if not v)
        a = analyze_profile(values,no_return_mask=mask)
        self.assertEqual(a.inferred_edges,("right","left"))
        self.assertTrue(a.nearly_equal_ranges)
        self.assertTrue(a.width_available)
        self.assertIsNotNone(a.estimated_width_cm)
        low,high = a.sampling_span_interval_cm
        self.assertLessEqual(low,a.estimated_width_cm)
        self.assertLessEqual(a.estimated_width_cm,high)
        self.assertIn("Low confidence",a.confidence)
        self.assertFalse(analyze_profile(values,no_return_mask=mask & ~(1 << 2)).width_available)
        self.assertFalse(analyze_profile([100]*13).width_available)

    def test_faulted_expired_and_unfinished_profiles_still_suppress_width(self):
        values,mask = self.full_scan()
        for flags in (dict(current=False),dict(age_ms=15001),dict(scanning=True),
                      dict(ready=False),dict(servo_pwm_status=3),dict(scan_pwm_fault=True)):
            with self.subTest(flags=flags):
                self.assertFalse(analyze_profile(values,no_return_mask=mask,**flags).width_available)

    def test_old_firmware_and_unknown_readings_cannot_supply_typed_evidence(self):
        d = dict(self.frames[0],profile_age_ms=0,feature_revision=2)
        self.assertFalse(analyze_targeted_profile(d).width_available)
        packet = wire.encode_telemetry(dict(source="pico",feature_revision=3,
            fine_start_deg=80,fine_distances_cm=[0,40,40,40,0],fine_no_return_mask=17))
        self.assertEqual(len(packet),135)
        raw = wire._unpack(wire.FULL_FIELDS,packet)
        self.assertEqual(raw["fine_0"],401)
        for change in (dict(feature_revision=2),dict(fine_0=402),dict(scan_0=511)):
            with self.assertRaises(ValueError):
                wire.decode_telemetry(wire._pack(wire.FULL_FIELDS,dict(raw,**change)))
        self.assertEqual(wire.encode_telemetry(wire.decode_telemetry(packet)),packet)

    def test_conflicting_or_malformed_masks_are_rejected(self):
        values,mask = self.full_scan()
        for bad in (-1,1 << 13,True,mask | (1 << 6)):
            self.assertFalse(analyze_profile(values,no_return_mask=bad).width_available)
        for data in (dict(feature_revision=2,scan_no_return_mask=1),
                     dict(feature_revision=3,scan_no_return_mask=1,scan_distances_cm=[40]*13)):
            with self.assertRaises(ValueError): wire.encode_telemetry(data)

    def test_native_dashboard_labels_inferred_width_and_no_return_samples(self):
        app = QApplication.instance() or QApplication([])
        with patch("dashboard.list_ports.comports",return_value=[]): window = Dashboard()
        window.timer.stop()
        try:
            d = dict(self.frames[0],profile_age_ms=0)
            now = time.monotonic()
            window.state.connection_changed(True,now)
            window.state.receive("heartbeat",dict(session_id=d["session_id"],sequence=1,status="online"),now)
            window.state.receive("telemetry",d,now)
            window.main_tabs.setCurrentIndex(1)
            window.tick()
            window.show()
            app.processEvents()
            self.assertIn("low confidence",window.values["profile_width"].text())
            self.assertIn("No in-range echo",window.values["fine_sample_0"].text())
            self.assertIn("No in-range echo",window.values["scan_30_cm"].text())
            window.source.setText("SYNTHETIC TEST · NO ROBOT I/O")
            with TemporaryDirectory() as folder:
                self.assertTrue(window.grab().save(str(Path(folder) / "no-background-preview.png")))
        finally:
            window.close()


if __name__ == "__main__": unittest.main()
