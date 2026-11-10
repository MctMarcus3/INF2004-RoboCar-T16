"""Analytic synthetic geometry and desktop-only calibration workflow checks."""
from dataclasses import replace
import math
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from pathlib import Path
import random
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from scan_geometry import ScanGeometry, BeamSample, analyze_geometry, fit_beam


def scene(geometry, width=15, distance=35, beam=8, probes=()):
    """Independent bistatic paths to a square face/corner, with angular gating."""
    def read(command):
        head = geometry.angle(command)
        t = math.radians(head)
        ox, oy = geometry.origin(head)
        bearings = [math.degrees(math.atan2(distance-oy, x-ox)) for x in (width/2, -width/2)]
        if head < min(bearings)-beam or head > max(bearings)+beam:
            return 0
        x = min(width/2, max(-width/2, ox+(distance-oy)/math.tan(t)))
        ux, uy = math.sin(t), -math.cos(t)
        half = geometry.spacing_mm/20
        tx, ty = ox+half*ux, oy+half*uy
        rx, ry = ox-half*ux, oy-half*uy
        return (math.hypot(x-tx, distance-ty)+math.hypot(x-rx, distance-ry))/2
    coarse = [read(a) for a in range(30,151,10)]
    fine = [read(a) for a in (80,85,90,95,100)]
    return dict(feature_revision=3, profile_ready=1, profile_age_ms=0, scan_status=4,
        ultrasonic_enabled=1, scan_distances_cm=coarse, scan_no_return_mask=sum(1<<i for i,v in enumerate(coarse) if v==0),
        fine_start_deg=80, fine_distances_cm=fine, fine_no_return_mask=sum(1<<i for i,v in enumerate(fine) if v==0),
        edge_probes={a: read(a) or 401 for a in probes},
        servo_pwm_status=1, scan_pwm_fault=0, motor_stopped=1, source="pico", session_id=1, _packet_elapsed_ms=0)

def repeated_20_cm_scans():
    rng = random.Random(16)
    geometry = ScanGeometry((30,90,150), 30)
    probes = (55,65,115,125)
    reference = scene(geometry, width=20, distance=20, probes=probes)
    fitted = fit_beam(reference, geometry, 20, 20)
    for width in (20, 15):
        scans = []
        for index in range(10):
            data = scene(geometry, width=width, distance=20, probes=probes)
            for field in ("scan_distances_cm", "fine_distances_cm"):
                data[field] = [round(value+rng.uniform(-.45,.45)) if value else 0
                               for value in data[field]]
            data["edge_probes"] = {
                a: round(value+rng.uniform(-.45,.45)) if value < 401 else value
                for a,value in data["edge_probes"].items()
            }
            if index == 9:
                # Simulate an ambiguous left exterior instead of manufacturing an edge.
                data["scan_no_return_mask"] &= 0x1f
                data["edge_probes"] = {a:v for a,v in data["edge_probes"].items() if a < 90 or v < 401}
            scans.append(analyze_geometry(data, fitted))
        yield width, scans


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.geometry = ScanGeometry((30,90,150), 30)

    def test_physical_mapping_and_reversed_head(self):
        g = ScanGeometry((60,90,120), 30)
        self.assertEqual([g.angle(a) for a in (30,60,90,120,150)], [60,75,90,105,120])
        reverse = ScanGeometry((150,90,30),30)
        result = analyze_geometry(scene(reverse),reverse)
        self.assertEqual([p.angle_deg for p in result.points], sorted(p.angle_deg for p in result.points))
        with self.assertRaises(ValueError): g.angle(10)

    def test_bistatic_axis_and_pivot_offset(self):
        g = ScanGeometry((30,90,150),30,20,5)
        p = g.axis_point(6,90,math.sqrt(35**2+1.5**2))
        self.assertAlmostEqual(p.right_cm,.5)
        self.assertAlmostEqual(p.forward_cm,37)
        self.assertIsNone(g.axis_point(6,90,1))

    def test_fit_does_not_count_as_independent_validation(self):
        data = scene(self.geometry)
        self.assertFalse(analyze_geometry(data,self.geometry).width_available)
        g = fit_beam(data,self.geometry,15,35)
        result = analyze_geometry(data,g)
        self.assertTrue(result.width_available, result.reason)
        self.assertAlmostEqual(result.estimated_width_cm,15,places=2)
        low,high = result.sampling_span_interval_cm
        self.assertLess(low,15)
        self.assertGreater(high,15)
        self.assertIn("conditional",result.calibration_label)
        self.assertEqual(result.inferred_edges,("right","left"))
        # Held-out width: only containment is supported by the angular bracket.
        other = analyze_geometry(scene(g,width=20),g)
        self.assertTrue(other.width_available,other.reason)
        low,high = other.sampling_span_interval_cm
        self.assertLessEqual(low,20)
        self.assertGreaterEqual(high,20)

    def test_no_beam_extrapolation(self):
        g = fit_beam(scene(self.geometry),self.geometry,15,35)
        self.assertFalse(analyze_geometry(scene(g,distance=60),g).width_available)
        self.assertIsNone(g.beam_at(60))
        g = replace(g,beam_samples=(BeamSample(35,8,10,2),BeamSample(60,10,12,3)))
        self.assertAlmostEqual(g.beam_at(47.5).right_deg,9)
        self.assertEqual(g.beam_at(47.5).uncertainty_deg,3)

    def test_20cm_reference_can_use_later_edge_probes(self):
        data = scene(self.geometry, width=20, distance=20)
        data["scan_no_return_mask"] = 0
        with self.assertRaises(ValueError):
            fit_beam(data, self.geometry, 20, 20)
        data["edge_probes"] = {55: 80, 125: 80}
        fitted = fit_beam(data, self.geometry, 20, 20)
        result = analyze_geometry(data, fitted)
        self.assertAlmostEqual(result.estimated_width_cm, 20, places=2)
        self.assertEqual({p.angle_deg for p in result.points if p.index >= 18}, {55, 125})
        independent = analyze_geometry(scene(fitted, width=15, distance=20), fitted)
        low, high = independent.sampling_span_interval_cm
        self.assertLessEqual(low, 15)
        self.assertGreaterEqual(high, 15)

    def test_truncated_scene_and_unknowns_remain_unresolved(self):
        data = scene(self.geometry)
        data.update(scan_distances_cm=[35]*13, scan_no_return_mask=0)
        with self.assertRaises(ValueError): fit_beam(data,self.geometry,15,35)
        data = scene(self.geometry)
        g = fit_beam(data,self.geometry,15,35)
        data["scan_no_return_mask"] = 0
        result = analyze_geometry(data,g)
        self.assertFalse(result.width_available)
        self.assertTrue(any(c.startswith("missing_neighbour") for c in result.reason_codes))

    def test_repeatability_with_20cm_reference_and_second_width(self):
        for width, scans in repeated_20_cm_scans():
            for scan in scans[:-1]:
                self.assertTrue(scan.width_available, scan.reason)
                lower, upper = scan.sampling_span_interval_cm
                self.assertLessEqual(lower, width)
                self.assertGreaterEqual(upper, width)
            self.assertFalse(scans[-1].width_available)
            self.assertIn("missing_neighbour_left", scans[-1].reason_codes)

    def test_staleness_faults_and_busy_scan_suppress_fit(self):
        data = scene(self.geometry)
        g = fit_beam(data,self.geometry,15,35)
        for changes in (dict(profile_age_ms=16000),dict(scan_pwm_fault=1),dict(servo_pwm_status=3),
                        dict(diagnostic_scan=1),dict(profile_ready=0),dict(ultrasonic_enabled=0),
                        dict(fine_no_return_mask=31)):
            with self.subTest(changes=changes):
                bad = dict(data,**changes)
                self.assertFalse(analyze_geometry(bad,g).width_available)
                with self.assertRaises(ValueError): fit_beam(bad,g,15,35)

    def test_reference_range_mismatch_rejected(self):
        with self.assertRaises(ValueError): fit_beam(scene(self.geometry),self.geometry,15,70)

    def test_targeted_scan_still_requires_fine_evidence(self):
        data = scene(self.geometry)
        g = fit_beam(data,self.geometry,15,35)
        data.update(scan_targeted=1, fine_distances_cm=[0]*5, fine_no_return_mask=0)
        result = analyze_geometry(data,g)
        self.assertFalse(result.width_available)
        self.assertIn("insufficient_fine_returns",result.reason_codes)
        with self.assertRaises(ValueError): fit_beam(data,g,15,35)

    def test_profile_roundtrip_and_invalid_measurements(self):
        g = fit_beam(scene(self.geometry),self.geometry,15,35)
        self.assertEqual(ScanGeometry.loads(g.dumps()),g)
        for angles in ((0,0,0),(90,90,150),(30,150,90),(30,float("nan"),150)):
            with self.assertRaises(ValueError): ScanGeometry(angles,30)
        with self.assertRaises(ValueError): ScanGeometry((30,90,150),0)
        with self.assertRaises(ValueError): ScanGeometry((30,90,150),30,beam_samples=(BeamSample(50,10,10,2),BeamSample(30,10,10,2)))

    def test_geometry_edits_discard_fit_and_no_io_on_open_apply_load(self):
        from PySide6.QtWidgets import QApplication
        from scan_geometry_panel import ScanGeometryPanel
        app = QApplication.instance() or QApplication([])
        calls = []
        data = scene(self.geometry)
        dashboard = SimpleNamespace(usb_busy=False,scan_plot=SimpleNamespace(geometry=None),
            usb_job=lambda *a,**k:calls.append((a,k)))
        dialog = SimpleNamespace(dashboard=dashboard,current=lambda:(data,True),passive_readiness=lambda *a:"")
        panel = ScanGeometryPanel(dialog)
        self.assertEqual((panel.width.value(), panel.distance.value()), (20, 20))
        panel.width.setValue(15)
        panel.distance.setValue(35)
        for f,v in zip(panel.angles,(30,90,150)): f.setValue(v)
        panel.spacing.setValue(30)
        panel.apply_geometry()
        self.assertEqual(calls,[])
        panel.fit()
        self.assertEqual(len(dashboard.scan_plot.geometry.beam_samples),1)
        panel.forward.setValue(1)
        panel.fit()
        self.assertIn("Apply",panel.message.text())
        panel.apply_geometry()
        self.assertEqual(dashboard.scan_plot.geometry.beam_samples,())
        with TemporaryDirectory() as folder:
            path = Path(folder) / "synthetic-geometry.json"
            path.write_text(self.geometry.dumps(), encoding="utf-8")
            with patch("scan_geometry_panel.QFileDialog.getOpenFileName",return_value=(str(path),"")):
                panel.load_profile()
        self.assertEqual(calls,[])
        panel.hold(30)
        self.assertEqual(calls[0][0],(b"ROBOPAN 30\n",b"ROBOPAN"))
        panel.resize(780,850)
        panel.message.setText("SYNTHETIC TEST · NO ROBOT IO")
        panel.show()
        app.processEvents()
        self.assertFalse(panel.grab().isNull())
        panel.close()

    def test_calibrated_plot_uses_model_points(self):
        from PySide6.QtWidgets import QApplication
        from obstacle_view import ObstacleView
        app = QApplication.instance() or QApplication([])
        view = ObstacleView()
        g = fit_beam(scene(self.geometry),self.geometry,15,35)
        view.geometry = g
        view.set_profile(scene(g),True)
        self.assertTrue(view.analysis.width_available)
        self.assertIn("measured model",view.summary.text())
        view.resize(1100,800)
        view.summary.setText("SYNTHETIC TEST · NO ROBOT IO · " + view.summary.text())
        view.show()
        app.processEvents()
        self.assertFalse(view.grab().isNull())
        view.close()

    def test_dashboard_model_does_not_upgrade_robot_validity(self):
        from PySide6.QtWidgets import QApplication
        from dashboard import Dashboard
        from test_sensor_workflows import feature_data
        app = QApplication.instance() or QApplication([])
        with patch("dashboard.list_ports.comports", return_value=[]):
            w = Dashboard()
        w.timer.stop()
        feature_data(w)
        data = scene(self.geometry)
        w.state.data.update(data, closest_distance_cm=35, closest_angle_deg=90,
                            width_valid=0, profile_valid=0, apparent_width_available=0)
        w.scan_plot.geometry = fit_beam(data,self.geometry,15,35)
        w.tick()
        self.assertIn("measured model",w.width_summary.text())
        self.assertIn("Conditional",w.values["physical_object_width"].text())
        self.assertFalse(w.state.data["width_valid"])
        self.assertFalse(w.state.data["profile_valid"])
        w.client.publish.assert_not_called()
        w.client = None
        w.close()

    def test_usb_initial_selection_requires_one_identified_pico(self):
        from PySide6.QtWidgets import QApplication
        from dashboard import Dashboard
        app = QApplication.instance() or QApplication([])
        debug = SimpleNamespace(device="/dev/cu.debug-console",vid=None)
        radio = SimpleNamespace(device="/dev/cu.Bluetooth-Incoming-Port",vid=None)
        pico = SimpleNamespace(device="/dev/cu.usbmodemMTK3PICO1",vid=0x2e8a)
        for ports, expected in (([debug,radio,pico],pico.device),([debug,radio],""),
                                ([pico,SimpleNamespace(device="/dev/cu.usbmodemOther",vid=0x2e8a)],"")):
            with self.subTest(ports=ports), patch("dashboard.list_ports.comports",return_value=ports):
                w = Dashboard()
                w.timer.stop()
                self.assertEqual(w.serial_port.currentText(),expected)
                # Explicit choices survive refresh, including a typed path.
                w.serial_port.setCurrentText("/dev/cu.operator-choice")
                w.refresh_ports()
                self.assertEqual(w.serial_port.currentText(),"/dev/cu.operator-choice")
                w.close()


if __name__ == "__main__":
    unittest.main()
