"""Real C acquisition/codec fixture and synthetic Qt checks, no robot access."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from pathlib import Path
import subprocess
import time
import unittest
from unittest.mock import patch
from PySide6.QtWidgets import QApplication
from common import wire
from dashboard import Dashboard, configure_font
from sonar_profile import coarse_scan, fine_points, scan_point_label

ROOT = Path(__file__).resolve().parents[1]


class TargetedScanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        configure_font(cls.app)
        suffix = ".exe" if os.name == "nt" else ""
        run = subprocess.run([str(ROOT/"tests"/("test_diagnostic_scan"+suffix))],
                             capture_output=True, text=True, check=True)
        cls.frames = [wire.decode_telemetry(bytes.fromhex(line.split()[1]))
                      for line in run.stdout.splitlines() if line.startswith("MEDIAN_PACKET ")]

    def test_real_c_frames_keep_coarse_and_fine_separate(self):
        self.assertEqual(len(self.frames), 3)
        for data in self.frames:
            self.assertTrue(coarse_scan(data))
            self.assertEqual(data["scan_progress"], 10)
            self.assertEqual([p.angle_deg for p in fine_points(data)], [30,35,40,45,50])
            self.assertEqual([p.range_cm for p in fine_points(data)], [29,30,31,32,33])
            self.assertEqual([scan_point_label(p,data) for p in fine_points(data)], ["F1","F2","F3","F4","F5"])
            self.assertFalse(data["running"] or data["width_valid"] or data["profile_valid"])

    def test_revision1_archive_is_explicitly_missing_fine_fields(self):
        packet = bytes.fromhex((ROOT/"tests/full_protocol_golden.hex").read_text())
        raw = wire._unpack(wire.FULL_FIELDS, packet)
        archive = wire._pack(wire.REV1_FIELDS, dict(raw,feature_revision=1))
        data = wire.decode_telemetry(archive)
        self.assertEqual(len(archive), 128)
        self.assertNotIn("fine_start_deg", data)
        self.assertEqual(fine_points(data), ())
        self.assertEqual(wire.encode_telemetry(data), archive)

    def test_fine_wire_rejects_reserved_values_lengths_and_padding(self):
        good = wire.encode_telemetry(dict(fine_start_deg=130,fine_distances_cm=[0,1,200,399,400]))
        self.assertEqual(len(good),135)
        raw = wire._unpack(wire.FULL_FIELDS,good)
        for change in (dict(fine_start_offset=102),dict(fine_start_offset=0),dict(fine_2=401),dict(feature_revision=1)):
            with self.assertRaises(ValueError): wire.decode_telemetry(wire._pack(wire.FULL_FIELDS,dict(raw,**change)))
        for pad in (8,16,32,64,128):
            with self.assertRaises(ValueError): wire.decode_telemetry(good[:-1]+bytes([good[-1]|pad]))
        for value in (True, 1.5, -1, 401):
            with self.assertRaises(ValueError): wire.encode_telemetry(dict(fine_start_deg=30,fine_distances_cm=[1,2,value,3,4]))

    def test_dashboard_stages_medians_localisation_and_render(self):
        with patch("dashboard.list_ports.comports",return_value=[]):
            window = Dashboard()
        window.timer.stop()
        try:
            data = dict(self.frames[0],profile_age_ms=0)
            now = time.monotonic()
            window.state.connection_changed(True,now)
            window.state.receive("heartbeat",dict(session_id=data["session_id"],sequence=1,status="online"),now)
            window.state.receive("telemetry",data,now)
            window.resize(1366,1000)
            window.show()
            window.main_tabs.setCurrentIndex(1)
            window.tick()
            self.app.processEvents()
            self.assertIn("30°–50°",window.values["fine_window"].text())
            self.assertIn("30°: 29 cm",window.values["fine_sample_0"].text())
            self.assertIn("30°",window.values["fine_location"].text())
            self.assertIn("10 / 10",window.values["scan_progress"].text())
            self.assertIn("STAGE 3",window.values["act"].text())
            self.assertFalse(window.scan_plot.analysis.width_available)
            self.assertEqual(len(window.scan_plot.fine_points),5)
            window.scan_plot.canvas.grab()
            hits = [point for _,point,_ in window.scan_plot.canvas._hits if point.index >= 13]
            self.assertEqual(len(hits),5)
            window.source.setText("SYNTHETIC C FRAME · NO PHYSICAL ROBOT")
            self.assertTrue(window.grab().save(str(ROOT/"validation/fine-scan-synthetic.png")))
            data.update(profile_ready=0,scan_status=2,scan_phase=2,running=1,nav_state=5,scan_progress=7)
            self.assertIn("STAGE 2",window.display_value("scan_status",2,data,True))
            data["fine_start_deg"] = 0
            self.assertIn("STAGE 1",window.display_value("scan_status",2,data,True))
        finally:
            window.manual.reset()
            window.close()


if __name__ == "__main__": unittest.main()
