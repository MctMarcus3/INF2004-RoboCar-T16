import subprocess
import sys
import os
import time
from pathlib import Path
import unittest
from unittest.mock import patch
os.environ.setdefault("QT_QPA_PLATFORM","offscreen")

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT/"tools"))
import debug_protocol as wire
import robot_protocol
from capture_body_scan import BodyCapture
from operator_requests import scan_blocker
from manual_controls import ManualSession


def ray(index, cm=100, sequence=None):
    fields=dict(run=1,index=index,target_ddeg=-100+50*index,left_mm=13-6*index,
                right_mm=-13+6*index,heading_cd=35999,packed_cm=cm,
                valid_samples=0 if cm==401 else 3,attempts=5 if cm==401 else 3)
    return wire.decode_diagnostic(wire.encode_diagnostic(13,fields,session_id=123,
        sequence=index+1 if sequence is None else sequence))


def status(phase=6,sequence=10):
    fields=dict(mode=1,phase=phase,reason=1 if phase==7 else 0,run=1,index=5,
                expected_rays=5,track_mm=145,span_ddeg=100,elapsed_ms=10000)
    return wire.decode_diagnostic(wire.encode_diagnostic(14,fields,session_id=123,sequence=sequence))


class BodyScanTests(unittest.TestCase):
    def test_c_python_exact_body_vectors(self):
        run=subprocess.run([str(ROOT/"tests/test_robot_diagnostics"),"--body-vectors"],
                           capture_output=True,text=True,check=True)
        values=[wire.decode_diagnostic(bytes.fromhex(line)) for line in run.stdout.splitlines()]
        self.assertEqual([v["kind"] for v in values],[13,13,13,14,14])
        self.assertEqual(values[0]["fields"]["range_state"],"no_return")
        self.assertEqual(values[1]["fields"]["range_state"],"valid")
        self.assertEqual(values[2]["fields"]["range_state"],"unknown")
        for item in values:
            fields={name:item["fields"][name] for name,*_ in wire.SCHEMAS[item["kind"]][2]}
            expected=wire.encode_diagnostic(item["kind"],fields,session_id=item["session_id"],
                sequence=item["sequence"],uptime_ms=item["uptime_ms"],severity=item["severity"])
            self.assertEqual(wire.decode_diagnostic(expected),item)

    def test_typed_no_return_requires_five_clean_attempts(self):
        record=ray(0,401)
        fields={name:record["fields"][name] for name,*_ in wire.SCHEMAS[13][2]}
        for patch in (dict(attempts=4),dict(valid_samples=1)):
            with self.assertRaises(ValueError): wire.encode_diagnostic(13,dict(fields,**patch))

    def test_complete_capture_still_has_no_calibrated_width(self):
        capture=BodyCapture()
        for i in range(5): self.assertTrue(capture.receive(ray(i)))
        self.assertTrue(capture.receive(status()))
        summary=capture.summary()
        self.assertTrue(summary["complete"])
        self.assertIsNone(summary["physical_width_cm"])
        self.assertFalse(summary["physical_width_valid"])
        self.assertFalse(summary["physical_direction_calibrated"])
        self.assertNotEqual(summary["rays"][0]["encoder_yaw_deg_provisional"],-10)

    def test_missing_rays_abort_and_reboot_never_complete(self):
        capture=BodyCapture(); capture.receive(ray(0)); capture.receive(status())
        self.assertFalse(capture.summary()["complete"])
        capture.receive(status(7,11)); self.assertIn("aborted",capture.failure)
        capture=BodyCapture(); capture.receive(ray(0))
        changed=dict(ray(1),session_id=456)
        self.assertFalse(capture.receive(changed)); self.assertIn("rebooted",capture.failure)

    def test_replay_ignored_and_wrapping_sequences_work(self):
        capture=BodyCapture(); self.assertTrue(capture.receive(ray(0,sequence=65535)))
        self.assertFalse(capture.receive(ray(0,sequence=65535)))
        self.assertTrue(capture.receive(ray(1,sequence=0)))
        self.assertEqual(len(capture.rays),2)

    def test_body_image_is_identified_and_head_scans_blocked(self):
        data=robot_protocol.decode_telemetry(robot_protocol.encode_telemetry(dict(
            source="pico",session_id=123,feature_revision=3,nav_state=15,range_valid=1,
            distance=100,motor_stopped=1,ultrasonic_enabled=1,servo_pwm_status=1)))
        self.assertEqual(data["state"],"BODY_SCAN")
        self.assertIn("GP20",scan_blocker(data,True))
        class State:
            connected=True; received_at=1; data={"source":"pico","nav_state":15}
            def robot_status(self,now): return "ONLINE"
        self.assertFalse(ManualSession.capable(State(),1))

    def test_actual_c_body_mode_telemetry(self):
        run=subprocess.run([str(ROOT/"tests/test_body_scan_local"),"--telemetry"],
                           capture_output=True,text=True,check=True)
        frames=[robot_protocol.decode_telemetry(bytes.fromhex(line)) for line in run.stdout.splitlines()]
        self.assertEqual([v["nav_state"] for v in frames],[15,15])
        self.assertEqual([v["running"] for v in frames],[0,1])
        self.assertTrue(all(v["scan_angle_deg"]==90 and not v["manual_test_enabled"] for v in frames))

    def test_dashboard_body_labels_do_not_offer_manual_or_head_motion(self):
        from PySide6.QtWidgets import QApplication
        from dashboard import Dashboard
        app=QApplication.instance() or QApplication([])
        run=subprocess.run([str(ROOT/"tests/test_body_scan_local"),"--telemetry"],
                           capture_output=True,text=True,check=True)
        data=robot_protocol.decode_telemetry(bytes.fromhex(run.stdout.splitlines()[0]))
        with patch("dashboard.list_ports.comports",return_value=[]): window=Dashboard()
        window.timer.stop()
        try:
            now=time.monotonic()
            window.state.connection_changed(True,now)
            window.state.receive("heartbeat",dict(session_id=123,sequence=1,status="online"),now)
            window.state.receive("telemetry",data,now)
            fields=dict(status(0)["fields"],index=0,run=0)
            window._body_scan_snapshot=(123,now,fields)
            window.tick()
            self.assertIn("BODY-TURN SCAN",window.source.text())
            self.assertIn("Short wheel-turn test",window.width_summary.text())
            self.assertIn("WAIT",window.width_summary.text())
            self.assertFalse(window.scan_button.isEnabled())
            self.assertFalse(window.manual_start.isEnabled())
            self.assertFalse(window.manual_stop_button.isEnabled())
            self.assertIn("GP21",window.manual_stop_button.text())
            self.assertIsNone(window.client)
            window._body_scan_snapshot=(456,now,fields)
            window.tick()
            self.assertIn("waiting for current",window.width_summary.text())
            app.processEvents()
        finally: window.close()


if __name__=="__main__": unittest.main()
