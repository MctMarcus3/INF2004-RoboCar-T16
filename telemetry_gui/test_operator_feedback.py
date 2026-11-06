"""Passive sensor checks, scan outcomes and held values; no physical I/O."""
import unittest
from calibration_checks import RangeTrial, IrSurfaceTrial
from operator_requests import StoppedScanRequest, scan_blocker
from sensor_readouts import SensorReadouts


def sample(**changes):
    data=dict(session_id=1,sequence=1,version=3,source="pico",uptime_ms=10000,
        manual=0,running=0,motor_stopped=1,motion_busy=0,nav_state=0,
        diagnostic_scan=0,scan_status=4,servo_pwm_status=1,ultrasonic_enabled=1,
        scan_progress=18,profile_sequence=1,scan_valid_rays=13,scan_duration_ms=4800,
        range_valid=1,distance=23,range_age_ms=10,line_age_ms=5,motion_age_ms=5,
        l=0,r=1,line_state=2,code="NONE",valid=1,calibrated=1,
        left_speed=0,right_speed=0,left_count=17,right_count=127)
    data.update(changes)
    return data


class PassiveModelTests(unittest.TestCase):
    def test_held_cells_remain_numeric_during_13_second_gap(self):
        view=SensorReadouts()
        raw=sample()
        view.update(raw,10)
        self.assertEqual(view.reading("distance",11.3,True).value,23)
        self.assertFalse(view.reading("distance",11.3,True).current)
        self.assertIn("DELAYED",view.status("range",11.3,True))
        self.assertEqual(raw["range_age_ms"],10)
        self.assertIsNone(view.reading("distance",13.1,True))

    def test_invalid_echo_keeps_history_without_claiming_validity(self):
        view=SensorReadouts()
        view.update(sample(),10)
        view.update(sample(sequence=2,range_valid=0,distance=0),10.2)
        self.assertEqual(view.reading("distance",10.3,True).value,23)
        self.assertFalse(view.reading("distance",10.3,True).current)
        self.assertIn("INVALID",view.status("range",10.3,True))
        view.update(sample(session_id=2,range_valid=0),10.4)
        self.assertIsNone(view.reading("distance",10.4,True))

    def test_range_trial_counts_sensor_acquisitions_not_ui_ticks_or_republished_frames(self):
        trial=RangeTrial()
        trial.start(50,1,(1,10),10)
        for i in range(5):
            trial.update(sample(sequence=2,uptime_ms=10200,distance=49),10.2,10.2+i*.01,True)
        self.assertEqual(len(trial.samples),1)
        trial.update(sample(sequence=3,uptime_ms=10210,range_age_ms=20,distance=49),10.21,10.21,True)
        self.assertEqual(len(trial.samples),1)
        for i in range(9):
            trial.update(sample(sequence=4+i,uptime_ms=10400+i*200,distance=49),10.4+i*.2,10.4+i*.2,True)
        self.assertFalse(trial.active)
        self.assertEqual(trial.previous_result["samples"],10)
        self.assertEqual(trial.previous_result["error_cm"],-1)
        self.assertFalse(trial.previous_result["applied"])

    def test_failed_or_restarted_range_trial_retains_previous_result(self):
        trial=RangeTrial()
        trial.previous_result={"reference_cm":50,"median_cm":49}
        previous=dict(trial.previous_result)
        trial.start(50,1,None,10)
        for i in range(10):
            trial.update(sample(sequence=i,uptime_ms=10000+i*200,distance=30+i*4),10+i*.2,10+i*.2,True)
        self.assertIn("spread",trial.message)
        self.assertEqual(trial.previous_result,previous)
        trial.start(50,1,None,20)
        trial.update(sample(session_id=2),20,20,True)
        self.assertIn("restarted",trial.message)
        self.assertEqual(trial.previous_result,previous)
        trial.start(50,1,None,30)
        trial.update(sample(),30,39,True)
        self.assertIn("timed out",trial.message)
        self.assertEqual(trial.previous_result,previous)

    def test_ir_surface_results_check_each_sensor_and_boot_independently(self):
        trial=IrSurfaceTrial()
        trial.capture("WHITE",sample(l=0,r=0))
        result=trial.capture("BLACK",sample(l=1,r=0))
        self.assertIn("Left: PASS",result)
        self.assertIn("Right: NO CONTRAST",result)
        self.assertIn("fresh",trial.capture("BLACK",sample(line_age_ms=101)))
        result=trial.capture("BLACK",sample(session_id=2,l=1,r=1))
        self.assertIn("other surface",result)


class ScanFeedbackTests(unittest.TestCase):
    def test_short_clearance_does_not_block_a_stopped_diagnostic_scan(self):
        self.assertEqual(scan_blocker(sample(distance=23),True,.05),"")
        self.assertIn("0.5",scan_blocker(sample(),True,1.3))
        self.assertIn("permission",scan_blocker(sample(nav_state=9),True,.05))
        self.assertIn("PWM",scan_blocker(sample(servo_pwm_status=3),True,.05))

    def test_request_waits_for_new_robot_data_and_reports_completed_profile(self):
        request=StoppedScanRequest()
        request.queued(sample(),10,10)
        request.update(sample(),True,10,10.2)
        self.assertEqual(request.phase,"QUEUED")
        request.update(sample(scan_status=2,diagnostic_scan=1,scan_progress=2),True,10.3,10.3)
        self.assertEqual(request.phase,"SCANNING")
        self.assertIn("no feedback",request.message)
        request.update(sample(profile_sequence=2),True,15,15)
        self.assertEqual(request.phase,"COMPLETE")
        self.assertIsNone(request.pending)

    def test_scan_rejection_timeout_and_reboot_are_visible_without_retry(self):
        request=StoppedScanRequest()
        request.queued(sample(),10,10)
        request.diagnostic(dict(session_id=1,uptime_ms=10005,
            fields=dict(opcode=0,operation=1,outcome=3)))
        self.assertEqual(request.phase,"REJECTED")
        request.queued(sample(),10,10)
        request.update(sample(),True,10.1,13.1)
        self.assertEqual(request.phase,"TIMED OUT")
        self.assertIn("No automatic retry",request.message)
        request.queued(sample(),10,10)
        request.update(sample(session_id=2),True,11,11)
        self.assertIn("restarted",request.message)

    def test_settled_scan_can_complete_after_twenty_seconds_but_stays_bounded(self):
        request=StoppedScanRequest()
        request.queued(sample(),10,10)
        request.update(sample(scan_status=2,diagnostic_scan=1,scan_progress=1),True,10.3,10.3)
        request.update(sample(scan_status=2,diagnostic_scan=1,scan_progress=15),True,35,35)
        self.assertEqual(request.phase,"SCANNING")
        request.update(sample(profile_sequence=2),True,38,38)
        self.assertEqual(request.phase,"COMPLETE")
        request.queued(sample(),50,50)
        request.update(sample(scan_status=2,diagnostic_scan=1),True,50.2,50.2)
        request.update(sample(scan_status=2,diagnostic_scan=1),True,91,91)
        self.assertEqual(request.phase,"TIMED OUT")
        self.assertIn("40 seconds",request.message)


if __name__ == '__main__':
    unittest.main()
