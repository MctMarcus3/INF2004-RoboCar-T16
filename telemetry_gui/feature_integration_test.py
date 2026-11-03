"""New feature commands through an isolated broker and a synthetic PC fixture.

No LAN broker, robot, USB port, physical sensor or actuator is accessed. A Pico
source flag only exercises GUI safety gating against deliberately synthetic data.
"""
from datetime import datetime, timezone
import hashlib
import json
import math
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from pathlib import Path
import queue
import socket
import subprocess
import tempfile
import time
from unittest.mock import patch

from PySide6.QtWidgets import QApplication
from common import Settings, new_client, wire
from dashboard import Dashboard, configure_font
from test_telemetry import sample_data

ROOT = Path(__file__).resolve().parents[1]
GUI = Path(__file__).resolve().parent


def main():
    golden_path = ROOT / "tests/full_protocol_golden.hex"
    golden = bytes.fromhex(golden_path.read_text(encoding="utf-8").strip())
    c_fixture = wire.decode_telemetry(golden)
    assert len(golden) == wire.FULL_BYTES == 135 and c_fixture["feature_revision"] == 2
    assert c_fixture["left_speed"] == -12.3 and c_fixture["right_speed"] == 99.9
    results = []
    def passed(message):
        results.append(message)
        print("PASS:",message,flush=True)
    passed("Actual C 135-byte golden vector decodes with signed speeds and the feature revision")
    with socket.socket() as probe:
        probe.bind(("127.0.0.1",0))
        port = probe.getsockname()[1]
    with tempfile.TemporaryDirectory(prefix="features-integration-",dir=GUI) as folder:
        config = Path(folder)/"mosquitto.conf"
        config.write_text(f"listener {port} 127.0.0.1\nallow_anonymous true\npersistence false\n",encoding="utf-8")
        broker = subprocess.Popen([r"C:\Program Files\mosquitto\mosquitto.exe","-c",str(config)],
            stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,
            creationflags=subprocess.CREATE_NO_WINDOW if os.name=="nt" else 0)
        app = QApplication.instance() or QApplication([])
        configure_font(app)
        with patch("dashboard.list_ports.comports",return_value=[]):
            window = Dashboard()
        # Faster observation of one-shot fixtures does not change firmware or
        # production GUI sensor-age limits; independent tests cover expiration.
        window.timer.start(20)
        window.show()
        settings = Settings(host="127.0.0.1",port=port,
            telemetry_topic="isolated/features/telemetry",heartbeat_topic="isolated/features/heartbeat",
            command_topic="isolated/features/command")
        fixture = new_client(settings,"feature-fixture")
        pending = queue.SimpleQueue()
        commands = []
        started = time.monotonic()
        sequence = 0
        next_publish = 0
        stream = True
        acknowledge_settings = True
        ranges = [round(40/math.sin(math.radians(30+10*i))) if 4<=i<=8 else 120 for i in range(13)]
        data = sample_data(source="pico",manual_test_enabled=1,session_id=1234,
            nav_state=0,running=0,manual=0,action="STOP",motor_stopped=1,motion_busy=0,safety_stop=1,
            diagnostic_scan=0,profile_ready=1,profile_valid=0,scan_status=4,scan_valid_rays=13,
            scan_phase=0,scan_distances_cm=ranges,apparent_width_available=1,
            feature_revision=2,auto_scan_enabled=0,auto_scan_period_ms=2000,auto_scan_state=0,
            scan_duration_ms=0,scan_elapsed_ms=0,scan_progress=18,servo_pwm_status=1,servo_pulse_us=1444,
            imu_calibration_status=0,imu_calibration_progress=0,imu_calibration_sequence=0,
            imu_calibration_retained=1,imu_calibration_reason=0,
            imu_calibration_bias_x=5,imu_calibration_bias_y=-8,imu_calibration_bias_z=2,
            manual_result_valid=0,wifi_connected=1,mqtt_connected=1,wifi_phase=3,ip_addr=0xc0a81249)
        def message(client,userdata,msg):
            assert not msg.retain
            pending.put(wire.decode_command(bytes(msg.payload)))
        fixture.on_connect = lambda c,u,f,r,p: c.subscribe(settings.command_topic)
        fixture.on_message = message
        def pump():
            nonlocal sequence,next_publish
            now = time.monotonic()
            while not pending.empty():
                command = pending.get_nowait()
                commands.append(command)
                if command["command"] == "SET_AUTO_SCAN" and acknowledge_settings:
                    data.update(auto_scan_enabled=int(command["enabled"]),auto_scan_period_ms=command["period_ms"],
                                auto_scan_state=1 if command["enabled"] else 0)
                elif command["command"] == "CALIBRATE_IMU":
                    data.update(imu_calibration_status=1,imu_calibration_progress=0,
                                imu_calibration_sequence=(data["imu_calibration_sequence"]+1)&65535)
            if stream and fixture.is_connected() and now >= next_publish:
                uptime = int((now-started)*1000)+10000
                data.update(uptime_ms=uptime,sequence=sequence,imu_age_ms=5,range_age_ms=10,line_age_ms=5,motion_age_ms=5)
                fixture.publish(settings.telemetry_topic,wire.encode_telemetry(data),retain=False)
                fixture.publish(settings.heartbeat_topic,wire.encode_heartbeat(1234,sequence,uptime),retain=False)
                sequence = (sequence+1)&65535
                next_publish=now+.08
            app.processEvents()
        def until(predicate,description,timeout=8):
            deadline=time.monotonic()+timeout
            while time.monotonic()<deadline:
                pump()
                if predicate(): return
                time.sleep(.01)
            raise AssertionError("Timed out: "+description)
        def pump_for(seconds):
            deadline=time.monotonic()+seconds
            while time.monotonic()<deadline:
                pump()
                time.sleep(.01)
        try:
            fixture.connect(settings.host,settings.port,15)
            fixture.loop_start()
            window.start_connection(settings)
            until(lambda:window.state.data.get("feature_revision")==2 and window.state.robot_status(time.monotonic())=="ONLINE",
                  "new full feature stream")
            pump_for(.2)
            assert not commands
            assert window.values["wifi_connected"].text()=="CONNECTED"
            assert window.values["ip_addr"].text()=="192.168.18.73"
            passed("Connecting and receiving live features never executes a scan, calibration or motion command; all-sensor links decode")

            panel=window.auto_scan
            panel.enabled.setChecked(True)
            panel.interval.setValue(2)
            panel.apply.click()
            until(lambda:bool(commands) and commands[-1]["command"]=="SET_AUTO_SCAN" and panel._pending is None,
                  "explicit scan configuration and telemetry acknowledgement")
            assert data["auto_scan_enabled"]==1 and data["auto_scan_period_ms"]==2000
            assert "acknowledged" in panel.status.text()
            passed("Explicit 2-second Auto scan configuration traverses binary MQTT and a new same-boot settings snapshot acknowledges it")

            data.update(auto_scan_state=2,scan_status=2,diagnostic_scan=1,scan_progress=8,scan_elapsed_ms=2100,
                        profile_ready=0,range_valid=0)
            until(lambda:window.state.data.get("scan_progress")==8,"scan progress")
            assert panel.progress.value()==8 and "current sweep" in panel.status.text()
            data.update(auto_scan_state=1,scan_status=4,diagnostic_scan=0,scan_progress=18,scan_elapsed_ms=0,
                        scan_duration_ms=5200,profile_ready=1,profile_sequence=2,profile_age_ms=20,range_valid=1)
            until(lambda:window.state.data.get("scan_duration_ms")==5200,"completed scan duration")
            assert "5.20" in panel.status.text() and "limited by acquisition" in panel.status.text()
            for state,reason in ((3,"manual"),(4,"autonomous"),(7,"calibration")):
                data["auto_scan_state"]=state
                until(lambda:reason in panel.status.text().lower(),reason+" pause")
            passed("Scan progress, synthetic measured duration longer than the interval, and manual/navigation/calibration pauses remain explicit without overlapping GUI requests")

            data["auto_scan_state"]=1
            panel.enabled.setChecked(False)
            panel.apply.click()
            until(lambda:not window.state.data.get("auto_scan_enabled") and panel._pending is None,"disable Auto scan")
            window.show_calibration()
            dialog=window.calibration_dialog
            dialog.level_check.setChecked(True)
            until(lambda:dialog.imu_start.isEnabled(),"safe calibration ready")
            dialog.imu_start.click()
            until(lambda:data["imu_calibration_status"]==1 and dialog._imu_pending is None,"calibration accepted")
            data.update(imu_calibration_status=2,imu_calibration_progress=100)
            until(lambda:dialog.imu_progress.value()==100,"candidate sample progress")
            data.update(imu_calibration_status=3,imu_calibration_progress=200,imu_calibration_bias_x=7,
                        imu_calibration_bias_y=-6,imu_calibration_bias_z=3,imu_calibration_retained=0)
            until(lambda:"New calibration applied in RAM" in dialog.imu_status.text(),"successful calibration")
            assert "7 mg / -6 mg / 3 mg" in dialog.imu_result.text()
            passed("Explicit calibration command receives queued/acquiring/success states and signed bias values through real binary broker delivery")

            until(lambda:dialog.imu_start.isEnabled(),"repeat calibration ready")
            dialog.imu_start.click()
            until(lambda:data["imu_calibration_status"]==1,"repeat calibration queued")
            data.update(imu_calibration_status=4,imu_calibration_progress=70,imu_calibration_retained=1,
                        imu_calibration_reason=4)
            until(lambda:"Previous valid calibration was retained" in dialog.imu_status.text(),"failed candidate retained")
            assert "7 mg / -6 mg / 3 mg" in dialog.imu_result.text()
            assert "Samples vary" in dialog.imu_status.text()
            for field,value in (("running",1),("nav_state",10),("diagnostic_scan",1),("auto_scan_enabled",1)):
                baseline=data[field]
                data[field]=value
                until(lambda:not dialog.imu_start.isEnabled(),"unsafe calibration gated")
                data[field]=baseline
                until(lambda:dialog.imu_start.isEnabled(),"calibration readiness restored")
            passed("Failed calibration preserves prior bias, reports the specific cause and stays blocked during navigation/manual/scan ownership")

            acknowledge_settings=False
            panel.enabled.setChecked(True)
            panel.apply.click()
            until(lambda:panel._pending is None and "timed out" in panel.status.text(),"missed settings acknowledgement",timeout=5)
            count=len(commands)
            pump_for(.3)
            assert len(commands)==count
            passed("Missing settings acknowledgement times out visibly without automatic retries or motion")

            data["servo_pwm_status"]=2
            until(lambda:"servo_signal_fault" in window.scan_plot.analysis.reason_codes,"servo register fault")
            assert not window.scan_plot.analysis.width_available
            assert window.values["estimated_object_width"].text()=="Unresolved"
            passed("Reported servo PWM/mux faults suppress projected object width; register status never claims physical motion")

            data.update(servo_pwm_status=1,scan_targeted=1,scan_progress=10,
                profile_ready=1,scan_status=3,scan_phase=0,scan_valid_rays=5,
                fine_start_deg=80,fine_distances_cm=[25,23,22,24,26],
                closest_angle_deg=90,closest_distance_cm=22,
                scan_distances_cm=[120,0,0,80,0,0,23,0,0,90,0,0,130])
            until(lambda:len(window.scan_plot.fine_points)==5 and "90°" in window.values["fine_location"].text(),"revision2 fine medians")
            assert window.values["fine_sample_2"].text().startswith("90°: 22 cm")
            assert "10 / 10" in window.values["scan_progress"].text()
            assert window.scan_plot.analysis.width_available
            assert "location + width" in window.values["profiling_status"].text()
            assert "22 cm" in window.values["profile_location"].text()
            passed("135-byte coarse/fine medians traverse MQTT into Stage 3 location, conditional width, edge brackets and separate F1-F5 points")
            data.update(scan_pwm_fault=1)
            until(lambda:"scan_pwm_fault" in window.scan_plot.analysis.reason_codes,"latched recenter fault")
            assert "Unresolved" in window.values["profile_width"].text()
            assert "REJECTED" in window.values["profiling_status"].text()
            passed("A latched completed-scan/recenter PWM fault suppresses Stage 3 geometry even while current registers report OK")
            data["scan_pwm_fault"]=0
            data.update(fine_distances_cm=[0,23,22,24,26],apparent_width_available=0,apparent_width_cm=0)
            until(lambda:window.state.data.get("scan_pwm_fault")==0 and
                  window.state.data.get("fine_distances_cm",[-1])[0]==0 and
                  "Unresolved" in window.values["profile_width"].text(),"missing edge suppresses Stage 3 width")
            assert "22 cm" in window.values["profile_location"].text()
            passed("Missing boundary echo suppresses Stage 3 width over real MQTT while the valid nearest-surface location remains visible")
            data.update(profile_ready=0,scan_status=2,scan_phase=2,scan_progress=7)
            until(lambda:"STAGE 2" in window.values["scan_status"].text(),"fine progress over MQTT")
            assert "7 / 10" in window.values["scan_progress"].text()
            passed("Fine-stage progress is shown as 7/10 while acquisition is active, before a completed profile exists")

            # Archived v3 prefix is exactly the unchanged first105bytes. Its
            # absent feature fields must disable new commands in the GUI.
            stream=False
            pump_for(.15)
            data.update(sequence=sequence,servo_pwm_status=1)
            archived=wire.encode_telemetry(data)[:105]
            fixture.publish(settings.telemetry_topic,archived,retain=False)
            until(lambda:"feature_revision" not in window.state.data,"archived frame decoded")
            assert not panel.apply.isEnabled() and not dialog.imu_start.isEnabled()
            assert "matching new firmware" in panel.status.text()
            assert all(command["command"] in ("SET_AUTO_SCAN","CALIBRATE_IMU") for command in commands)
            passed("Archived105-byte frames remain viewable but cannot enable new feature commands; all emitted commands remain diagnostic/configuration only")

            report=dict(executed_utc=datetime.now(timezone.utc).isoformat(),all_passed=True,
                scope="Synthetic PC fixture, actual C golden vector, isolated127.0.0.1 Mosquitto and offscreen Qt; no physical robot, LAN, USB or actuator",
                c_golden_sha256=hashlib.sha256(golden).hexdigest(),telemetry_bytes=wire.FULL_BYTES,
                meaningful_bits=wire.FULL_BITS,synthetic_scan_duration_ms=5200,
                commands=commands,results=results)
            (ROOT/"validation/features-gui-integration.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
            print(f"{len(results)} feature GUI/broker checks passed.",flush=True)
        finally:
            if window.calibration_dialog: window.calibration_dialog.close()
            window.close()
            fixture.disconnect()
            fixture.loop_stop()
            broker.terminate()
            broker.wait(timeout=5)


if __name__=="__main__": main()
