"""Isolated real-broker GUI test with the native C manual handler.

The fixture uses the Pico source flag solely to exercise manual capability
gating. No default robot topics, LAN broker or USB ports are touched.
"""
import json
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from datetime import datetime, timezone
from pathlib import Path
from queue import SimpleQueue
import socket
import subprocess
import tempfile
import time
from unittest.mock import patch
from PySide6.QtCore import Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication
from common import Settings, new_client, wire, debug_wire
from dashboard import Dashboard, configure_font
from manual_controls import decode_manual
from test_telemetry import sample_data


def main():
    root = Path(__file__).resolve().parent
    with socket.socket() as probe:
        probe.bind(("127.0.0.1",0))
        port = probe.getsockname()[1]
    with tempfile.TemporaryDirectory(prefix="manual-integration-",dir=root) as folder:
        config = Path(folder)/"mosquitto.conf"
        config.write_text(f"listener {port} 127.0.0.1\nallow_anonymous true\npersistence false\n")
        def start_broker():
            return subprocess.Popen([r"C:\Program Files\mosquitto\mosquitto.exe","-c",str(config)],
                stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,
                creationflags=subprocess.CREATE_NO_WINDOW if os.name=="nt" else 0)
        process = start_broker()
        app = QApplication.instance() or QApplication([])
        configure_font(app)
        window = Dashboard()
        settings = Settings(host="127.0.0.1",port=port,telemetry_topic="isolated/manual/telemetry",
                            heartbeat_topic="isolated/manual/heartbeat",command_topic="isolated/manual/command")
        fixture = new_client(settings, "manual-fixture")
        controller_path = root.parent / "tests" / ("test_mqtt_manual.exe" if os.name == "nt" else "test_mqtt_manual")
        controller = subprocess.Popen([str(controller_path), "--broker-fixture"], cwd=controller_path.parent,
                                      stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        commands = SimpleQueue()
        operations = []
        reject_next_arm = [False]
        stream = [True]
        scan_requested = [False]
        scan_complete = [False]
        clearance = [80]
        sequence = [0]
        targets = [(0, 0)]
        next_publish = [0.0]
        started = time.monotonic()
        results = []

        def robot(event="T", payload=None, distance=None):
            uptime = int((time.monotonic() - started) * 1000) + 10000
            request = f"{event} {uptime} {clearance[0] if distance is None else distance}"
            if payload is not None:
                request += " " + payload.hex()
            controller.stdin.write(request + "\n")
            controller.stdin.flush()
            nav, valid, result_sequence, result, left, right, stop_reason, stop_ms = map(
                int, controller.stdout.readline().split())
            targets[0] = (left / 10, right / 10)
            return uptime, nav, valid, result_sequence, result, stop_reason, stop_ms

        def message(client, userdata, msg):
            assert not msg.retain
            if bytes(msg.payload) == wire.encode_command("REQUEST_SCAN"):
                scan_requested[0] = scan_complete[0] = True
                return
            commands.put(bytes(msg.payload))

        fixture.on_connect = lambda c, u, f, r, p: c.subscribe(settings.command_topic)
        fixture.on_message = message

        def pump():
            while not commands.empty():
                payload = commands.get_nowait()
                item = decode_manual(payload)
                assert item["session"] == 1234
                operation = item["operation"]
                reject = operation == "ARM" and reject_next_arm[0]
                if reject:
                    reject_next_arm[0] = False
                robot("B" if reject else "C", payload)
                operations.append(operation)
            now = time.monotonic()
            if not fixture.is_connected():
                robot("L")
            elif not stream[0]:
                robot()  # watchdog still runs without broker delivery
            elif now >= next_publish[0]:
                uptime, nav, valid, result_sequence, result, stop_reason, stop_ms = robot()
                data = sample_data(source="pico", manual_test_enabled=1, session_id=1234,
                    sequence=sequence[0], uptime_ms=uptime, nav_state=nav, running=0,
                    action="STOP", feature_revision=3, left_target=targets[0][0], right_target=targets[0][1],
                    distance=clearance[0], range_valid=int(clearance[0] > 0), start_blockers=0,
                    manual_result_valid=valid, manual_result_sequence=result_sequence, manual_result=result,
                    motor_stopped=nav != 11, motion_busy=nav == 11, diagnostic_scan=0)
                if scan_complete[0]:
                    data.update(profile_ready=1, profile_valid=0, scan_status=4, scan_valid_rays=11,
                                profile_sequence=1, scan_progress=13,
                                closest_distance_cm=80, profile_age_ms=100,
                                scan_distances_cm=[200,200,200,200,0,81,80,81,0,200,200,200,200],
                                fine_start_deg=0, fine_distances_cm=[0]*5)
                fixture.publish(settings.telemetry_topic,wire.encode_telemetry(data),retain=False)
                fixture.publish(settings.heartbeat_topic,wire.encode_heartbeat(1234,sequence[0],uptime),retain=False)
                if stop_reason:
                    packet = debug_wire.encode_diagnostic(9,
                        dict(opcode=3, operation=8+stop_reason, outcome=3, command_sequence=uptime-stop_ms),
                        session_id=1234, sequence=sequence[0], uptime_ms=uptime)
                    fixture.publish(settings.telemetry_topic, packet, retain=False)
                elif scan_complete[0]:
                    fields = {f"probe_{angle}": 200 if angle in (75, 105) else 0 for angle in range(35, 146, 10)}
                    packet = debug_wire.encode_diagnostic(15, dict(fields, profile_sequence=1, mask=144),
                        session_id=1234, sequence=sequence[0], uptime_ms=uptime)
                    fixture.publish(settings.telemetry_topic, packet, retain=False)
                sequence[0]=(sequence[0]+1)&65535
                next_publish[0]=now+.1
            app.processEvents()
            time.sleep(.01)
        def until(predicate,seconds=5):
            deadline=time.monotonic()+seconds
            while time.monotonic()<deadline:
                pump()
                if predicate(): return
            raise AssertionError(f"Timed out in isolated GUI/broker test. Last commands {operations[-6:]}, "
                                 f"targets {targets[0]}, state {window.state.data.get('nav_state')}, "
                                 f"status {window.manual_status.toolTip()}")
        def passed(label):
            results.append(label)
            print("PASS:",label,flush=True)

        def pump_for(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                pump()

        try:
            time.sleep(.2)
            fixture.connect(settings.host,port,15)
            fixture.loop_start()
            window.start_connection(settings)
            window.show()
            with patch.object(window,"isActiveWindow",return_value=True):
                until(lambda: window.state.data.get("nav_state") == 0 and window.manual_start.isEnabled())
                assert not window.manual.active and not operations
                passed("Fresh PC fixture capability enables opt-in; no automatic motion commands")
                clearance[0]=15
                until(lambda: window.state.data.get("distance") == 15 and window.manual_start.isEnabled())
                until(lambda: window.manual_start.isEnabled())
                window.manual_start.click()
                until(lambda: window.manual.active)
                assert operations[0]=="ARM"
                passed("ENABLE crosses Mosquitto and the C handler without GP20; matching ARM result unlocks directions")
                forward = window.manual_buttons["FORWARD"]
                QTest.mousePress(forward, Qt.MouseButton.LeftButton)
                until(lambda: "Close-range" in window.manual_status.toolTip())
                assert window.manual.active and targets[0] == (0, 0)
                QTest.mouseRelease(forward, Qt.MouseButton.LeftButton)
                clearance[0]=0
                pump_for(.35)
                assert window.manual.active and targets[0] == (0, 0)
                clearance[0]=20
                until(lambda: window.state.data.get("distance") == 20)
                passed("START works at 15 cm; close Forward stays stopped; missing range while idle stays armed")
                for direction in ("FORWARD","BACKWARD","LEFT","RIGHT"):
                    button=window.manual_buttons[direction]
                    before=operations.count(direction)
                    QTest.mousePress(button, Qt.MouseButton.LeftButton)
                    until(lambda: operations.count(direction)>=before+3)
                    expected = {"FORWARD": (10, 10), "BACKWARD": (-10, -10), "LEFT": (6, -6), "RIGHT": (-6, 6)}[direction]
                    until(lambda: targets[0] == expected and "ROBOT TARGET CONFIRMED" in window.manual_status.toolTip())
                    assert "DRIVING" in window.manual_panel.state_badge.text()
                    assert "ROBOT TARGET CONFIRMED" in window.manual_status.toolTip()
                    if direction in ("LEFT", "RIGHT"):
                        start_hold = time.monotonic()
                        while time.monotonic()-start_hold < 2.5:
                            pump()
                            assert window.manual.active and targets[0] == expected
                        assert operations.count(direction) >= before+20
                    QTest.mouseRelease(button, Qt.MouseButton.LeftButton)
                    until(lambda: operations[-1]=="HOLD")
                    until(lambda: window.state.data.get("nav_state")==10 and targets[0]==(0,0))
                passed("All four D-pad directions reached the C handler, each turn held targets for 2.5 s, and each release sent zero targets")
                QTest.mousePress(window.manual_buttons["LEFT"], Qt.MouseButton.LeftButton)
                until(lambda: targets[0] == (6, -6))
                clearance[0] = 0
                until(lambda: not window.manual.active and targets[0] == (0, 0))
                until(lambda: "No valid forward echo" in window.manual_status.toolTip())
                assert window.state.connected
                QTest.mouseRelease(window.manual_buttons["LEFT"], Qt.MouseButton.LeftButton)
                assert not any(item.isEnabled() for item in window.manual_buttons.values())
                passed("Range loss disarms a held turn while MQTT remains connected and reports the exact reason")
                clearance[0] = 20
                pump_for(.55)
                until(lambda: window.manual_start.isEnabled())
                window.manual_start.click()
                until(lambda: window.manual.active)
                button = window.manual_buttons["FORWARD"]
                QTest.mousePress(button, Qt.MouseButton.LeftButton)
                until(lambda: targets[0] == (10, 10) and time.monotonic()-window.state.received_at < .15)
                stream[0] = False
                pump_for(.30)
                assert window.manual.active and targets[0] == (10, 10)
                stream[0] = True
                QTest.mouseRelease(button, Qt.MouseButton.LeftButton)
                until(lambda: targets[0] == (0, 0))
                passed("A 300 ms telemetry gap with a healthy command stream keeps an active hold")
                # Freeze the UI timer for one labelled synthetic preview only.
                window.timer.stop()
                window.source.setText("SYNTHETIC BENCH TEST DATA • no physical Pico")
                from PySide6.QtWidgets import QTabWidget
                window.main_tabs.setCurrentIndex(0)
                app.processEvents()
                window.grab().save(str(root/"manual-controls-preview.png"))
                window.timer.start(100)
                QTest.mouseClick(window.manual_stop_button, Qt.MouseButton.LeftButton)
                until(lambda: operations[-1]=="STOP" and window.state.data.get("nav_state")==0)
                assert not window.manual.active
                passed("STOP/disarm reaches the broker and controls do not resume automatically")
                reject_next_arm[0]=True
                pump_for(.55)  # expire any pre-STOP ARM packet
                until(lambda: window.manual_start.isEnabled())
                window.manual_start.click()
                until(lambda: window._manual_error is not None and "rejected ARM" in window._manual_error)
                until(lambda: window.state.data.get("nav_state")==0)
                assert not window.manual.active
                assert not any(button.isEnabled() for button in window.manual_buttons.values())
                passed("Correlated firmware ARM rejection crosses broker, stays visible and never enables direction buttons")
                pump_for(.55)  # the GUI's cancellation STOP also starts the cooldown
                until(lambda: window.manual_start.isEnabled())
                window.manual_start.click()
                until(lambda: window.manual.active)
                stream[0]=False
                until(lambda: not window.manual.active)
                until(lambda: operations[-1]=="STOP")
                passed("Stale telemetry ends the manual session and sends STOP")
                stream[0]=True
                until(lambda: window.state.data.get("nav_state")==0)
                pump_for(.55)
                until(lambda: window.manual_start.isEnabled())
                window.manual_start.click()
                until(lambda: window.manual.active)
                QTest.mousePress(window.manual_buttons["FORWARD"], Qt.MouseButton.LeftButton)
                until(lambda: targets[0] == (10, 10))
                process.terminate()
                process.wait(timeout=5)
                until(lambda: not window.state.connected and not window.manual.active and targets[0] == (0, 0))
                assert "broker" in window.manual_status.toolTip().lower()
                process = start_broker()
                until(lambda: window.state.connected and window.state.data.get("nav_state")==0 and window.manual_start.isEnabled())
                until(lambda: "Pico broker connection lost" in window.manual_status.toolTip())
                assert not window.manual.active and targets[0] == (0, 0)
                assert not any(item.isEnabled() for item in window.manual_buttons.values())
                passed("Real broker loss stops held movement; same-boot reconnect requires a fresh ENABLE")
                pump_for(.55)
                window.manual_start.click()
                until(lambda: window.manual.active)
                assert targets[0] == (0, 0)
                window.manual_stop_button.click()
                until(lambda: window.state.data.get("nav_state") == 0)
                until(lambda: window.scan_button.isEnabled())
                window.scan_button.click()
                until(lambda: scan_requested[0] and window.state.data.get("scan_status")==4)
                until(lambda: window.values["scan_valid_rays"].text()=="11 / 13")
                until(lambda: window.scan_request.phase=="COMPLETE")
                until(lambda: window.scan_plot.analysis.width_available)
                assert "75° 200 cm" in window.scan_explanation.text()
                assert window.scan_plot.analysis.edge_angle_intervals == ((75, 80), (100, 105))
                assert "Both edges" in window.values["fine_window"].text()
                assert window.values["sampled_acoustic_span"].text()
                assert window.values["closest_distance_cm"].text()=="80 cm"
                assert window.scan_plot.valid
                assert not window.manual.active
                passed("Grid plus same-profile probes cross the broker without a centre fine window; both edges reach the GUI while stopped")
                window.timer.stop()
                window.source.setText("SYNTHETIC SCAN TEST DATA - no physical Pico")
                window.main_tabs.setCurrentIndex(1)
                window.resize(1500,1000)
                app.processEvents()
                window.grab().save(str(root/"scan-controls-preview.png"))
            report=dict(executed_utc=datetime.now(timezone.utc).isoformat(),
                        scope="Native C manual command handler + synthetic telemetry + isolated Mosquitto + Qt",
                        manual_command_bits=85,manual_command_bytes=11,results=results)
            (root/"manual-integration-results.json").write_text(json.dumps(report,indent=2)+"\n")
        finally:
            window.close()
            fixture.disconnect()
            fixture.loop_stop()
            controller.stdin.close()
            controller.wait(timeout=5)
            process.terminate()
            process.wait(timeout=5)


if __name__=="__main__": main()
