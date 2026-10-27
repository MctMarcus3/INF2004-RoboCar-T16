"""Isolated real-broker GUI test with a PC fixture, never a physical Pico.

The fixture uses the Pico source flag solely to exercise manual capability
gating. No default robot topics, LAN broker or USB ports are touched.
"""
import json
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from datetime import datetime, timezone
from pathlib import Path
import socket
import subprocess
import tempfile
import time
from unittest.mock import patch
from PySide6.QtWidgets import QApplication
from common import Settings, new_client, wire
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
        process = subprocess.Popen([r"C:\Program Files\mosquitto\mosquitto.exe","-c",str(config)],
            stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,
            creationflags=subprocess.CREATE_NO_WINDOW if os.name=="nt" else 0)
        app = QApplication.instance() or QApplication([])
        configure_font(app)
        window = Dashboard()
        settings = Settings(host="127.0.0.1",port=port,telemetry_topic="isolated/manual/telemetry",
                            heartbeat_topic="isolated/manual/heartbeat",command_topic="isolated/manual/command")
        fixture = new_client(settings,"manual-fixture")
        operations=[]
        nav=[9]
        stream=[True]
        sequence=[0]
        next_publish=[0.0]
        started=time.monotonic()
        results=[]
        def message(client,userdata,msg):
            item=decode_manual(bytes(msg.payload))
            assert not msg.retain
            assert item["session"]==1234
            operations.append(item["operation"])
            nav[0]=0 if item["operation"]=="STOP" else 10 if item["operation"] in ("ARM","HOLD") else 11
        fixture.on_connect=lambda c,u,f,r,p: c.subscribe(settings.command_topic)
        fixture.on_message=message
        def pump():
            now=time.monotonic()
            if stream[0] and fixture.is_connected() and now>=next_publish[0]:
                uptime=int((now-started)*1000)+10000
                data=sample_data(source="pico",session_id=1234,sequence=sequence[0],uptime_ms=uptime,
                                 nav_state=nav[0],running=0,action="STOP")
                fixture.publish(settings.telemetry_topic,wire.encode_telemetry(data),retain=False)
                fixture.publish(settings.heartbeat_topic,wire.encode_heartbeat(1234,sequence[0],uptime),retain=False)
                sequence[0]=(sequence[0]+1)&65535
                next_publish[0]=now+.1
            app.processEvents()
            time.sleep(.01)
        def until(predicate,seconds=5):
            deadline=time.monotonic()+seconds
            while time.monotonic()<deadline:
                pump()
                if predicate(): return
            raise AssertionError("Timed out in isolated manual GUI/broker test")
        def passed(label):
            results.append(label)
            print("PASS:",label,flush=True)
        try:
            time.sleep(.2)
            fixture.connect(settings.host,port,15)
            fixture.loop_start()
            window.start_connection(settings)
            window.show()
            with patch.object(window,"isActiveWindow",return_value=True):
                until(lambda: window.manual.capable(window.state,time.monotonic()))
                assert not window.manual.active and not operations
                passed("Fresh PC fixture capability enables opt-in; no automatic motion commands")
                window.manual_check.setChecked(True)
                until(lambda: window.manual_start.isEnabled())
                window.manual_start.click()
                until(lambda: window.manual.active)
                assert operations[0]=="ARM"
                passed("ARM traverses actual Mosquitto and awaits telemetry acknowledgement")
                for direction in ("FORWARD","BACKWARD","LEFT","RIGHT"):
                    button=window.manual_buttons[direction]
                    before=operations.count(direction)
                    button.setDown(True)
                    button.pressed.emit()
                    until(lambda: operations.count(direction)>=before+3)
                    button.setDown(False)
                    button.released.emit()
                    until(lambda: operations[-1]=="HOLD")
                    until(lambda: window.state.data.get("nav_state")==10)
                passed("All four held directions renew binary commands; every release sends HOLD")
                # Freeze the UI timer for one labelled synthetic preview only.
                window.timer.stop()
                window.source.setText("SYNTHETIC BENCH TEST DATA • no physical Pico")
                from PySide6.QtWidgets import QTabWidget
                window.findChild(QTabWidget).setCurrentIndex(2)
                app.processEvents()
                window.grab().save(str(root/"manual-controls-preview.png"))
                window.timer.start(100)
                window.manual_stop()
                until(lambda: operations[-1]=="STOP" and window.state.data.get("nav_state")==0)
                assert not window.manual.active
                passed("STOP/disarm reaches the broker and controls do not resume automatically")
                nav[0]=9
                until(lambda: window.manual_start.isEnabled())
                window.manual_start.click()
                until(lambda: window.manual.active)
                stream[0]=False
                until(lambda: not window.manual.active)
                until(lambda: operations[-1]=="STOP")
                passed("Stale telemetry ends the manual session and sends STOP")
            report=dict(executed_utc=datetime.now(timezone.utc).isoformat(),
                        scope="PC fixture + real isolated loopback Mosquitto + Qt; no physical robot or USB",
                        manual_command_bits=85,manual_command_bytes=11,results=results)
            (root/"manual-integration-results.json").write_text(json.dumps(report,indent=2)+"\n")
        finally:
            window.close()
            fixture.disconnect()
            fixture.loop_stop()
            process.terminate()
            process.wait(timeout=5)


if __name__=="__main__": main()
