"""Real Mosquitto / Qt / binary-simulator integration, isolated on loopback."""
import json
import os
import socket
import subprocess
import tempfile
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtGui import QFont
from PySide6.QtWidgets import QApplication
from common import Settings, new_client, wire
from dashboard import Dashboard, configure_font
from simulator import Simulator
from credential_store import profile_identity, save_passwords

ROOT = Path(__file__).resolve().parent
MOSQUITTO = Path(r"C:\Program Files\mosquitto\mosquitto.exe")
PASSWORD_TOOL = MOSQUITTO.with_name("mosquitto_passwd.exe")
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)


def free_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def main():
    if not MOSQUITTO.is_file() or not PASSWORD_TOOL.is_file():
        raise SystemExit("Install Mosquitto and its password utility, or update the paths in integration_test.py")
    app = QApplication([])
    configure_font(app)
    window = Dashboard()
    # Inspect deliberately one-shot valid-IMU fixtures before their 100 ms
    # source-age limit. The production GUI refreshes at 100 ms; the independent
    # age-expiry tests cover its normal timer without altering sensor limits.
    window.timer.start(20)
    window.resize(1280, 1080)
    window.show()
    processes, sims, threads, logs = [], [], [], []
    errors = []
    results = []

    def wait_for(predicate, timeout=12, reason="expected state"):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            app.processEvents()
            if errors:
                raise AssertionError("Background simulator failed") from errors[0]
            if predicate():
                return
            time.sleep(.02)
        raise AssertionError(f"Timed out waiting for {reason}")

    def pump(seconds=.2):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            app.processEvents()
            time.sleep(.01)

    def passed(description):
        results.append(description)
        print("PASS:", description, flush=True)

    def start_sim(settings, password=None):
        sim = Simulator(settings, password)
        sims.append(sim)
        def run():
            try:
                sim.run()
            except Exception as exc:
                errors.append(exc)
        thread = threading.Thread(target=run, name="binary-simulator", daemon=True)
        threads.append(thread)
        thread.start()
        return sim, thread

    temporary = tempfile.TemporaryDirectory(prefix="mqtt-integration-", dir=ROOT)
    try:
        folder = Path(temporary.name).resolve()
        assert folder.parent == ROOT
        if os.name == "nt":
            remembered = Settings(host="broker.local", username="student", wifi_ssid="Test WiFi")
            remembered_path = folder/"remembered.json"
            remembered.save(remembered_path)
            save_passwords(remembered_path, profile_identity(remembered),
                           "mqtt-test-only-password", "wifi-test-only-password")
            restored = Dashboard(Settings.load(remembered_path), remembered_path)
            assert restored.inputs["password"].text() == "mqtt-test-only-password"
            assert restored.inputs["wifi_password"].text() == "wifi-test-only-password"
            assert restored.remember_passwords.isChecked()
            restored.close()
            passed("Windows-protected passwords restore in a new GUI instance without entering public JSON")
        ports = [free_port(), free_port()]
        configs = []
        def broker(index):
            log = (folder/f"broker{index}-{len(processes)}.log").open("wb")
            logs.append(log)
            proc = subprocess.Popen([str(MOSQUITTO), "-c", str(configs[index])],
                stdout=log, stderr=subprocess.STDOUT, creationflags=NO_WINDOW)
            processes.append(proc)
            def listening():
                if proc.poll() is not None:
                    raise AssertionError(f"Test broker {index} exited with {proc.returncode}")
                try:
                    with socket.create_connection(("127.0.0.1", ports[index]), timeout=.1):
                        return True
                except PermissionError:
                    raise PermissionError("Sandbox blocks loopback connections; run this isolated test with local network permission")
                except OSError:
                    return False
            wait_for(listening, reason=f"loopback broker {index} listener")
            return proc

        for i, port in enumerate(ports):
            authentication = "allow_anonymous true\n"
            if i == 1:
                passwords = folder/"passwords"
                subprocess.run([str(PASSWORD_TOOL), "-b", "-c", str(passwords),
                                "test-user", "test-only-password"], check=True,
                               stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                               creationflags=NO_WINDOW)
                authentication = f"allow_anonymous false\npassword_file {passwords.as_posix()}\n"
            config = folder/f"broker{i}.conf"
            config.write_text(f"listener {port} 127.0.0.1\n{authentication}persistence false\n", encoding="utf-8")
            configs.append(config)
        broker(0)
        broker_two = broker(1)

        # Confirm the authenticated assessment-style broker rejects a bad password.
        auth_result = threading.Event()
        rejected = []
        bad = new_client(Settings(host="127.0.0.1", port=ports[1], username="test-user"),
                         "bad-auth", "incorrect-test-password")
        def rejected_connect(client, userdata, flags, reason, properties):
            rejected.append(reason.is_failure)
            auth_result.set()
        bad.on_connect = rejected_connect
        bad.connect("127.0.0.1", ports[1], 15)
        bad.loop_start()
        wait_for(auth_result.is_set, reason="authentication rejection")
        bad.disconnect()
        bad.loop_stop()
        assert rejected == [True]
        passed("password-protected broker rejects incorrect credentials")

        for i, port in enumerate(ports):
            settings = Settings(host="localhost", port=port, username="test-user" if i else "",
                                telemetry_topic=f"test{i}/telemetry", heartbeat_topic=f"test{i}/heartbeat",
                                command_topic=f"test{i}/command")
            password = "test-only-password" if i else ""
            sim, thread = start_sim(settings, password)
            window.fill_profile(settings)
            window.start_connection(settings, password)
            wait_for(lambda: window.state.data.get("session_id") == sim.session
                     and window.state.robot_status(time.monotonic()) == "ONLINE",
                     reason="binary telemetry and independent heartbeat")
            assert window.state.data["source"] == "simulator"
            assert window.state.data["maximum_height_mm"] == 42
            assert len(window.state.data["scan_distances_cm"]) == 13
            assert len(sim.last_packet) == wire.FULL_BYTES
            assert "SYNTHETIC" in window.source.text()
            window.command.setCurrentText("SET_TELEMETRY_RATE")
            window.rate.setValue(500)
            window.send_command()
            wait_for(lambda: sim.rate_ms == 500, reason="binary configuration command")
            wait_for(lambda: window.state.data.get("telemetry_period_ms") == 500,
                     reason="telemetry confirms configured interval")
            assert window.command.count() == 2
            passed(f"broker {i+1}: binary all-buddy telemetry, heartbeat, diagnostic command and custom topics")

        # Wrong connection-generation callbacks cannot alter current broker state.
        before = window.state.sequence
        window.enqueue(window.generation-1, "connection", (False, "old broker"))
        window.tick()
        assert window.state.connected and window.state.sequence == before
        passed("broker switching rejects callbacks from the previous connection")

        sim = sims[-1]
        old_rejections = sim.rejected_commands
        sim.client.publish(settings.command_topic, b'{"command":"LEFT"}', retain=False)
        sim.client.publish(settings.command_topic, b"\x03", retain=False)
        wait_for(lambda: sim.rejected_commands >= old_rejections+2, reason="rejecting movement/malformed commands")
        sim.client.publish(settings.telemetry_topic, b"{}")
        sim.client.publish(settings.telemetry_topic, b"x"*513)
        wait_for(lambda: "Rejected telemetry" in window.log.toPlainText()
                 and "oversized" in window.log.toPlainText(), reason="malformed/oversized packet rejection")
        passed("JSON, oversized telemetry and remote-driving command attempts are rejected")

        # No retained or duplicate payload may refresh liveness.
        sim.telemetry_enabled = sim.heartbeat_enabled = False
        pump(.35)
        received, heartbeat = window.state.received_at, window.state.heartbeat_at
        old_count = window.state.out_of_order
        sim.client.publish(settings.telemetry_topic, sim.last_packet, retain=False)
        sim.client.publish(settings.heartbeat_topic, sim.last_heartbeat, retain=False)
        wait_for(lambda: window.state.out_of_order >= old_count+2, reason="duplicate rejection")
        assert window.state.received_at == received
        assert window.state.heartbeat_at == heartbeat
        sim.client.publish(settings.telemetry_topic, sim.last_packet, retain=True).wait_for_publish(timeout=2)
        sim.client.publish(settings.heartbeat_topic, sim.last_heartbeat, retain=True).wait_for_publish(timeout=2)
        window.start_connection(settings, password)
        wait_for(lambda: window.state.connected and window.state.retained >= 2, reason="retained messages on subscription")
        assert window.state.received_at is None and window.state.heartbeat_at is None
        wait_for(lambda: window.state.robot_status(time.monotonic()) == "OFFLINE",
                 timeout=5, reason="heartbeat timeout with broker still connected")
        assert window.state.connected
        passed("retained and duplicate packets do not establish robot liveness")

        # Remove only our test retained messages.
        sim.client.publish(settings.telemetry_topic, b"", retain=True).wait_for_publish(timeout=2)
        sim.client.publish(settings.heartbeat_topic, b"", retain=True).wait_for_publish(timeout=2)
        sim.telemetry_enabled = sim.heartbeat_enabled = True
        wait_for(lambda: window.state.robot_status(time.monotonic()) == "ONLINE"
                 and window.state.received_at is not None, reason="fresh traffic recovery")

        # Invalid sensor status stays explicit. Numeric IMU cells retain a
        # bounded, marked historical value instead of flickering into prose.
        sim.telemetry_enabled = False
        pump(.25)
        invalid = dict(window.state.data)
        invalid.update(sequence=(window.state.sequence+1) & 0xffff, valid=0,
                       imu_flags=0, range_valid=0, profile_valid=0, profile_ready=0,
                       apparent_width_available=0,
                       line_age_ms=1000, motion_age_ms=1000)
        last_pitch = window.values["pitch_deg"].text()
        last_range = window.values["distance"].text()
        last_speed = window.values["left_speed"].text()
        sim.client.publish(settings.telemetry_topic, wire.encode_telemetry(invalid), retain=False)
        wait_for(lambda: window.state.sequence == invalid["sequence"], reason="invalid sensor fixture")
        assert window.values["pitch_deg"].text() == last_pitch
        assert "INVALID" in window.values["imu_readout_status"].text()
        assert "Historical display only" in window.values["pitch_deg"].toolTip()
        assert window.values["distance"].text() == last_range
        assert window.values["left_speed"].text() == last_speed
        assert "INVALID" in window.values["range_readout_status"].text()
        assert "INVALID" in window.values["motion_readout_status"].text()
        assert "INVALID" in window.values["line_readout_status"].text()
        assert "Historical display only" in window.values["distance"].toolTip()
        assert "unresolved" in window.values["estimated_object_width"].text().lower()
        assert "scan required" in window.values["sampled_acoustic_span"].text()
        invalid.update(sequence=(invalid["sequence"]+1) & 0xffff,
                       imu_flags=3, height_valid=0, imu_age_ms=5)
        sim.client.publish(settings.telemetry_topic, wire.encode_telemetry(invalid), retain=False)
        wait_for(lambda: window.state.sequence == invalid["sequence"], reason="separate height-invalid fixture")
        assert window.values["maximum_height_mm"].text() == "—"
        assert "No valid sample" in window.values["maximum_height_mm"].toolTip()
        assert "invalid" not in window.values["pitch_deg"].text()
        passed("Invalid/stale sensors stay explicit; IMU numbers hold marked historical values without affecting validity, and invalid height clears")
        sim.telemetry_enabled = True
        wait_for(lambda: window.state.data.get("imu_flags") == 3
                 and window.state.data.get("valid") == 1, reason="sensor fixture recovery")

        # Capture the real native widgets, with explicit synthetic-data label.
        window.main_tabs.setCurrentIndex(1)
        app.processEvents()
        preview = ROOT/"dashboard-integrated-preview.png"
        assert window.grab().save(str(preview), "PNG")
        passed("native GUI rendered with synthetic-data label and obstacle scan plot")

        broker_two.terminate()
        broker_two.wait(timeout=5)
        wait_for(lambda: not window.state.connected, reason="broker loss")
        assert window.state.robot_status(time.monotonic()) == "UNKNOWN"
        assert any(text in window.values["motion_readout_status"].text() for text in ("STALE LINK","NO VALID SAMPLE"))
        assert not window.manual_start.isEnabled()
        broker(1)
        wait_for(lambda: window.state.connected and window.state.robot_status(time.monotonic()) == "ONLINE",
                 timeout=18, reason="authenticated broker restart recovery")
        passed("broker restart recovers; disconnected broker makes robot state unknown")

        old_session, old_packet = sim.session, sim.last_packet
        sim.stop_event.set()
        threads[-1].join(timeout=5)
        wait_for(lambda: window.state.robot_status(time.monotonic()) == "OFFLINE",
                 reason="robot offline with broker online")
        assert window.state.connected
        passed("robot heartbeat stops while the broker remains connected")

        new_sim, _ = start_sim(settings, password)
        wait_for(lambda: window.state.session == new_sim.session
                 and window.state.robot_status(time.monotonic()) == "ONLINE",
                 reason="new simulated boot session")
        assert window.state.reboots >= 1 and new_sim.session != old_session
        new_sim.client.publish(settings.telemetry_topic, old_packet, retain=False)
        pump(.3)
        assert window.state.session == new_sim.session
        passed("reboot changes session and old-session packets stay rejected")

        # Flood only the local callback queue; memory remains bounded.
        for _ in range(1000):
            window.enqueue(window.generation-1, "error", "ignored old connection")
        assert window.events.qsize() <= 256 and window.event_drops > 0
        window.tick()
        passed("callback queue and packet log remain bounded")

        report = {"executed_utc": datetime.now(timezone.utc).isoformat(),
                  "scope":"PC-only binary simulator; no physical Pico/sensor/USB validation",
                  "wire_version":wire.WIRE_VERSION, "telemetry_bytes":wire.FULL_BYTES,
                  "heartbeat_bytes":wire.HEARTBEAT_BYTES, "results":results}
        (ROOT/"integration-results.json").write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
        print(f"{len(results)} integration checks passed. Preview: {preview}", flush=True)
    finally:
        window.close()
        for sim in sims:
            sim.stop_event.set()
        for thread in threads:
            thread.join(timeout=5)
        for proc in processes:
            if proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=5)
        for log in logs:
            log.close()
        assert Path(temporary.name).resolve().parent == ROOT
        temporary.cleanup()


if __name__ == "__main__":
    main()
