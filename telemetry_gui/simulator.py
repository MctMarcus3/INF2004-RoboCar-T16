"""Explicitly synthetic binary robot for PC-only MQTT/GUI integration tests."""
import argparse
import math
import threading
import time
import uuid
from common import Settings, decode, new_client, wire


class Simulator:
    def __init__(self, settings, password=None):
        self.settings = settings
        self.session = uuid.uuid4().int & 0xffffffff
        self.client = new_client(settings, "sim", password)
        self.connected = threading.Event()
        self.rate_ms = 200
        self.request_status = threading.Event()
        self.stop_event = threading.Event()
        self.start_time = None
        self.last_packet = None
        self.last_heartbeat = None
        self.command_count = 0
        self.rejected_commands = 0
        self.telemetry_enabled = True
        self.heartbeat_enabled = True
        self.client.will_set(settings.heartbeat_topic,
                             wire.encode_heartbeat(self.session, 0, 0, "offline", "simulator"),
                             qos=1, retain=False)
        self.client.on_connect = self.on_connect
        self.client.on_disconnect = lambda *args: self.connected.clear()
        self.client.on_message = self.on_message

    def on_connect(self, client, userdata, flags, reason, properties):
        if not reason.is_failure:
            client.subscribe(self.settings.command_topic, qos=1)
            self.connected.set()

    def on_message(self, client, userdata, message):
        if message.retain:
            self.rejected_commands += 1
            return
        try:
            command = decode(message.payload, "command")
            if command["command"] == "SET_TELEMETRY_RATE":
                self.rate_ms = command["value_ms"]
            elif command["command"] != "REQUEST_STATUS":
                raise ValueError("Simulator supports diagnostic requests only")
            self.command_count += 1
            self.request_status.set()
        except (ValueError, UnicodeError):
            self.rejected_commands += 1

    def telemetry(self, elapsed, sequence):
        return {
            "sequence": sequence, "session_id": self.session, "source": "simulator",
            "uptime_ms": int(elapsed*1000) & 0xffffffff, "telemetry_period_ms": self.rate_ms,
            "action": "LINE_FOLLOW", "running": 1, "nav_state": 2, "line_state": 1,
            "l": 1, "r": 1, "barcode": "A", "calibrated": 1, "valid": 1,
            "left_speed": round(15 + .5*math.sin(elapsed), 1),
            "right_speed": round(15 - .5*math.sin(elapsed), 1),
            "left_target": 15, "right_target": 15, "left_pwm": 18, "right_pwm": 20,
            "left_count": int(elapsed*1550) & 0xffffffff,
            "right_count": int(elapsed*1410) & 0xffffffff,
            "left_distance_mm": int(elapsed*150), "right_distance_mm": int(elapsed*150),
            "distance": 48, "range_valid": 1, "range_age_ms": 40,
            "ultrasonic_enabled": 1, "line_age_ms": 10, "motion_age_ms": 10,
            "profile_age_ms": 700, "barcode_dropped_edges": 0,
            "imu_flags": 3, "pitch_deg": round(5*math.sin(elapsed), 2),
            "roll_deg": .4, "heading_deg": 90, "turn_rate_dps": 0,
            "hump_state": 1 if math.sin(elapsed) > .3 else 0,
            "motion_event": 1, "current_height_mm": max(0, int(20*math.sin(elapsed))),
            "last_height_mm": 42, "maximum_height_mm": 42, "imu_age_ms": 10,
            "height_valid": 1, "height_source": 1,
            "completed_humps": 2, "impact_count": 0,
            "profile_ready": 1, "profile_valid": 1, "width_valid": 0,
            "scan_phase": 3, "scan_angle_deg": 90,
            "closest_distance_cm": 46, "closest_angle_deg": 90,
            "apparent_width_cm": 68, "left_clearance_cm": 120, "right_clearance_cm": 130,
            "profile_sequence": 3, "scan_distances_cm": [130,120,90,70,54,48,46,48,55,75,100,125,140],
        }

    def run(self):
        self.client.connect_async(self.settings.host, self.settings.port, 15)
        self.client.loop_start()
        self.start_time = time.monotonic()
        sequence, heartbeat_seq, next_telem, next_heartbeat = 0, 0, 0, 0
        try:
            while not self.stop_event.wait(.02):
                now = time.monotonic()
                elapsed = now-self.start_time
                if not self.connected.is_set():
                    continue
                if self.telemetry_enabled and (now >= next_telem or self.request_status.is_set()):
                    self.request_status.clear()
                    self.last_packet = wire.encode_telemetry(self.telemetry(elapsed, sequence))
                    self.client.publish(self.settings.telemetry_topic, self.last_packet, retain=False)
                    sequence = (sequence+1) & 0xffff
                    next_telem = now+self.rate_ms/1000
                if self.heartbeat_enabled and now >= next_heartbeat:
                    self.last_heartbeat = wire.encode_heartbeat(self.session, heartbeat_seq,
                        int(elapsed*1000) & 0xffffffff, source="simulator")
                    self.client.publish(self.settings.heartbeat_topic, self.last_heartbeat, retain=False)
                    heartbeat_seq = (heartbeat_seq+1) & 0xffff
                    next_heartbeat = now+1
        finally:
            if self.connected.is_set():
                elapsed = time.monotonic()-self.start_time
                info = self.client.publish(self.settings.heartbeat_topic,
                    wire.encode_heartbeat(self.session, heartbeat_seq, int(elapsed*1000) & 0xffffffff,
                                          status="offline", source="simulator"), qos=1, retain=False)
                try:
                    info.wait_for_publish(timeout=1)
                except (RuntimeError, ValueError):
                    pass
            self.client.disconnect()
            self.client.loop_stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config.example.json")
    args = parser.parse_args()
    try:
        Simulator(Settings.load(args.config)).run()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
