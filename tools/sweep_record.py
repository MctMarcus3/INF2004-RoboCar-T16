"""Read-only MQTT recorder for bench width-sweep runs.

Subscribes to the robot telemetry topic, decodes telemetry and the sonar /
motion diagnostics, and writes one JSON object per line. It never publishes,
so it cannot command the robot. Run it from the repository root with the
dashboard virtualenv, for example:

    telemetry_gui/.venv/bin/python tools/sweep_record.py --broker 192.168.10.201 \
        --out validation/width-sweep-bench/run.jsonl --seconds 900

Then analyse with tools/sweep_analyse.py.
"""
import argparse
import json
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, "telemetry_gui")]
import paho.mqtt.client as mqtt  # noqa: E402
import debug_protocol as dp  # noqa: E402
import robot_protocol as rp  # noqa: E402

TELEMETRY_KEYS = (
    "uptime_ms", "diagnostic_scan", "scan_status", "scan_progress", "scan_phase", "scan_angle_deg",
    "servo_pulse_us", "left_target", "right_target", "left_speed", "right_speed", "left_distance_mm",
    "right_distance_mm", "motor_stopped", "motion_busy", "motion_failed", "distance", "range_valid",
    "safety_stop", "nav_state", "calibrated", "valid", "scan_elapsed_ms", "scan_duration_ms",
    "apparent_width_cm", "apparent_width_available", "left_clearance_cm", "right_clearance_cm",
    "scan_valid_rays", "scan_targeted", "profile_ready", "wifi_connected", "mqtt_connected",
    "closest_distance_cm", "session_id", "impact_count", "imu_flags", "start_blockers", "line_state",
    "line_left", "line_right", "faults", "heading_cd", "heading_deg", "turn_ddps")
DIAGNOSTIC_EVENTS = ("raw_echo", "command_outcome", "state_safety", "wheel_feedback",
                     "profile_decision", "filtered_ray", "robot_manual_safety_stop", "motion_hump_event", "orientation_health")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--broker", required=True, help="broker host or IPv4 address")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--topic", default="robot/telemetry")
    parser.add_argument("--out", required=True)
    parser.add_argument("--seconds", type=float, default=600)
    args = parser.parse_args()
    out = open(args.out, "w", encoding="utf-8")

    def on_message(client, userdata, message):
        payload = message.payload
        try:
            if dp.is_diagnostic(payload):
                d = dp.decode_diagnostic(payload)
                if d["event"] in DIAGNOSTIC_EVENTS:
                    row = {"t": time.time(), "diag": d["event"], "up": d["uptime_ms"],
                           "session": d.get("session_id"), "f": d["fields"]}
                else:
                    return
            else:
                d = rp.decode_telemetry(payload)
                row = {"t": time.time(), "tel": {k: d.get(k) for k in TELEMETRY_KEYS}}
        except Exception as exc:  # keep recording; record the decode failure
            row = {"t": time.time(), "err": repr(exc)}
        out.write(json.dumps(row) + "\n")
        out.flush()

    # A unique client id: two recorders with one id disconnect each other.
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                         client_id="sweep-recorder-%d-%d" % (os.getpid(), int(time.time())))
    client.on_message = on_message
    client.connect(args.broker, args.port, 10)
    client.subscribe(args.topic)
    client.loop_start()
    print(f"Recording {args.topic} from {args.broker}:{args.port} for {args.seconds:.0f} s -> {args.out}")
    time.sleep(args.seconds)
    client.loop_stop()
    print("Done")


if __name__ == "__main__":
    main()
