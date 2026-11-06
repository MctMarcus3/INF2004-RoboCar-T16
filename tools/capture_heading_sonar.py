"""Read-only heading/range capture for a manually turned, disarmed RoboCar.

This subscribes to existing telemetry only. It never sends robot commands.
Invalid forward ranges remain unknown; they do not establish empty space or
object edges. Magnetic heading is a diagnostic reference, not a calibrated
angle instrument. No object width is calculated by this tool.
"""
import argparse
import datetime
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "telemetry_gui"))
from common import Settings, TelemetryState, decode, new_client


def angle_delta(current, previous):
    return (current - previous + 180) % 360 - 180


def sample(data, elapsed_s, online):
    """Preserve source ages and explicit reasons a pose/range is unusable."""
    reasons = []
    if not online or data.get("source") != "pico":
        reasons.append("not_live_pico")
    if (data.get("running") or data.get("manual") or not data.get("motor_stopped") or
            data.get("motion_busy") or data.get("auto_scan_enabled") or
            data.get("diagnostic_scan") or data.get("scan_phase") or
            data.get("scan_status") in (1, 2)):
        reasons.append("robot_not_in_stopped_forward_mode")
    if data.get("scan_angle_deg") != 90 or data.get("servo_pwm_status") != 1:
        reasons.append("head_not_centred")
    heading = data.get("heading_deg")
    if (not data.get("imu_flags", 0) & 1 or data.get("imu_age_ms", 65535) > 100 or
            type(heading) not in (int, float) or not math.isfinite(heading) or not 0 <= heading < 360):
        reasons.append("heading_unavailable")
    distance = data.get("distance")
    range_ok = (bool(data.get("range_valid")) and data.get("range_age_ms", 65535) <= 300 and
                type(distance) in (int, float) and math.isfinite(distance) and 1 <= distance <= 400)
    return dict(elapsed_s=round(elapsed_s, 3), session_id=data.get("session_id"),
        sequence=data.get("sequence"), robot_uptime_ms=data.get("uptime_ms"),
        heading_deg=heading if "heading_unavailable" not in reasons else None,
        heading_age_ms=data.get("imu_age_ms"), turn_rate_dps=data.get("turn_rate_dps"),
        range_cm=distance if range_ok and not reasons else None,
        range_state="valid" if range_ok and not reasons else "unknown",
        range_age_ms=data.get("range_age_ms"), requested_head_deg=data.get("scan_angle_deg"),
        servo_pulse_us=data.get("servo_pulse_us"), usable_pose=not reasons, reasons=reasons)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "telemetry_gui/.runtime/width-live.json")
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not 3 <= args.seconds <= 120:
        parser.error("Capture duration must be 3..120 seconds")
    settings = Settings.load(args.config)
    state = TelemetryState()
    client = new_client(settings, "heading-readonly")
    started = time.monotonic()
    rows, failures = [], []
    baseline = previous = relative = None
    last_print = -2.0
    capturing = True

    def connected(c, userdata, flags, reason, properties):
        state.connection_changed(not reason.is_failure, time.monotonic())
        if reason.is_failure:
            failures.append("Broker rejected the subscription client")
        else:
            c.subscribe([(settings.telemetry_topic, 0), (settings.heartbeat_topic, 1)])

    def message(c, userdata, msg):
        nonlocal baseline, previous, relative, last_print
        kind = "telemetry" if msg.topic == settings.telemetry_topic else "heartbeat"
        now = time.monotonic()
        try:
            data = decode(bytes(msg.payload), kind)
        except ValueError:
            return
        if not state.receive(kind, data, now, retained=msg.retain) or kind != "telemetry":
            return
        if state.reboots:
            failures.append("Robot rebooted; do not combine headings across boots")
            return
        row = sample(data, now - started, state.robot_status(now) == "ONLINE")
        if row["usable_pose"]:
            current = row["heading_deg"]
            if baseline is None:
                baseline, relative = current, 0.0
            elif previous is not None:
                relative += angle_delta(current, previous)
            previous = current
            row["relative_heading_deg"] = round(relative, 2)
        else:
            row["relative_heading_deg"] = None
        rows.append(row)
        if now - started - last_print >= 1:
            last_print = now - started
            print(f'heading={row["heading_deg"]} relative={row["relative_heading_deg"]} '
                  f'range={row["range_cm"]} cm ({row["range_state"]}) '
                  f'pose={"usable" if row["usable_pose"] else ",".join(row["reasons"])}', flush=True)

    def disconnected(c, userdata, flags, reason, properties):
        state.connection_changed(False, time.monotonic())
        if capturing:
            failures.append("Broker disconnected during capture")

    client.on_connect, client.on_message, client.on_disconnect = connected, message, disconnected
    client.connect_async(settings.host, settings.port, 15)
    print("Read-only capture; keep head centred, DISARMED and Auto scan OFF. No commands sent.", flush=True)
    client.loop_start()
    try:
        while time.monotonic() - started < args.seconds and not failures:
            time.sleep(.1)
            if time.monotonic() - started > 5 and state.received_at is None:
                failures.append("No live telemetry received")
            if state.received_at is not None and time.monotonic() - state.received_at > 3:
                failures.append("Telemetry stopped arriving during capture")
    finally:
        capturing = False
        client.disconnect()
        client.loop_stop()
    if not any(row["usable_pose"] for row in rows):
        failures.append("No usable heading samples; check live heartbeat, centred head and stopped state")
    path = args.output or ROOT / "telemetry_gui/.runtime" / datetime.datetime.now(
        datetime.timezone.utc).strftime("heading-sonar-%Y%m%dT%H%M%SZ.jsonl")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as output:
        output.write(json.dumps(dict(type="capture_metadata", baseline_heading_deg=baseline,
            read_only=True, failures=failures, limitation="Magnetic heading and sensor position are unverified; invalid ranges are unknown. No physical-width estimate.")) + "\n")
        for row in rows:
            output.write(json.dumps(row, allow_nan=False) + "\n")
    print(f"Saved {len(rows)} telemetry samples to {path}")
    for failure in failures:
        print(failure)
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
