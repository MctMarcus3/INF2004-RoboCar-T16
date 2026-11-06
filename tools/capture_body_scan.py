"""Read-only capture for the local GP20 body-scan diagnostic image.

Never publishes a command or starts motors. Saves actual typed ray events,
wheel displacement and magnetic headings; no calibrated physical width is
claimed from provisional track width or an unknown sensor mounting offset.
"""
import argparse
import datetime
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "telemetry_gui"))
import debug_protocol
from common import Settings, TelemetryState, decode, new_client


class BodyCapture:
    def __init__(self):
        self.session = None
        self.status = None
        self.rays = {}
        self.failure = None
        self.last_sequence = None

    def receive(self, record):
        if record.get("source") != "pico" or record.get("kind") not in (13, 14):
            return False
        session = record["session_id"]
        if self.session is not None and session != self.session:
            self.failure = "Robot rebooted; scans from different boots cannot be combined"
            return False
        self.session = session
        sequence = record["sequence"]
        if self.last_sequence is not None:
            delta = (sequence-self.last_sequence) & 65535
            if not 0 < delta < 32768:
                return False
        self.last_sequence = sequence
        f = record["fields"]
        if record["kind"] == 14:
            self.status = dict(f)
            if f["phase"] == 7:
                self.failure = "Robot aborted: " + f["reason_label"]
        else:
            if f["run"] != 1 or f["index"] in self.rays:
                self.failure = "Inconsistent run ID or duplicate body ray"
                return False
            self.rays[f["index"]] = dict(f)
        return True

    def summary(self):
        status = self.status or {}
        count = status.get("expected_rays", 0)
        complete = (not self.failure and status.get("phase") == 6 and status.get("run") == 1 and
                    count in (5, 31) and set(self.rays) == set(range(count)))
        track = status.get("track_mm")
        rays = []
        for index, raw in sorted(self.rays.items()):
            ray = dict(raw)
            ray["encoder_yaw_deg_provisional"] = ((raw["right_mm"]-raw["left_mm"]) / track * 180/math.pi
                                                    if track else None)
            rays.append(ray)
        return dict(complete=complete, failure=self.failure,
            phase=status.get("phase_label", "NO STATUS"), expected_rays=count, received_rays=len(rays),
            mode=status.get("mode"), track_mm_provisional=track,
            physical_direction_calibrated=False,
            encoder_frame="Software wheel labels; physical left/right sign has not been independently validated",
            physical_width_cm=None, physical_width_valid=False,
            limitation="Wheel/track calibration, sensor-to-axle offset and beam calibration require validation. Target angles are commands, not measured bearings.",
            rays=rays)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "telemetry_gui/.runtime/width-live.json")
    parser.add_argument("--seconds", type=float, default=180)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not 5 <= args.seconds <= 240:
        parser.error("Capture duration must be 5..240 seconds")
    settings = Settings.load(args.config)
    state, capture = TelemetryState(), BodyCapture()
    client = new_client(settings, "body-scan-readonly")
    started = time.monotonic()
    records, failures = [], []
    capturing = True
    done_at = None

    def connected(c, userdata, flags, reason, properties):
        state.connection_changed(not reason.is_failure, time.monotonic())
        if reason.is_failure:
            failures.append("Broker rejected capture connection")
        else:
            c.subscribe([(settings.telemetry_topic, 0), (settings.heartbeat_topic, 1)])

    def message(c, userdata, msg):
        nonlocal done_at
        now = time.monotonic()
        payload = bytes(msg.payload)
        if msg.retain:
            return
        try:
            if msg.topic == settings.telemetry_topic and debug_protocol.is_diagnostic(payload):
                record = debug_protocol.decode_diagnostic(payload)
                if (state.robot_status(now) != "ONLINE" or state.received_at is None or
                        now-state.received_at > .5 or record["session_id"] != state.data.get("session_id")):
                    return
                if record["kind"] not in (13,14):
                    records.append(dict(type="firmware_diagnostic", elapsed_s=round(now-started,3), **record))
                elif capture.receive(record):
                    records.append(dict(type="body_diagnostic", elapsed_s=round(now-started,3), **record))
                    if record["kind"] == 14:
                        f=record["fields"]
                        print(f'{f["phase_label"]} · {f["index"]}/{f["expected_rays"]} rays · {f["reason_label"]}', flush=True)
                        if f["phase"] in (6,7) and done_at is None: done_at=now
                return
            kind="telemetry" if msg.topic==settings.telemetry_topic else "heartbeat"
            data=decode(payload,kind)
            if state.receive(kind,data,now) and kind=="telemetry":
                if state.reboots: failures.append("Robot rebooted during capture")
                if data.get("nav_state") != 15: failures.append("Body-scan firmware is not running")
                records.append(dict(type="telemetry", elapsed_s=round(now-started,3), **data))
        except ValueError:
            return

    def disconnected(c, userdata, flags, reason, properties):
        state.connection_changed(False,time.monotonic())
        if capturing: failures.append("Broker disconnected during capture")

    client.on_connect,client.on_message,client.on_disconnect=connected,message,disconnected
    client.connect_async(settings.host,settings.port,15)
    print("Read-only recorder ready. Local GP20 starts the prepared image; physical GP21 stops.",flush=True)
    client.loop_start()
    try:
        while time.monotonic()-started < args.seconds and not failures and not capture.failure:
            now=time.monotonic()
            if done_at is not None and now-done_at >= 1: break
            if now-started > 5 and state.received_at is None: failures.append("No current robot telemetry")
            if state.received_at is not None and now-state.received_at > 3: failures.append("Telemetry became stale")
            if state.received_at is not None and now-started > 5 and state.robot_status(now) != "ONLINE":
                failures.append("Current-boot heartbeat is not online")
            time.sleep(.1)
    finally:
        capturing=False
        client.disconnect(); client.loop_stop()
    summary=capture.summary()
    if failures: summary.update(complete=False, capture_failures=failures)
    path=args.output or ROOT / "telemetry_gui/.runtime" / datetime.datetime.now(
        datetime.timezone.utc).strftime("body-scan-%Y%m%dT%H%M%SZ.jsonl")
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open("x",encoding="utf-8") as output:
        output.write(json.dumps(dict(type="metadata",read_only=True,**summary),allow_nan=False)+"\n")
        for record in records: output.write(json.dumps(record,allow_nan=False)+"\n")
    print(f'Saved {summary["received_rays"]}/{summary["expected_rays"]} rays to {path}',flush=True)
    print("Complete acquisition" if summary["complete"] else "Incomplete/aborted; inspect saved reason",flush=True)
    return 0 if summary["complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
