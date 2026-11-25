#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GUI_DIR="${SCRIPT_DIR}/telemetry_gui"
CONFIG_PATH="${1:-${GUI_DIR}/development.json}"

LOG_DIR="${SCRIPT_DIR}/logs"
mkdir -p "${LOG_DIR}"
OUT_FILE="${LOG_DIR}/robocar_$(date +%Y%m%d_%H%M%S).jsonl"

echo "Logging -> ${OUT_FILE} (Ctrl+C to stop)"

PYTHONPATH="${GUI_DIR}" uv run --with "paho-mqtt>=2" python -u - "${CONFIG_PATH}" "${OUT_FILE}" <<'PY'
import json
import os
import sys
import time
from datetime import datetime, timezone

from common import Settings, decode, debug_wire, new_client
from width_probe_status import WidthProbeStatus
from obstacle_bypass_status import ObstacleBypassStatus

config_path, out_path = sys.argv[1], sys.argv[2]
settings = Settings.load(config_path).validate()
password = os.environ.get("MQTT_PASSWORD", "")

wp = WidthProbeStatus()
bp = ObstacleBypassStatus()
last_sess = None
last_key = None
last_telem_ts = 0.0

out = open(out_path, "a", encoding="utf-8", buffering=1)

def write_row(kind, data):
    row = {"utc": datetime.now(timezone.utc).isoformat(), "kind": kind, "data": data}
    out.write(json.dumps(row) + "\n")
    out.flush()

def on_connect(client, userdata, flags, reason, properties):
    print(f"[MQTT] {reason}")
    if not reason.is_failure:
        client.subscribe([(settings.telemetry_topic, 0), (settings.heartbeat_topic, 1)])

def on_message(client, userdata, msg):
    global last_sess, last_key, last_telem_ts
    payload = bytes(msg.payload)
    try:
        if msg.topic == settings.heartbeat_topic:
            hb = decode(payload, "heartbeat")
            if hb.get("status") == "offline" or hb.get("session_id") != last_sess:
                write_row("heartbeat", hb)
                print(f"[HB]     {hb.get('status')} sess={hb.get('session_id')} up={hb.get('uptime_ms')}ms")
                last_sess = hb.get("session_id")
            return

        if debug_wire.is_diagnostic(payload):
            diag = debug_wire.decode_diagnostic(payload)

            rec = wp.ingest(diag)
            if rec is not None:
                write_row("width_probe", rec)
                print(f"[WIDTH]  {rec['text']}")
                return

            rec = bp.ingest(diag)
            if rec is not None:
                write_row("obstacle_bypass", rec)
                print(f"[BYPASS] {rec['text']}")
                return

            if diag.get("event") == "command_outcome":
                fl = diag.get("fields", {})
                op = fl.get("operation")
                seq = fl.get("command_sequence", 0)
                if op == 63:
                    info = {"prev_nav": seq >> 8, "cause": seq & 0xff, "outcome": fl.get("outcome_label")}
                    write_row("fault", info)
                    print(f"[FAULT]  prev_nav={info['prev_nav']} cause={info['cause']}")
                elif op is not None and not (40 <= op <= 62):
                    write_row("command", fl)
                    print(f"[CMD]    opcode={fl.get('opcode')} op={op} outcome={fl.get('outcome_label')}")
            return

        data = decode(payload, "telemetry")
        nav = data.get("nav_state")
        run = data.get("running")
        key = (nav, run, data.get("motion_failed"), data.get("faults"), data.get("safety_stop"), data.get("code"))
        now = time.monotonic()

        if key != last_key or (run == 1 and now - last_telem_ts >= 1.0):
            slim = {
                "uptime_ms": data.get("uptime_ms"),
                "state": data.get("state"),
                "nav_state": nav,
                "running": run,
                "safety_stop": data.get("safety_stop"),
                "motion_failed": data.get("motion_failed"),
                "faults": data.get("faults"),
                "distance": data.get("distance"),
                "line_state": data.get("line_state"),
                "l": data.get("l"),
                "r": data.get("r"),
                "left_speed": data.get("left_speed"),
                "right_speed": data.get("right_speed"),
                "left_target": data.get("left_target"),
                "right_target": data.get("right_target"),
                "code": data.get("code"),
            }
            write_row("telemetry", slim)
            if key != last_key:
                print(
                    f"[NAV]    {slim['state']}({nav}) run={run} mfail={slim['motion_failed']} "
                    f"dist={slim['distance']}cm L={slim['left_speed']}/{slim['left_target']} "
                    f"R={slim['right_speed']}/{slim['right_target']} code={slim['code']}"
                )
                last_key = key
            last_telem_ts = now

    except Exception as exc:
        print(f"[ERR] {exc}", file=sys.stderr)

client = new_client(settings, "cli-logger", password)
client.on_connect = on_connect
client.on_message = on_message
client.connect(settings.host, settings.port, 15)

try:
    client.loop_forever()
except KeyboardInterrupt:
    print(f"\nSaved: {out_path}")
finally:
    client.disconnect()
    out.close()
PY