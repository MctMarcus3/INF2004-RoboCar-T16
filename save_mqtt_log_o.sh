#!/usr/bin/env bash
set -euo pipefail

# Usage:
#   ./save_mqtt_logs.sh [path/to/profile.json]
# Example:
#   ./save_mqtt_logs.sh telemetry_gui/development.json
#   MQTT_PASSWORD="secret" ./save_mqtt_logs.sh telemetry_gui/development.json

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GUI_DIR="${SCRIPT_DIR}/telemetry_gui"
CONFIG_PATH="${1:-${GUI_DIR}/config.example.json}"

LOG_DIR="${SCRIPT_DIR}/logs"
mkdir -p "${LOG_DIR}"
OUT_FILE="${LOG_DIR}/robocar_$(date +%Y%m%d_%H%M%S).jsonl"

echo "Logging MQTT telemetry -> ${OUT_FILE}"
echo "Config: ${CONFIG_PATH} | Press Ctrl+C to stop."

PYTHONPATH="${GUI_DIR}" uv run --with "paho-mqtt>=2" python -u - "${CONFIG_PATH}" "${OUT_FILE}" <<'PY'
import json
import os
import sys
from datetime import datetime, timezone

from common import Settings, decode, debug_wire, new_client
from width_probe_status import WidthProbeStatus
from obstacle_bypass_status import ObstacleBypassStatus

config_path, out_path = sys.argv[1], sys.argv[2]
settings = Settings.load(config_path).validate()
password = os.environ.get("MQTT_PASSWORD", "")

wp = WidthProbeStatus()
bp = ObstacleBypassStatus()
last_nav = None
last_code = None

out = open(out_path, "a", encoding="utf-8", buffering=1)

def write_row(kind, data):
    row = {
        "utc": datetime.now(timezone.utc).isoformat(),
        "kind": kind,
        "data": data,
    }
    out.write(json.dumps(row) + "\n")
    out.flush()

def on_connect(client, userdata, flags, reason, properties):
    print(f"[MQTT] connect: {reason}")
    if not reason.is_failure:
        client.subscribe([(settings.telemetry_topic, 0), (settings.heartbeat_topic, 1)])

def on_message(client, userdata, msg):
    global last_nav, last_code
    payload = bytes(msg.payload)
    try:
        if msg.topic == settings.heartbeat_topic:
            write_row("heartbeat", decode(payload, "heartbeat"))
            return

        if debug_wire.is_diagnostic(payload):
            diag = debug_wire.decode_diagnostic(payload)
            write_row("diagnostic", diag)

            rec = wp.ingest(diag)
            if rec is not None:
                write_row("width_probe", rec)
                print(f"[WIDTH]  {rec['text']}")

            rec = bp.ingest(diag)
            if rec is not None:
                write_row("obstacle_bypass", rec)
                print(f"[BYPASS] {rec['text']}")

            fields = diag.get("fields", {})
            if diag.get("event") == "command_outcome" and fields.get("operation") == 63:
                seq = fields.get("command_sequence", 0)
                print(f"[FAULT]  op=63 prev_nav={seq >> 8} cause={seq & 0xff}")
            return

        data = decode(payload, "telemetry")
        write_row("telemetry", data)

        nav = data.get("nav_state")
        if nav != last_nav:
            print(f"[NAV]    state={nav} running={data.get('running')} "
                  f"dist={data.get('distance')}cm motion_failed={data.get('motion_failed')}")
            last_nav = nav

        code = data.get("code")
        if code and code != "NONE" and code != last_code:
            print(f"[BARCODE] *{code}*")
            last_code = code

    except Exception as exc:
        print(f"[ERR] {exc}", file=sys.stderr)

client = new_client(settings, "cli-logger", password)
client.on_connect = on_connect
client.on_message = on_message
client.connect(settings.host, settings.port, 15)

try:
    client.loop_forever()
except KeyboardInterrupt:
    print(f"\nSaved log to: {out_path}")
finally:
    client.disconnect()
    out.close()
PY