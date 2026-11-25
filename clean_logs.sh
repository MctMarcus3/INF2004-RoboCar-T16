#!/usr/bin/env bash
set -euo pipefail

python3 - "${@:-logs/*.jsonl}" <<'PY'
import glob, json, sys

files = []
for arg in sys.argv[1:]:
    files.extend(sorted(glob.glob(arg)))

for path in files:
    print(f"=== {path} ===")
    last_key = last_sess = None
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                row = json.loads(line)
            except Exception:
                continue
            t = row.get("utc", "")[11:23]
            k, d = row.get("kind"), row.get("data", {})
            if k == "heartbeat" and (d.get("status") == "offline" or d.get("session_id") != last_sess):
                print(f"{t} [HB]     {d.get('status')} sess={d.get('session_id')} up={d.get('uptime_ms')}ms")
                last_sess = d.get("session_id")
            elif k in ("width_probe", "obstacle_bypass"):
                print(f"{t} [{k.upper()}] {d.get('text')}")
            elif k == "fault":
                print(f"{t} [FAULT]  {d}")
            elif k == "diagnostic" and d.get("event") == "command_outcome":
                fl = d.get("fields", {})
                op, seq = fl.get("operation"), fl.get("command_sequence", 0)
                if op == 63:
                    print(f"{t} [FAULT]  prev_nav={seq >> 8} cause={seq & 0xff}")
                elif op is not None and not (40 <= op <= 62):
                    print(f"{t} [CMD]    op={op} outcome={fl.get('outcome_label')}")
            elif k == "telemetry":
                key = (d.get("nav_state"), d.get("running"), d.get("motion_failed"), d.get("faults"), d.get("safety_stop"), d.get("code"))
                if key != last_key:
                    print(f"{t} [NAV]    {d.get('state')}({d.get('nav_state')}) run={d.get('running')} mfail={d.get('motion_failed')} dist={d.get('distance')}cm L={d.get('left_speed')}/{d.get('left_target')} R={d.get('right_speed')}/{d.get('right_target')} code={d.get('code')}")
                    last_key = key
PY