"""Timeline of mission runs recorded by tools/sweep_record.py.

Prints navigation-state changes and the robot's own stop evidence: watchdog or
GP21 stop reasons, how each mission width sweep ended, and which navigation
check faulted (command_outcome diagnostics, opcode 3; firmware 12 Nov 2026).

    telemetry_gui/.venv/bin/python tools/mission_analyse.py validation/width-sweep-bench/<file>.jsonl
"""
import datetime
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "telemetry_gui"))
import bypass_status

NAV = ["DISARMED", "READY", "FOLLOW", "BARCODE", "OBSTACLE_STOP", "SCAN", "BYPASS", "RECOVERY", "FAULT"]
STOP = ["none", "GP21", "Wi-Fi", "broker", "watchdog", "range invalid", "range stale", "too close (<=15 cm)",
        "scan", "motion", "encoder invalid > 300 ms", "task stale", "IMU invalid/calibrating",
        "sonar disabled", "servo fault", "IMU impact (collision flag)"]
SWEEP = ["completed", "GP21/STOP or mission stopped", "Wi-Fi/broker", "encoder", "motion (not stopped/stall/blocked)",
         "sensor (sonar/servo/IMU)", "time cap", "too close", "no target in 16-45 cm"]
NAV_WHY = {41: "line recovery ran out of search moves", 42: "safety stop while running", 43: "motion failed (stall/blocked)",
           44: "forward range invalid while following", 45: "obstacle stop: wheels not stopped within 1 s",
           46: "sweep timeout", 47: "no fresh forward range after the sweep", 48: "sweep found no edge",
           49: "sweep aborted or refused", 50: "head scan: no clearance", 51: "head scan timeout",
           52: "line not found within 5 s", 53: "unknown navigation state",
           54: "adaptive bypass stopped (see the BYPASS lines for the reason)"}


def describe(op):
    if 8 <= op < 24:
        return "STOP: " + STOP[op - 8]
    if 24 <= op < 33:
        return "SWEEP ended: " + SWEEP[op - 24]
    if op in NAV_WHY:
        return "NAV FAULT: " + NAV_WHY[op]
    return None


def main(path):
    rows = [json.loads(line) for line in open(path, encoding="utf-8")]
    last_nav, seen = None, set()
    bypass = bypass_status.BypassStatus()
    for r in rows:
        ts = datetime.datetime.fromtimestamp(r["t"]).strftime("%H:%M:%S.%f")[:-3]
        if "tel" in r:
            t = r["tel"]
            if t["nav_state"] != last_nav:
                last_nav = t["nav_state"]
                name = NAV[last_nav] if last_nav < len(NAV) else str(last_nav)
                print(f"{ts}  {name:13s} front {t['distance']} cm, line {t.get('line_state')}, "
                      f"impacts {t.get('impact_count')}, scan status {t['scan_status']}")
        elif r.get("diag") == "robot_manual_safety_stop":
            key = ("stop", r["f"]["stop_uptime_ms"], r.get("session"))
            if key not in seen:
                seen.add(key)
                code = r["f"]["reason_code"]
                print(f"{ts}    -> STOP: {STOP[code] if code < len(STOP) else code}")
        elif r.get("diag") == "motion_hump_event":
            key = ("impacts", r["f"]["impact_count"], r.get("session"))
            if key not in seen:
                seen.add(key)
                print(f"{ts}    (IMU impact count now {r['f']['impact_count']})")
        elif r.get("diag") == "orientation_health":
            key = ("imu_errors", r["f"]["read_errors"], r.get("session"))
            if r["f"]["read_errors"] and key not in seen:
                seen.add(key)
                print(f"{ts}    (IMU read errors now {r['f']['read_errors']})")
        elif (r.get("diag") == "command_outcome" and r["f"].get("opcode") == 3 and r["f"].get("outcome") == 3
              and r["f"]["operation"] in bypass_status.OPERATIONS):
            # Adaptive bypass status: print state, decision and reason changes.
            changed = bypass.ingest(dict(event="command_outcome", fields=dict(r["f"]), session_id=r.get("session")),
                                    r["t"])
            if {"state", "reason", "event_seq", "plan"} & set(changed):
                f = bypass.fields
                extra = ""
                if f.get("closest_cm"):
                    extra += f", nearest {f['closest_cm']} cm"
                if f.get("edge_hi_cm"):
                    extra += f", edge {f['edge_lo_cm']}-{f['edge_hi_cm']} cm from line"
                if f.get("end_hi_cm"):
                    extra += f", length {f['end_lo_cm']}-{f['end_hi_cm']} cm"
                if "lateral_mm" in f:
                    extra += f", at {f['lateral_mm']} mm / {f.get('along_mm', 0)} mm"
                print(f"{ts}    BYPASS {bypass.summary()}{extra}")
        elif r.get("diag") == "command_outcome" and r["f"].get("opcode") == 3:
            text = describe(r["f"]["operation"])
            key = (r["f"]["operation"], r["f"]["command_sequence"], r.get("session"))
            if text and key not in seen:
                seen.add(key)
                print(f"{ts}    -> {text}")


if __name__ == "__main__":
    for name in sys.argv[1:]:
        print("##", name)
        main(name)
