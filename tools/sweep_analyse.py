"""Summarise bench width sweeps recorded by tools/sweep_record.py.

For every sweep: the robot's reported width and raw edge offsets, then for the
right-edge (progress 3) and left-edge (progress 11) passes the reverse distance
and every logged sonar ping with the firmware's decision (f face, P past-edge,
a ambiguous, R reference reset, - ignored; firmware from 11 Nov 04:xx onward). Note: the robot's diagnostic queue can still drop
pings near the edges, so the firmware may have seen pings this log lacks.

    telemetry_gui/.venv/bin/python tools/sweep_analyse.py validation/width-sweep-bench/*.jsonl
"""
import json
import sys


def edge(value):
    return value - 201 if value else None  # wire: 0 = not found, else offset_mm + 201


def sweeps(rows):
    found, current = [], None
    for index, row in enumerate(rows):
        if "tel" not in row:
            continue
        if row["tel"]["diagnostic_scan"]:
            if current is None:
                current = [index, index]
                found.append(current)
            current[1] = index
        else:
            current = None
    return found


def analyse(path):
    rows = [json.loads(line) for line in open(path, encoding="utf-8")]
    print(f"## {path}")
    for start, end in sweeps(rows):
        seg = [rows[j]["tel"] for j in range(start, end + 1) if "tel" in rows[j]]
        after = [rows[j]["tel"] for j in range(end, min(len(rows), end + 60))
                 if "tel" in rows[j] and not rows[j]["tel"]["diagnostic_scan"]]
        result = after[0] if after else {}
        print(f"=== width {result.get('apparent_width_cm')} cm (available {result.get('apparent_width_available')}),"
              f" status {result.get('scan_status')}, R {edge(result.get('right_clearance_cm'))} mm,"
              f" L {edge(result.get('left_clearance_cm'))} mm, start {result.get('closest_distance_cm')} cm")
        for progress, following, side in ((3, (4, 5), "R"), (11, (12, 13), "L")):
            window = [t for t in seg if t["scan_progress"] == progress]
            nxt = [t for t in seg if t["scan_progress"] in following]
            if not window:
                continue
            stop = nxt[0] if nxt else window[-1]
            left0, right0 = window[0]["left_distance_mm"], window[0]["right_distance_mm"]
            reversed_mm = -((stop["left_distance_mm"] - left0) + (stop["right_distance_mm"] - right0)) / 2
            u0, u1 = window[0]["uptime_ms"], stop["uptime_ms"]
            logged = [(r["f"]["raw_cm"], r["f"]["attempt"], r["f"]["angle_deg"]) for r in rows[start:end + 60]
                      if r.get("diag") == "raw_echo" and r["f"]["phase"] == 3 and u0 - 100 <= r["up"] <= u1 + 100]
            # Firmware decision for ping k arrives with ping k+1 (attempt field):
            # f face, P past-edge, a ambiguous, R reference reset, - ignored.
            letters = {1: "f", 2: "P", 3: "a", 4: "R", 5: "-"}
            # From 12 Nov firmware the angle field carries the previous ping's
            # sensor lateral position (90 + mm/2); shown as @mm.
            positions = "--positions" in sys.argv
            shown = [f"{cm}{letters.get(logged[k + 1][1], '?') if k + 1 < len(logged) else ''}"
                     + (f"@{(logged[k + 1][2] - 90) * 2:+d}" if positions and k + 1 < len(logged) else "")
                     for k, (cm, _, _) in enumerate(logged)]
            print(f"   {side} pass: reversed {reversed_mm:.0f} mm, {len(logged)} logged pings "
                  f"(cm + decision; 0 = no echo): {' '.join(shown)}")


if __name__ == "__main__":
    for name in sys.argv[1:]:
        if not name.startswith("--"):
            analyse(name)
