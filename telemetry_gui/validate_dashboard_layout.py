"""Repeat strict synthetic layout checks with fresh Qt scale-factor processes."""
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import subprocess
import sys


def main():
    directory = Path(__file__).resolve().parent
    results = []
    for scale in ("1", "1.25", "1.5"):
        environment = dict(os.environ, QT_QPA_PLATFORM="offscreen", QT_SCALE_FACTOR=scale,
                           PYTHONIOENCODING="utf-8")
        result = subprocess.run([sys.executable, "-m", "unittest", "-q", "test_dashboard_layout", "test_sensor_workflows", "test_targeted_scan", "test_obstacle_profiling"],
            cwd=directory, env=environment, capture_output=True, text=True, encoding="utf-8")
        results.append(dict(qt_scale_factor=scale, passed=result.returncode == 0,
                            output=result.stdout + result.stderr))
    report = dict(executed_utc=datetime.now(timezone.utc).isoformat(),
        scope="Measured offscreen Qt widget rectangles, scrolling and synthetic data; no monitor/robot/USB/MQTT I/O",
        logical_window_sizes=[[800, 600], [1024, 768], [1366, 768], [1920, 1080]],
        pages=["All sensors overview", "Ultrasonic", "IMU / terrain", "Debug logs", "Connection / USB", "Calibration dialog"],
        assertions=["requested window size retained", "manual controls stay visible and do not overlap",
                    "no horizontal scrolling in pages", "data card labels do not overlap",
                    "long readiness text remains in its panel", "stale sensor ages advance without changing source snapshot",
                    "estimated acoustic width, observed span and physical width are separate",
                    "hardware confirmation UI removed"],
        runs=results, all_passed=all(row["passed"] for row in results))
    target = directory.parent / "validation/gui-layout-tests.json"
    target.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(dict(all_passed=report["all_passed"], scales=len(results), report=str(target))))
    return 0 if report["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
