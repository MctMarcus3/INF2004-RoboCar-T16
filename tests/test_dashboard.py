"""Run the desktop binary/profile/liveness suite using its own environment.

The old callback test targeted the retired remote-driving curses dashboard.
The native GUI tests use its Paho/PySide6/pyserial environment and offscreen Qt;
no real display, network or robot is required. Real-broker integration is tested
separately by telemetry_gui/integration_test.py.
"""
from pathlib import Path
import subprocess
import sys

gui = Path(__file__).resolve().parents[1] / "telemetry_gui"
candidates = (gui / ".venv" / "Scripts" / "python.exe", gui / ".venv" / "bin" / "python")
python = next((path for path in candidates if path.is_file()), Path(sys.executable))
result = subprocess.run([str(python), "-m", "unittest", "-v", "test_telemetry", "test_manual_controls", "test_obstacle_view", "test_sensor_logging"], cwd=gui)
raise SystemExit(result.returncode)
