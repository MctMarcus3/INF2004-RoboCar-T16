"""Callback tests with fake optional libraries; no broker/network activity."""
import importlib.util
import sys
import types
from pathlib import Path

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root))
for name in ("curses", "paho", "paho.mqtt", "paho.mqtt.client"):
    sys.modules[name] = types.ModuleType(name)
sys.modules["paho"].mqtt = sys.modules["paho.mqtt"]
sys.modules["paho.mqtt"].client = sys.modules["paho.mqtt.client"]
spec = importlib.util.spec_from_file_location("dashboard", root / "dashboard.py")
dashboard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dashboard)
frame = bytes.fromhex("aa556edc00803efae803b509f9e359d14860ea72fb870c951d02")
message = types.SimpleNamespace(payload=frame, retain=False)
dashboard.on_message(None, None, message)
assert dashboard.telemetry_data["left_speed"] == -100
stamp = dashboard.telemetry_data["last_seen"]
assert stamp is not None
dashboard.on_message(None, None, message)
assert dashboard.telemetry_data["last_seen"] == stamp  # duplicate is not fresh
message.retain = True
dashboard.on_message(None, None, message)
assert not dashboard.telemetry_data["valid"]
assert dashboard.telemetry_data["last_seen"] == stamp
dashboard.on_disconnect(None, None, 0)  # Paho v1 callback signature
dashboard.on_disconnect(None, None, None, 0, None)  # Paho v2
assert not dashboard.mqtt_connected

spec = importlib.util.spec_from_file_location("calibration", root / "tools/calibrate_encoders.py")
calibration = importlib.util.module_from_spec(spec)
spec.loader.exec_module(calibration)
assert calibration.calibration(0, 1234, 100) == (1234, 1)
assert calibration.calibration(0, 0xffffffff - 9, 100) == (10, -1)
assert calibration.calibration(0xfffffffe, 2, 100) == (4, 1)
for start, end, distance in ((0, 0, 100), (0, 1, 0)):
    try:
        calibration.calibration(start, end, distance)
    except ValueError:
        pass
    else:
        raise AssertionError("Invalid calibration accepted")
print("Dashboard/calibration: binary values, retained/duplicate freshness, callback versions and counter wrap passed.")
