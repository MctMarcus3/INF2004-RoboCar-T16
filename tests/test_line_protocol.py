"""Actual C-produced line-test frames -> matching Python decoder, no network."""
from pathlib import Path
import subprocess
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import robot_protocol as protocol
binary = Path(__file__).with_name("test_line_follow_test" + (".exe" if sys.platform == "win32" else ""))
run = subprocess.run([str(binary), "--telemetry"], check=True, capture_output=True, text=True)
states = []
for line in run.stdout.splitlines():
    if not line.startswith("LINE_PACKET "): continue
    packet = bytes.fromhex(line.split()[1])
    assert len(packet) == protocol.FULL_BYTES == 128
    data = protocol.decode_telemetry(packet)
    states.append(data["nav_state"])
    assert data["manual_test_enabled"] == 0 and data["range_valid"] == 0
    assert data["running"] == (data["nav_state"] == 13)
assert states == [12, 13, 14]
print("Three real C line-test state frames decoded in Python; unchanged 1022-bit/128-byte layout.")
