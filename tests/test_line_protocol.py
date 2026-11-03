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
    assert data["manual"] == 0
    assert data["act"] == {12:"STANDBY",13:"LINE FOLLOW TEST",14:"TEST ENDED"}[data["nav_state"]]
assert states == [12, 13, 14]
for state in (9, 10, 11):
    data = protocol.decode_telemetry(protocol.encode_telemetry(dict(
        session_id=1234, nav_state=state, manual_test_enabled=1, running=0)))
    assert data["manual"] == 1 and data["act"] == "MANUAL TEST"
print("Three real C line-test state frames decoded in Python; unchanged 1022-bit/128-byte layout.")
