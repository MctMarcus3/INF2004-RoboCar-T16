"""Real acquisition output -> C binary encoder -> desktop interpretation.

The native executable models sensor I/O only; no robot or broker is accessed.
"""
from pathlib import Path
import subprocess
import sys
root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root))
sys.path.insert(0, str(root / "telemetry_gui"))
import robot_protocol as wire
from sonar_profile import analyze_profile, coarse_scan
binary = root / "tests" / ("test_diagnostic_scan.exe" if sys.platform == "win32" else "test_diagnostic_scan")
run = subprocess.run([str(binary)], check=True, capture_output=True, text=True)
cases = []
for line in run.stdout.splitlines():
    if not line.startswith("COARSE_PACKET "): continue
    packet = bytes.fromhex(line.split()[1])
    assert len(packet) == 128 and wire.FULL_BITS == 1022
    data = wire.decode_telemetry(packet)
    assert coarse_scan(data) and data["scan_progress"] == 5 and data["profile_ready"]
    assert not data["profile_valid"] and not data["width_valid"]
    assert not data["running"] and not data.get("manual", 0) and data["safety_stop"]
    assert not data["auto_scan_enabled"]
    ranges = data["scan_distances_cm"]
    assert all(not value for i, value in enumerate(ranges) if i % 3)
    analysis = analyze_profile(ranges, coarse=True, ready=True)
    assert len(analysis.points) == data["scan_valid_rays"]
    assert len(analysis.invalid_indices) == 5-data["scan_valid_rays"]
    assert not analysis.width_available and analysis.estimated_width_cm is None
    cases.append((data["scan_valid_rays"],data["scan_status"]))
assert cases == [(5,3),(4,4),(0,5)]
print("Acquisition/C/Python coarse profiles: valid, partial and no-echo frames preserve five sampled positions, stopped hold and unknown width in unchanged 1022 bits / 128 bytes.")
