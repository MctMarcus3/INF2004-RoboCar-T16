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
from sonar_profile import analyze_profile, analyze_targeted_profile, coarse_scan
binary = root / "tests" / ("test_diagnostic_scan.exe" if sys.platform == "win32" else "test_diagnostic_scan")
run = subprocess.run([str(binary)], check=True, capture_output=True, text=True)
cases = []
median_cases = []
for line in run.stdout.splitlines():
    if not line.startswith(("COARSE_PACKET ", "MEDIAN_PACKET ")): continue
    packet = bytes.fromhex(line.split()[1])
    assert len(packet) == 135 and wire.FULL_BITS == 1075
    data = wire.decode_telemetry(packet)
    refined = data["scan_progress"] == 16
    assert coarse_scan(data) != refined and data["scan_progress"] in (5,10,16) and data["profile_ready"]
    assert data["scan_targeted"]
    assert not data["profile_valid"] and not data["width_valid"]
    assert not data["running"] and not data.get("manual", 0) and data["safety_stop"]
    assert not data["auto_scan_enabled"]
    ranges = data["scan_distances_cm"]
    analysis = analyze_profile(ranges, coarse=not refined, ready=True)
    assert len(analysis.points) == data["scan_valid_rays"]
    if not refined:
        assert all(not value for i, value in enumerate(ranges) if i % 3)
        assert len(analysis.invalid_indices) == 5-data["scan_valid_rays"]
        assert not analysis.width_available and analysis.estimated_width_cm is None
    if data.get("fine_start_deg"):
        stage3 = analyze_targeted_profile(data)
        assert stage3.width_available == bool(data["apparent_width_available"])
        if stage3.width_available:
            assert abs(stage3.estimated_width_cm-data["apparent_width_cm"]) <= 1
    if line.startswith("MEDIAN_PACKET "):
        expected = [22,33,44,55,66]
        if data["sequence"] == 16:
            expected[2] = 0
        assert [ranges[i] for i in (0,3,6,9,12)] == expected
        assert data["scan_valid_rays"] == sum(value > 0 for value in expected)
        assert data["scan_status"] == (4 if data["sequence"] == 16 else 3)
        assert data["fine_start_deg"] == 30 and data["fine_distances_cm"] == [29,30,31,32,33]
        assert data["closest_angle_deg"] == 30 and data["closest_distance_cm"] == 29
        median_cases.append(data["sequence"])
    else:
        cases.append((data["scan_valid_rays"],data["scan_status"]))
assert cases == [(5,3),(10,4),(0,5)]
assert median_cases == [14,15,16]
print("Acquisition/C/Python targeted profiles: coarse, fine and optional follow-up medians in 1075 bits / 135 bytes.")
print("Per-angle medians survive binary encoding/desktop decoding: outliers, invalid-echo retries and insufficient-sample rejection.")
