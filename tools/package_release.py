"""Package public source, matching GUI, test evidence and verified UF2.

Uses Git's public-file inventory and an explicit desktop allowlist. Local
credentials, password sidecars, virtual environments and compiled host tests
are never included. No robot I/O takes place.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import zipfile
from check_release import check, source_digest

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT
GUI_FILES = (".gitignore", "README.md", "requirements.txt", "config.example.json",
             "common.py", "dashboard.py", "credential_store.py", "provision_robot.py",
             "simulator.py", "test_telemetry.py", "integration_test.py", "integration-results.json",
             "run_dashboard.cmd", "start_local_broker.ps1", "dashboard-integrated-preview.png")
GUI_FILES += ("manual_controls.py", "test_manual_controls.py", "manual_integration_test.py",
              "manual-integration-results.json", "manual-controls-preview.png")
GUI_FILES += ("setup_dashboard.cmd", "run_broker.cmd")
GUI_FILES += ("dashboard_theme.py", "obstacle_view.py", "sonar_profile.py",
              "sensor_logging.py", "debug_log_panel.py", "test_dashboard_layout.py",
              "test_sonar_estimate.py")
GUI_FILES += ("sensor_workflows.py", "test_sensor_workflows.py", "test_manual_outcomes.py",
              "feature_integration_test.py", "render_dashboard_preview.py", "validate_dashboard_layout.py",
              "dashboard-calibration-preview.png")
GUI_FILES += ("drive_pad.py", "test_drive_pad.py", "sensor_readouts.py", "test_sensor_readouts.py",
              "render_sonar_preview.py", "test_dashboard_network.py")
GUI_FILES += ("operator_requests.py", "calibration_checks.py", "test_operator_feedback.py")
GUI_FILES += ("test_targeted_scan.py", "test_obstacle_profiling.py")
PRIVATE_CONFIG = {"wifi_credentials.h", "network_config.h", "mqtt_broker.h",
                  "tcp_test_config.h", "udp_test_config.h"}
EXCLUDED_SUFFIXES = {".exe", ".elf", ".uf2", ".o", ".d", ".map", ".zip", ".log", ".secrets"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-directory", type=Path, default=BASE / "deliverables")
    args = parser.parse_args()
    check()
    manifest = json.loads((ROOT / "validation/firmware_manifest.json").read_text())
    firmware = ROOT / "firmware/robocar_full_system.uf2"
    if hashlib.sha256(firmware.read_bytes()).hexdigest() != manifest["uf2_sha256"]:
        raise ValueError("Firmware changed after verification")
    for name, expected in manifest["application_and_integration_source_sha256"].items():
        if source_digest(ROOT/name, manifest.get("source_hash_encoding") == "crlf_to_lf") != expected:
            raise ValueError("Source changed after verification: " + name)
    if not json.loads((ROOT / "validation/host-tests.json").read_text())["all_passed"]:
        raise ValueError("Host verification is not passing")
    names = subprocess.check_output(["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z"],
                                    cwd=ROOT).decode().split("\0")
    files = {}
    for name in names:
        path = ROOT / name
        if (not name or not path.is_file() or path.suffix.lower() in EXCLUDED_SUFFIXES or
                (path.parent == ROOT / "config" and path.name in PRIVATE_CONFIG) or
                any(part.startswith("representation_") for part in path.relative_to(ROOT).parts[:-1])):
            continue
        files["INF2004-RoboCar/" + path.relative_to(ROOT).as_posix()] = path
    for name in GUI_FILES:
        path = BASE / "telemetry_gui" / name
        if not path.is_file():
            raise ValueError("Missing desktop deliverable: " + name)
        files["INF2004-RoboCar/telemetry_gui/" + name] = path
    files["INF2004-RoboCar/firmware/robocar_full_system.uf2"] = firmware
    files["INF2004-RoboCar/firmware/robocar_full_system_v2.uf2"] = ROOT / "firmware/robocar_full_system_v2.uf2"
    bench = ROOT / "firmware/robocar_mqtt_bench.uf2"
    if bench.is_file():
        bench_manifest = json.loads((ROOT / "validation/manual-firmware-manifest.json").read_text())
        if hashlib.sha256(bench.read_bytes()).hexdigest() != bench_manifest["uf2_sha256"]:
            raise ValueError("Bench firmware changed after verification")
        files["INF2004-RoboCar/firmware/robocar_mqtt_bench.uf2"] = bench
        files["INF2004-RoboCar/firmware/robocar_mqtt_bench_v2.uf2"] = ROOT / "firmware/robocar_mqtt_bench_v2.uf2"
    release_date = manifest["verified_utc"][:10]
    files["INF2004-RoboCar/firmware/robocar_line_follow_test.uf2"] = ROOT / "firmware/robocar_line_follow_test.uf2"
    readme = ("CSC16 verified software integration, " + release_date + "\n\n"
              "Start with INF2004-RoboCar/SETUP.md.\n"
              "First flash firmware/robocar_mqtt_bench.uf2 manually for raised-wheel direction/STOP checks.\n"
              "Use firmware/robocar_full_system.uf2 for autonomous checks after the bench tests. No automatic flashing.\n"
              "Firmware boots DISARMED with sonar acquisition enabled for the operator-confirmed wiring.\n"
              "Optional MQTT movement uses robocar_mqtt_bench.uf2 and docs/MQTT_MANUAL_TEST.md; default firmware rejects driving.\n"
              "The _v2 UF2 files are identical verified aliases of the corresponding canonical images.\n"
              "A separate robocar_line_follow_test.uf2 supports a local five-second IR test WITHOUT obstacle protection; read docs/LINE_FOLLOW_TEST.md first.\n"
              "Hardware accuracy/tuning/course operation are unverified; apparent width is uncalibrated.\n"
              "Install desktop dependencies from telemetry_gui/requirements.txt on a new PC.\n"
              "telemetry_gui is inside the repository. Local credentials and environments are excluded.\n"
              "UF2 SHA256: " + manifest["uf2_sha256"] + "\n")
    args.output_directory.mkdir(parents=True, exist_ok=True)
    destination = args.output_directory / ("CSC16-integrated-" + release_date.replace("-", "") + "-" + manifest["uf2_sha256"][:8] + ".zip")
    hashes = {name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in sorted(files.items())}
    with zipfile.ZipFile(destination, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as archive:
        for name, path in sorted(files.items()):
            archive.write(path, name)
        archive.writestr("START_HERE.txt", readme)
        archive.writestr("PUBLIC_FILES_SHA256.json", json.dumps(hashes, indent=2) + "\n")
    with zipfile.ZipFile(destination) as archive:
        if archive.testzip() is not None:
            raise ValueError("ZIP verification failed")
        if archive.read("INF2004-RoboCar/firmware/robocar_full_system.uf2") != firmware.read_bytes():
            raise ValueError("Packaged firmware does not match verified artifact")
    print(f"Packaged {len(files)} public files: {destination}")
    print("ZIP SHA256 " + hashlib.sha256(destination.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
