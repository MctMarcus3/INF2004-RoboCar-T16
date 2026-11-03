"""Verify a built profile, then refresh its canonical image and v2 alias.

File preparation only. Never opens a COM port, discovers a Pico drive or flashes.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def publish(manual=False, root=None, line=False):
    if manual and line:
        raise ValueError("Manual and line-test profiles are mutually exclusive")
    root = Path(root or ROOT).resolve()
    stem = "robocar_line_follow_test" if line else "robocar_mqtt_bench" if manual else "robocar_full_system"
    manifest = root / "validation" / ("line-test-firmware-manifest.json" if line else "manual-firmware-manifest.json" if manual else "firmware_manifest.json")
    built = root / "build_make" / (stem + ".uf2")
    command = [sys.executable, str(root / "tools/verify_firmware.py"),
               "--elf", str(built.with_suffix(".elf")), "--uf2", str(built), "--output", str(manifest)]
    if manual:
        command.append("--manual-test")
    if line:
        command.append("--line-follow-test")
    subprocess.run(command, cwd=root, check=True)
    content = built.read_bytes()
    metadata = json.loads(manifest.read_text(encoding="utf-8"))
    if hashlib.sha256(content).hexdigest() != metadata["uf2_sha256"]:
        raise ValueError("Built UF2 changed after ELF verification; rebuild/publish again")
    names = (stem + ".uf2",) if line else (stem + ".uf2", stem + "_v2.uf2")
    (root / "firmware").mkdir(exist_ok=True)
    for name in names:
        destination = root / "firmware" / name
        temporary = destination.with_suffix(".uf2.tmp")
        temporary.write_bytes(content)
        temporary.replace(destination)
    metadata["uf2_aliases"] = list(names[1:])
    metadata["canonical_uf2"] = names[0]
    temporary = manifest.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    temporary.replace(manifest)
    print("Prepared for manual flashing:", ", ".join(names))
    return metadata


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manual-test", action="store_true")
    parser.add_argument("--line-follow-test", action="store_true")
    args = parser.parse_args()
    publish(args.manual_test, line=args.line_follow_test)
