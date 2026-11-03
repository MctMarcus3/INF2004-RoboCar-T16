"""Verify committed flash images and their application sources with stdlib only."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def source_digest(path, normalized=True):
    content = path.read_bytes()
    return hashlib.sha256(content.replace(b"\r\n", b"\n") if normalized else content).hexdigest()


def check(root=None):
    root = Path(root or ROOT)
    allowed = {"robocar_full_system.uf2", "robocar_mqtt_bench.uf2",
               "robocar_full_system_v2.uf2", "robocar_mqtt_bench_v2.uf2", "robocar_line_follow_test.uf2"}
    extra = {path.name for path in (root/"firmware").glob("*.uf2")} - allowed
    if extra:
        raise ValueError("Unverified extra UF2 in firmware/: " + ", ".join(sorted(extra)))
    for image, manifest_name, manual, line in (
            ("robocar_full_system.uf2", "firmware_manifest.json", False, False),
            ("robocar_mqtt_bench.uf2", "manual-firmware-manifest.json", True, False),
            ("robocar_line_follow_test.uf2", "line-test-firmware-manifest.json", False, True)):
        manifest = json.loads((root/"validation"/manifest_name).read_text())
        normalized = manifest.get("source_hash_encoding") == "crlf_to_lf"
        content = (root/"firmware"/image).read_bytes()
        if hashlib.sha256(content).hexdigest() != manifest["uf2_sha256"]:
            raise ValueError("Flash image checksum mismatch: " + image)
        if len(content) != manifest["uf2_bytes"] or manifest["mqtt_manual_test_linked"] != manual:
            raise ValueError("Flash image configuration mismatch: " + image)
        if manifest.get("line_follow_test_linked", False) != line:
            raise ValueError("Flash image line-test configuration mismatch: " + image)
        aliases = [] if line else [image.replace(".uf2", "_v2.uf2")]
        if manifest.get("canonical_uf2") != image or manifest.get("uf2_aliases") != aliases:
            raise ValueError("Release names/aliases are unverified; run publish_firmware.py: " + image)
        for alias in aliases:
            path = root/"firmware"/alias
            if not path.is_file() or path.read_bytes() != content:
                raise ValueError("Firmware alias differs from verified canonical image: " + alias)
        for filename, expected in manifest["application_and_integration_source_sha256"].items():
            if source_digest(root/filename, normalized) != expected:
                raise ValueError("Application source differs from image: " + filename)
        if source_digest(root/"robot_protocol.py", normalized) != manifest["python_protocol_sha256"]:
            raise ValueError("Shared desktop codec differs from the verified image")
        if "debug_protocol_sha256" in manifest and source_digest(root/"debug_protocol.py", normalized) != manifest["debug_protocol_sha256"]:
            raise ValueError("Diagnostic desktop codec differs from verified image")
        print("Verified", image, manifest["uf2_sha256"])


if __name__ == "__main__":
    check()
