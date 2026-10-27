"""Verify committed flash images and their application sources with stdlib only."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def source_digest(path, normalized=True):
    content = path.read_bytes()
    return hashlib.sha256(content.replace(b"\r\n", b"\n") if normalized else content).hexdigest()


def check():
    for image, manifest_name, manual in (
            ("robocar_full_system.uf2", "firmware_manifest.json", False),
            ("robocar_mqtt_bench.uf2", "manual-firmware-manifest.json", True)):
        manifest = json.loads((ROOT/"validation"/manifest_name).read_text())
        normalized = manifest.get("source_hash_encoding") == "crlf_to_lf"
        content = (ROOT/"firmware"/image).read_bytes()
        if hashlib.sha256(content).hexdigest() != manifest["uf2_sha256"]:
            raise ValueError("Flash image checksum mismatch: " + image)
        if len(content) != manifest["uf2_bytes"] or manifest["mqtt_manual_test_linked"] != manual:
            raise ValueError("Flash image configuration mismatch: " + image)
        for filename, expected in manifest["application_and_integration_source_sha256"].items():
            if source_digest(ROOT/filename, normalized) != expected:
                raise ValueError("Application source differs from image: " + filename)
        if source_digest(ROOT/"robot_protocol.py", normalized) != manifest["python_protocol_sha256"]:
            raise ValueError("Shared desktop codec differs from the verified image")
        if "debug_protocol_sha256" in manifest and source_digest(ROOT/"debug_protocol.py", normalized) != manifest["debug_protocol_sha256"]:
            raise ValueError("Diagnostic desktop codec differs from verified image")
        print("Verified", image, manifest["uf2_sha256"])


if __name__ == "__main__":
    check()
