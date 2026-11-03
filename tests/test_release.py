"""Release handoff guards using synthetic bytes, never a board or real image."""
import contextlib
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from check_release import check
from publish_firmware import publish


class ReleaseTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory(prefix="release-test-",dir=Path(__file__).resolve().parent)
        self.addCleanup(self.folder.cleanup)
        self.root = Path(self.folder.name)
        for name in ("firmware","validation","app_program","build_make"):
            (self.root/name).mkdir()
        for name in ("robot_protocol.py","debug_protocol.py","app_program/motor.c"):
            (self.root/name).write_text("fixture source\n",encoding="utf-8")
        self.digest = hashlib.sha256(b"fixture source\n").hexdigest()
        for stem,manual in (("robocar_full_system",False),("robocar_mqtt_bench",True),("robocar_line_follow_test",False)):
            content = stem.encode("ascii")
            is_line = stem == "robocar_line_follow_test"
            for suffix in ((".uf2",) if is_line else (".uf2","_v2.uf2")):
                (self.root/"firmware"/(stem+suffix)).write_bytes(content)
            metadata = dict(uf2_sha256=hashlib.sha256(content).hexdigest(),uf2_bytes=len(content),
                mqtt_manual_test_linked=manual,source_hash_encoding="crlf_to_lf",
                application_and_integration_source_sha256={"app_program/motor.c":self.digest},
                python_protocol_sha256=self.digest,debug_protocol_sha256=self.digest,
                line_follow_test_linked=is_line,
                canonical_uf2=stem+".uf2",uf2_aliases=[] if is_line else [stem+"_v2.uf2"])
            name="line-test-firmware-manifest.json" if is_line else "manual-firmware-manifest.json" if manual else "firmware_manifest.json"
            (self.root/"validation"/name).write_text(json.dumps(metadata),encoding="utf-8")

    def validate(self):
        with contextlib.redirect_stdout(io.StringIO()): check(self.root)

    def test_matching_sources_and_both_aliases_pass(self):
        self.validate()

    def test_source_edit_requires_rebuild(self):
        (self.root/"app_program/motor.c").write_text("changed wiring\n",encoding="utf-8")
        with self.assertRaisesRegex(ValueError,"Application source differs"):
            self.validate()

    def test_v2_alias_cannot_silently_point_to_other_firmware(self):
        (self.root/"firmware/robocar_mqtt_bench_v2.uf2").write_bytes(b"old image")
        with self.assertRaisesRegex(ValueError,"alias differs"):
            self.validate()

    def test_new_unverified_filename_is_rejected(self):
        (self.root/"firmware/experimental.uf2").write_bytes(b"unknown")
        with self.assertRaisesRegex(ValueError,"Unverified extra UF2"):
            self.validate()

    def test_line_image_cannot_be_labelled_as_assessment(self):
        path = self.root/"validation/line-test-firmware-manifest.json"
        metadata = json.loads(path.read_text())
        metadata["line_follow_test_linked"] = False
        path.write_text(json.dumps(metadata), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "line-test configuration"):
            self.validate()

    def test_line_publish_has_one_name_and_explicit_verification_flag(self):
        built = self.root/"build_make/robocar_line_follow_test.uf2"
        built.write_bytes(b"verified line test fixture")
        path = self.root/"validation/line-test-firmware-manifest.json"
        def verify(command, **kwargs):
            self.assertIn("--line-follow-test", command)
            self.assertNotIn("--manual-test", command)
            doc = json.loads(path.read_text())
            doc.update(uf2_sha256=hashlib.sha256(built.read_bytes()).hexdigest(), uf2_bytes=built.stat().st_size)
            path.write_text(json.dumps(doc), encoding="utf-8")
        with patch("publish_firmware.subprocess.run", side_effect=verify), contextlib.redirect_stdout(io.StringIO()):
            publish(False, self.root, line=True)
        self.validate()
        self.assertFalse((self.root/"firmware/robocar_line_follow_test_v2.uf2").exists())

    def test_missing_alias_manifest_is_rejected(self):
        path=self.root/"validation/firmware_manifest.json"
        metadata=json.loads(path.read_text())
        del metadata["uf2_aliases"]
        path.write_text(json.dumps(metadata),encoding="utf-8")
        with self.assertRaisesRegex(ValueError,"aliases are unverified"):
            self.validate()

    def test_failed_elf_verification_cannot_overwrite_a_release(self):
        original=(self.root/"firmware/robocar_full_system.uf2").read_bytes()
        with patch("publish_firmware.subprocess.run",side_effect=subprocess.CalledProcessError(1,"verify")):
            with self.assertRaises(subprocess.CalledProcessError): publish(False,self.root)
        self.assertEqual((self.root/"firmware/robocar_full_system.uf2").read_bytes(),original)

    def test_successful_publish_refreshes_both_names_for_selected_profile(self):
        built=self.root/"build_make/robocar_mqtt_bench.uf2"
        built.write_bytes(b"new verified fixture")
        metadata=self.root/"validation/manual-firmware-manifest.json"
        def verify(command,**kwargs):
            self.assertIn("--manual-test",command)
            doc=json.loads(metadata.read_text())
            doc.update(uf2_sha256=hashlib.sha256(built.read_bytes()).hexdigest(),uf2_bytes=built.stat().st_size)
            metadata.write_text(json.dumps(doc),encoding="utf-8")
        with patch("publish_firmware.subprocess.run",side_effect=verify),contextlib.redirect_stdout(io.StringIO()):
            publish(True,self.root)
        self.validate()

    def test_image_changed_after_verification_does_not_overwrite_canonical(self):
        (self.root/"build_make/robocar_full_system.uf2").write_bytes(b"not the verified bytes")
        original=(self.root/"firmware/robocar_full_system.uf2").read_bytes()
        with patch("publish_firmware.subprocess.run"),self.assertRaisesRegex(ValueError,"changed after ELF"):
            publish(False,self.root)
        self.assertEqual((self.root/"firmware/robocar_full_system.uf2").read_bytes(),original)


if __name__ == "__main__": unittest.main()
