#!/usr/bin/env python3
"""Read-only package activation/rollback tests; isolated files, no SSH or ROS."""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

MODULE = Path(__file__).resolve().parents[1] / "deploy/q1/readonly/manage.py"


class ReadonlyDeployment(unittest.TestCase):
    def setUp(self):
        self.assertTrue(MODULE.exists(), "read-only service activation helper is missing")
        spec = importlib.util.spec_from_file_location("readonly_deployment", MODULE)
        self.tool = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.tool)
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.home = Path(self.folder.name)
        self.state = self.home / ".config/embodied-edge"
        self.state.mkdir(parents=True, mode=0o700)
        (self.state / "runtime.key").write_bytes(b"k" * 32)
        (self.state / "runtime.key").chmod(0o600)

    def package(self, label="first", write=None):
        stage = self.home / ("stage-" + label)
        (stage / "bin").mkdir(parents=True)
        (stage / "config").mkdir()
        (stage / "bin/q1-sdk-server").write_text(label)
        (stage / "run").write_text("#!/usr/bin/env python3\nimport json,sys\nprint(json.dumps(sys.argv[1:]))\n")
        (stage / "run").chmod(0o755)
        (stage / "config/entry.readonly.json").write_text(json.dumps({"source": {}, "write": write}))
        (stage / "config/source.readonly.json").write_text("{}")
        manifest = "".join(hashlib.sha256(p.read_bytes()).hexdigest() + "  " + p.relative_to(stage).as_posix() + "\n" for p in sorted(stage.rglob("*")) if p.is_file())
        (stage / "SHA256SUMS").write_text(manifest)
        identity = hashlib.sha256(manifest.encode()).hexdigest()
        destination = self.home / "embodied-edge-sdk" / identity
        destination.parent.mkdir(exist_ok=True)
        stage.rename(destination)
        return destination

    def test_launch_uses_only_verified_readonly_endpoint_and_private_key(self):
        package = self.package()
        self.tool.activate(self.home, package)
        result = subprocess.run([sys.executable, str(MODULE), "--home", str(self.home), "exec"], text=True, capture_output=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        args = json.loads(result.stdout)
        self.assertEqual(args[0:3], ["q1-sdk-server", "--config", str(package / "config/entry.readonly.json")])
        self.assertEqual(args[5:], ["--readonly-bind", "127.0.0.1:9733", "--key-file", str(self.state / "runtime.key"), "--principal", "policy"])
        self.assertNotIn("--enable-publisher", args)
        self.assertEqual((self.state / "readonly-active.json").stat().st_mode & 0o777, 0o600)

    def test_altered_or_unlisted_package_file_is_never_launched(self):
        package = self.package()
        self.tool.activate(self.home, package)
        (package / "bin/q1-sdk-server").write_text("altered")
        result = subprocess.run([sys.executable, str(MODULE), "--home", str(self.home), "exec"], text=True, capture_output=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(result.stdout, "")
        extra = self.package("extra")
        (extra / "extra").write_text("unlisted")
        with self.assertRaises(ValueError):
            self.tool.activate(self.home, extra)

    def test_write_configuration_and_nonprivate_key_preserve_existing_activation(self):
        good = self.package()
        self.tool.activate(self.home, good)
        before = (self.state / "readonly-active.json").read_bytes()
        bad = self.package("write", {"bind": "127.0.0.1:9733"})
        with self.assertRaises(ValueError):
            self.tool.activate(self.home, bad)
        (self.state / "runtime.key").chmod(0o644)
        with self.assertRaises(ValueError):
            self.tool.activate(self.home, good)
        self.assertEqual((self.state / "readonly-active.json").read_bytes(), before)

    def test_rollback_selects_preserved_revision_and_rechecks_package_before_switch(self):
        first, second = self.package(), self.package("second")
        self.tool.activate(self.home, first)
        self.tool.activate(self.home, second)
        self.tool.rollback(self.home)
        self.assertEqual(self.tool.current(self.home)["package"], str(first))
        self.tool.rollback(self.home)
        self.assertEqual(self.tool.current(self.home)["package"], str(second))
        (first / "run").write_text("changed")
        before = (self.state / "readonly-active.json").read_bytes()
        with self.assertRaises(ValueError):
            self.tool.rollback(self.home)
        self.assertEqual((self.state / "readonly-active.json").read_bytes(), before)

    def test_retiring_archived_record_never_removes_active_release_or_its_package(self):
        first, second = self.package(), self.package("second")
        self.tool.activate(self.home, first)
        self.tool.activate(self.home, second)
        active = json.loads((self.state / "readonly-active.json").read_text())
        with self.assertRaises(ValueError):
            self.tool.retire_record(self.home, active["current"])
        self.tool.retire_record(self.home, active["previous"])
        self.assertEqual(self.tool.current(self.home)["package"], str(second))
        pointer = json.loads((self.state / "readonly-active.json").read_text())
        self.assertIsNone(pointer["previous"])
        self.assertFalse((self.state / "readonly-releases" / (active["previous"] + ".json")).exists())
        self.assertTrue(first.exists(), "configuration retirement must leave package removal to verified archive workflow")

    def test_retirement_preflights_running_process_and_corrupt_package_before_metadata_changes(self):
        first, second = self.package(), self.package("second")
        self.tool.activate(self.home, first)
        self.tool.activate(self.home, second)
        active = json.loads((self.state / "readonly-active.json").read_text())
        before = (self.state / "readonly-active.json").read_bytes()
        record = self.state / "readonly-releases" / (active["previous"] + ".json")
        process = subprocess.Popen(["/bin/sleep", "60"], cwd=first)
        try:
            with self.assertRaises(ValueError):
                self.tool.retire_archived(self.home, second.name, [first.name], [active["previous"]])
        finally:
            process.terminate()
            process.wait()
        self.assertEqual((self.state / "readonly-active.json").read_bytes(), before)
        self.assertTrue(record.exists())
        original = (first / "bin/q1-sdk-server").read_bytes()
        (first / "bin/q1-sdk-server").write_bytes(b"changed")
        with self.assertRaises(ValueError):
            self.tool.retire_archived(self.home, second.name, [first.name], [active["previous"]])
        self.assertEqual((self.state / "readonly-active.json").read_bytes(), before)
        self.assertTrue(record.exists())
        (first / "bin/q1-sdk-server").write_bytes(original)
        result = self.tool.retire_archived(self.home, second.name, [first.name], [active["previous"]])
        self.assertEqual(result["remaining_packages"], [second.name])
        self.assertFalse(first.exists())
        self.assertFalse(record.exists())
        self.assertIsNone(json.loads((self.state / "readonly-active.json").read_text())["previous"])

    def test_symlink_config_and_unrelated_active_file_are_rejected(self):
        package = self.package()
        original = package / "config/entry.readonly.json"
        outside = self.home / "outside.json"
        original.rename(outside)
        original.symlink_to(outside)
        with self.assertRaises(ValueError):
            self.tool.activate(self.home, package)
        good = self.package("good")
        (self.state / "readonly-active.json").write_text('{"operator":true}')
        (self.state / "readonly-active.json").chmod(0o600)
        with self.assertRaises(ValueError):
            self.tool.activate(self.home, good)
        self.assertEqual(json.loads((self.state / "readonly-active.json").read_text()), {"operator": True})


if __name__ == "__main__":
    unittest.main()
