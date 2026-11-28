#!/usr/bin/env python3
"""Read-only SSH tooling integrity and cache ownership regressions; no SSH needed."""
import hashlib
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

spec = importlib.util.spec_from_file_location("q1_inspect_tool", Path(__file__).resolve().parents[1] / "scripts/q1/inspect-sdk-ssh.py")
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)


class SdkTools(unittest.TestCase):
    def test_private_cache_updates_and_disconnect_removes_live_status(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "state.json"
            cache = tool.StateCache(path)
            cache.write(tool.envelope({"mode": "READ_ONLY", "native": None}, True))
            self.assertTrue(json.loads(path.read_text())["connected"])
            self.assertEqual(path.stat().st_mode & 0o777, 0o600)
            cache.write(tool.envelope(error="readonly_session_ended"))
            self.assertFalse(json.loads(path.read_text())["connected"])
            cache.close()
            self.assertEqual(list(Path(folder).glob("*.tmp")), [])

    def test_cache_rejects_unrelated_files_symlinks_and_second_owner(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "state.json"
            path.write_text('{"unrelated": true}')
            with self.assertRaises(ValueError):
                tool.StateCache(path)
            path.unlink()
            target = Path(folder) / "target"
            target.write_text("operator data")
            path.symlink_to(target)
            with self.assertRaises(ValueError):
                tool.StateCache(path)
            path.unlink()
            cache = tool.StateCache(path)
            with self.assertRaises((ValueError, BlockingIOError)):
                tool.StateCache(path)
            cache.close()
            self.assertEqual(target.read_text(), "operator data")

    def test_manifest_rejects_changed_file(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder)
            names = ["bin/q1-sdk-inspect", "run", "config/source.readonly.json"]
            lines = []
            for name in names:
                path = base / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(b"fixture")
                lines.append(hashlib.sha256(b"fixture").hexdigest() + "  " + name)
            (base / "SHA256SUMS").write_text("\n".join(lines) + "\n")
            self.assertEqual(len(tool.verify_package(base)), 64)
            (base / "run").write_bytes(b"changed")
            with self.assertRaises(ValueError):
                tool.verify_package(base)


if __name__ == "__main__":
    unittest.main()
