#!/usr/bin/env python3
"""Verify restored PC history by member contents, without extracting or using SSH."""
import hashlib
import importlib.util
from pathlib import Path
import tempfile
import tarfile
import unittest

spec = importlib.util.spec_from_file_location("q1_archive", Path(__file__).resolve().parents[1] / "scripts/q1/archive-previous-deployment.py")
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)


class HistoryArchive(unittest.TestCase):
    def test_history_hardlinks_verify_contents_and_changed_contents_are_rejected(self):
        # A tar writer may preserve existing hardlinks among copied old runtime files.
        # Rejecting a valid hardlink prevents a verified archive of that real tree.
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder)
            first = base / "first"
            first.write_bytes(b"old runtime")
            second = base / "second"
            second.hardlink_to(first)
            archive = base / "history.tar.gz"
            with tarfile.open(archive, "w:gz") as stream:
                stream.add(first, arcname="home/run/q1-supermimic/first")
                stream.add(second, arcname="home/run/q1-supermimic/second")
            entries = [{"path": "/home/run/q1-supermimic/" + name, "type": "file", "mode": 0o644, "uid": first.stat().st_uid, "gid": first.stat().st_gid, "size": 11, "sha256": hashlib.sha256(b"old runtime").hexdigest()} for name in ("first", "second")]
            self.assertEqual(tool.verify_archive(archive, entries), 2)
            entries[1]["sha256"] = hashlib.sha256(b"new runtime").hexdigest()
            with self.assertRaises(ValueError):
                tool.verify_archive(archive, entries)

    def test_self_referencing_hardlink_is_rejected_without_following_it(self):
        with tempfile.TemporaryDirectory() as folder:
            archive = Path(folder) / "self.tar.gz"
            name = "home/run/q1-supermimic/file"
            info = tarfile.TarInfo(name)
            info.type, info.linkname, info.mode = tarfile.LNKTYPE, name, 0o600
            with tarfile.open(archive, "w:gz") as stream:
                stream.addfile(info)
            entry = {"path": "/" + name, "type": "file", "mode": 0o600, "uid": 0, "gid": 0, "size": 1, "sha256": hashlib.sha256(b"x").hexdigest()}
            with self.assertRaises(ValueError):
                tool.verify_archive(archive, [entry])

    def test_missing_or_unexpected_member_prevents_history_verification(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder)
            data = base / "file"
            data.write_bytes(b"x")
            archive = base / "history.tar.gz"
            with tarfile.open(archive, "w:gz") as stream:
                stream.add(data, arcname="home/run/q1-supermimic/file")
            entry = {"path": "/home/run/q1-supermimic/file", "type": "file", "mode": 0o644, "uid": data.stat().st_uid, "gid": data.stat().st_gid, "size": 1, "sha256": hashlib.sha256(b"x").hexdigest()}
            with self.assertRaises(ValueError):
                tool.verify_archive(archive, [])
            other = {**entry, "path": "/home/run/q1-supermimic/missing"}
            with self.assertRaises(ValueError):
                tool.verify_archive(archive, [entry, other])


if __name__ == "__main__":
    unittest.main()
