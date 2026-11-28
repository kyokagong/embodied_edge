#!/usr/bin/env python3
"""Installer ownership collisions must be detected before any unit is changed."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace

SPEC = importlib.util.spec_from_file_location("pc_installer", Path(__file__).resolve().parents[1] / "scripts/pico/install-pc-units.py")
INSTALLER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(INSTALLER)
MARKER = "# Managed-By: embodied-edge/scripts/pico/install-pc-units.py\n"


class UnitOwnershipTests(unittest.TestCase):
    def test_different_service_uid_is_rejected_before_any_render_or_install(self):
        with patch.object(INSTALLER.pwd, "getpwnam", return_value=SimpleNamespace(pw_uid=INSTALLER.os.geteuid() + 1)), patch("sys.argv", ["install-pc-units.py", "--bin-dir", "/unused-release/bin", "--user", "other-user"]):
            with self.assertRaisesRegex(ValueError, "must match sealed release owner uid"):
                INSTALLER.main()

    def test_unrelated_collision_prevents_partial_install(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder)
            rendered = base / "rendered"; rendered.mkdir()
            target = base / "units"; target.mkdir()
            first = rendered / "embodied-edge-first.service"; first.write_text(MARKER + "new first")
            last = rendered / "embodied-edge-last.service"; last.write_text(MARKER + "new last")
            unrelated = target / last.name; unrelated.write_text("operator managed unit")
            with self.assertRaises(ValueError):
                INSTALLER.install_units([first, last], target, base / "archives")
            self.assertFalse((target / first.name).exists())
            self.assertEqual(unrelated.read_text(), "operator managed unit")
            self.assertFalse((base / "archives").exists())

    def test_managed_revision_is_archived_before_replacement(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder); rendered = base / "rendered"; rendered.mkdir()
            target = base / "units"; target.mkdir()
            source = rendered / "embodied-edge-policy-console.service"; source.write_text(MARKER + "new version")
            destination = target / source.name; destination.write_text(MARKER + "old version")
            INSTALLER.install_units([source], target, base / "archives")
            self.assertEqual(destination.read_text(), source.read_text())
            copies = list((base / "archives").rglob(source.name))
            self.assertEqual(len(copies), 1)
            self.assertEqual(copies[0].read_text(), MARKER + "old version")

    def test_unmarked_adoption_requires_exact_current_rendered_bytes(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder); rendered = base / "rendered"; rendered.mkdir()
            target = base / "units"; target.mkdir()
            source = rendered / "embodied-edge-pico-setup.service"; source.write_text(MARKER + "known revision")
            destination = target / source.name; destination.write_text("different operator unit")
            with self.assertRaises(ValueError):
                INSTALLER.install_units([source], target, base / "archives", adopt_existing_exact=True)
            destination.write_text("known revision")
            with self.assertRaises(ValueError):
                INSTALLER.install_units([source], target, base / "archives")
            INSTALLER.install_units([source], target, base / "archives", adopt_existing_exact=True)
            self.assertEqual(destination.read_text(), source.read_text())


if __name__ == "__main__":
    unittest.main()
