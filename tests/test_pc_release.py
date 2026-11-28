#!/usr/bin/env python3
"""PC services keep sealed binaries even when Cargo output is replaced."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

SPEC = importlib.util.spec_from_file_location("pc_release", Path(__file__).resolve().parents[1] / "scripts/pico/pc_release.py")
RELEASE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(RELEASE)


class PcReleaseTests(unittest.TestCase):
    def sources(self, base, native=True):
        source = base / "cargo-output"; source.mkdir()
        for name in RELEASE.BINARIES:
            path = source / name
            path.write_text('#!/bin/sh\nprintf \'{"native_feature":' + ('true' if native else 'false') + ',"sdk_loaded":false}\\n\'\n')
            path.chmod(0o755)
        return source

    def test_replacing_development_outputs_cannot_change_sealed_service_binary(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder); source = self.sources(base)
            sealed = RELEASE.stage_release(source, base / "releases")
            before = (sealed / "mocap-service").read_bytes()
            (source / "mocap-service").write_text("later cargo test output without native")
            RELEASE.verify_release(sealed)
            self.assertEqual((sealed / "mocap-service").read_bytes(), before)
            self.assertNotEqual((source / "mocap-service").read_bytes(), before)
            self.assertEqual(sealed.parent.name, RELEASE.digest(sealed.parent / "manifest.json"))

    def test_native_feature_is_required_before_a_release_can_be_sealed(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder); source = self.sources(base, native=False)
            with self.assertRaisesRegex(ValueError, "not built with native"):
                RELEASE.stage_release(source, base / "releases")
            self.assertEqual(list((base / "releases").iterdir()), [])

    def test_startup_verification_rejects_tampered_sealed_binary(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder); source = self.sources(base)
            sealed = RELEASE.stage_release(source, base / "releases")
            binary = sealed / "mocap-service"; binary.chmod(0o755)
            binary.write_bytes(binary.read_bytes() + b"changed")
            binary.chmod(0o555)
            with self.assertRaisesRegex(ValueError, "digest mismatch"):
                RELEASE.verify_release(sealed)

    def test_mutable_target_directory_is_never_a_deployment_release(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder); source = self.sources(base)
            with self.assertRaises(ValueError):
                RELEASE.verify_release(source)


if __name__ == "__main__":
    unittest.main()
