#!/usr/bin/env python3
"""Seal and verify PC service binaries independently of mutable Cargo outputs."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BINARIES = ("blinkmorph-console", "mocap-console", "mocap-service")
SCHEMA = "embodied.pc-services.release/v1"


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def regular(path):
    metadata = path.lstat()
    if not stat.S_ISREG(metadata.st_mode) or metadata.st_uid != os.geteuid():
        raise ValueError("PC release requires owned regular files: " + str(path))
    return metadata


def verify_release(bin_dir):
    bin_dir = bin_dir.absolute()
    if bin_dir.resolve(strict=True) != bin_dir or bin_dir.name != "bin":
        raise ValueError("PC bin-dir must be the exact sealed release bin directory")
    release = bin_dir.parent
    if not re.fullmatch(r"[0-9a-f]{64}", release.name):
        raise ValueError("PC release directory must be named by its manifest SHA-256")
    for directory in (release, bin_dir):
        metadata = directory.stat()
        if metadata.st_uid != os.geteuid() or metadata.st_mode & 0o222:
            raise ValueError("PC release directories must be owned and read-only")
    manifest_path = release / "manifest.json"
    metadata = regular(manifest_path)
    if metadata.st_mode & 0o222 or metadata.st_size > 65536:
        raise ValueError("PC release manifest must be read-only and bounded")
    manifest_bytes = manifest_path.read_bytes()
    if hashlib.sha256(manifest_bytes).hexdigest() != release.name:
        raise ValueError("PC release manifest identity mismatch")
    manifest = json.loads(manifest_bytes)
    if manifest.get("schema") != SCHEMA or set(manifest.get("binaries", {})) != set(BINARIES):
        raise ValueError("invalid PC release manifest")
    if manifest.get("capabilities", {}).get("mocap_native") is not True:
        raise ValueError("PC release lacks verified native mocap feature")
    if set(entry.name for entry in bin_dir.iterdir()) != set(BINARIES):
        raise ValueError("PC release binary set mismatch")
    for name in BINARIES:
        path = bin_dir / name
        metadata = regular(path)
        expected = manifest["binaries"][name]
        if metadata.st_mode & 0o222 or not metadata.st_mode & 0o111:
            raise ValueError("PC release binary must be read-only and executable: " + name)
        if metadata.st_size != expected.get("size") or digest(path) != expected.get("sha256"):
            raise ValueError("PC release binary digest mismatch: " + name)
    return manifest


def stage_release(source_dir, release_root):
    source_dir = source_dir.resolve(strict=True)
    release_root = release_root.absolute()
    release_root.mkdir(mode=0o700, parents=True, exist_ok=True)
    if release_root.resolve() != release_root or release_root.stat().st_uid != os.geteuid() or release_root.stat().st_mode & 0o077:
        raise ValueError("PC release root must be a private owned directory without symlinks")
    incoming = Path(tempfile.mkdtemp(prefix=".incoming-", dir=release_root))
    try:
        bin_dir = incoming / "bin"; bin_dir.mkdir(mode=0o700)
        for name in BINARIES:
            source = source_dir / name
            regular(source)
            if not os.access(source, os.X_OK):
                raise ValueError("PC source binary is not executable: " + name)
            shutil.copyfile(source, bin_dir / name)
            (bin_dir / name).chmod(0o555)
        # diagnose without --native reports the compile-time feature without loading
        # the SDK, opening a listener, or creating a second native watcher.
        probe = subprocess.run([str(bin_dir / "mocap-service"), "diagnose"], check=True,
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=5)
        diagnostic = json.loads(probe.stdout)
        if diagnostic.get("native_feature") is not True or diagnostic.get("sdk_loaded") is not False:
            raise ValueError("mocap-service was not built with native, or probe loaded SDK")
        for name in ("mocap-console", "blinkmorph-console"):
            subprocess.run([str(bin_dir / name), "--help"], check=True, stdout=subprocess.DEVNULL,
                           stderr=subprocess.PIPE, timeout=5)
        manifest = {"schema": SCHEMA, "capabilities": {"mocap_native": True},
                    "binaries": {name: {"sha256": digest(bin_dir / name), "size": (bin_dir / name).stat().st_size}
                                 for name in BINARIES}}
        manifest_bytes = (json.dumps(manifest, sort_keys=True, separators=(",", ":")) + "\n").encode()
        (incoming / "manifest.json").write_bytes(manifest_bytes)
        (incoming / "manifest.json").chmod(0o444)
        identity = hashlib.sha256(manifest_bytes).hexdigest()
        destination = release_root / identity
        bin_dir.chmod(0o555); incoming.chmod(0o555)
        if destination.exists():
            verify_release(destination / "bin")
        else:
            incoming.rename(destination)
        verify_release(destination / "bin")
        return destination / "bin"
    finally:
        if incoming.exists():
            incoming.chmod(0o700)
            if (incoming / "bin").exists(): (incoming / "bin").chmod(0o700)
            shutil.rmtree(incoming)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    stage = commands.add_parser("stage")
    stage.add_argument("--source-dir", type=Path, default=ROOT / "target/debug")
    stage.add_argument("--release-root", type=Path, default=ROOT / ".local/q1-sdk/pc-releases")
    verify = commands.add_parser("verify")
    verify.add_argument("--bin-dir", type=Path, required=True)
    args = parser.parse_args()
    if args.command == "stage":
        print(stage_release(args.source_dir, args.release_root))
    else:
        verify_release(args.bin_dir)
        print("PC sealed release verified: " + str(args.bin_dir))


if __name__ == "__main__":
    main()
