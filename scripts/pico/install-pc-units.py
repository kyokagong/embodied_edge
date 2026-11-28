#!/usr/bin/env python3
"""Render PC service units; --install installs definitions without starting them."""
import argparse
import hashlib
import ipaddress
import os
from pathlib import Path
import pwd
import re
import tempfile
import subprocess

ROOT = Path(__file__).resolve().parents[2]
MARKER = b"# Managed-By: embodied-edge/scripts/pico/install-pc-units.py\n"


def safe(value):
    text = str(value)
    if not re.fullmatch(r"[A-Za-z0-9_./:@-]+", text):
        raise ValueError("unit value requires plain path/address characters")
    return text


def install_units(rendered, unit_dir, archive_dir, adopt_existing_exact=False):
    # Validate the entire destination set before creating backups or touching units.
    plan = []
    for source in rendered:
        if source.is_symlink() or not source.is_file():
            raise ValueError("rendered unit must be a regular file: " + str(source))
        new = source.read_bytes()
        if not new.startswith(MARKER):
            raise ValueError("rendered unit lacks management marker: " + str(source))
        destination = unit_dir / source.name
        if destination.is_symlink():
            raise ValueError("refusing to replace a symlink unit: " + str(destination))
        previous = None
        if destination.exists():
            if not destination.is_file():
                raise ValueError("unit destination is not a regular file: " + str(destination))
            previous = destination.read_bytes()
            managed = previous.startswith(MARKER)
            exact_legacy = (adopt_existing_exact and hashlib.sha256(previous).digest()
                            == hashlib.sha256(new[len(MARKER):]).digest())
            if not managed and not exact_legacy:
                raise ValueError("unrelated existing unit collision: " + str(destination))
        plan.append((destination, new, previous))
    revisions = [(destination, old) for destination, new, old in plan if old is not None and old != new]
    if revisions:
        archive_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
        revision_dir = Path(tempfile.mkdtemp(prefix="pc-units-", dir=archive_dir))
        for destination, previous in revisions:
            backup = revision_dir / destination.name
            backup.write_bytes(previous)
            backup.chmod(0o600)
    for destination, new, previous in plan:
        if new == previous:
            continue
        descriptor, temporary = tempfile.mkstemp(prefix="." + destination.name + ".", dir=unit_dir)
        try:
            with os.fdopen(descriptor, "wb") as stream:
                stream.write(new)
                stream.flush()
                os.fsync(stream.fileno())
            Path(temporary).chmod(0o644)
            os.replace(temporary, destination)
        finally:
            Path(temporary).unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / ".local/q1-sdk/systemd")
    parser.add_argument("--bin-dir", type=Path, required=True, help="verified content-addressed PC release bin directory")
    parser.add_argument("--user", default=pwd.getpwuid(os.geteuid()).pw_name)
    parser.add_argument("--listen-ip", default="192.168.54.49")
    parser.add_argument("--ort-library", type=Path, default=Path("/home/kyokagong/miniforge3/lib/python3.12/site-packages/onnxruntime/capi/libonnxruntime.so.1.23.2"))
    parser.add_argument("--ssh-identity", type=Path, default=Path("/home/kyokagong/code/QY01BAL2610000105/id_ed25519_QY01BAL2610000105.lf"))
    parser.add_argument("--install", action="store_true")
    parser.add_argument("--adopt-existing-exact", action="store_true", help="adopt unmarked units only when their SHA-256 matches this exact rendered revision before the marker")
    args = parser.parse_args()
    if pwd.getpwnam(args.user).pw_uid != os.geteuid():
        raise ValueError("service user must match sealed release owner uid; migrate and re-seal before changing users")
    address = ipaddress.ip_address(args.listen_ip)
    if address.version != 4 or address.is_unspecified:
        raise ValueError("listen-ip requires an explicit IPv4 interface address")
    from pc_release import verify_release
    bin_dir = args.bin_dir.absolute()
    verify_release(bin_dir)
    values = {"REPOSITORY_ROOT": ROOT, "SERVICE_USER": args.user, "PC_LISTEN_IP": address,
              "PC_BIN_DIR": bin_dir,
              "ORT_LIBRARY": args.ort_library.resolve(strict=True), "SSH_IDENTITY": args.ssh_identity.resolve(strict=True)}
    output = args.output.absolute()
    output.mkdir(mode=0o700, parents=True, exist_ok=True)
    rendered = []
    for template in sorted((ROOT / "deploy/pc").glob("*.service.in")):
        text = template.read_text()
        for key, value in values.items():
            text = text.replace("@" + key + "@", safe(value))
        if re.search(r"@[A-Z_]+@", text):
            raise ValueError("unresolved unit template placeholder")
        destination = output / template.name.removesuffix(".in")
        destination.write_text(text)
        destination.chmod(0o600)
        rendered.append(destination)
    subprocess.run(["systemd-analyze", "verify", *map(str, rendered)], check=True)
    if args.install:
        if os.geteuid() != 0:
            raise ValueError("--install requires root to write /etc/systemd/system")
        install_units(rendered, Path("/etc/systemd/system"), ROOT / ".local/q1-sdk/unit-backups", args.adopt_existing_exact)
        subprocess.run(["systemctl", "daemon-reload"], check=True)
    print("Installed definitions; no services enabled or started." if args.install else "Rendered and verified PC units: " + str(output))


if __name__ == "__main__":
    main()
