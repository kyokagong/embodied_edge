#!/usr/bin/env python3
"""Install a sealed SDK package and stream bounded read-only Q1 joint/IMU diagnostics."""
import argparse
import fcntl
import hashlib
import ipaddress
import json
import os
import pathlib
import re
import shlex
import signal
import subprocess
import sys
import stat
import tarfile
import tempfile
import time
import uuid

SCHEMA = "embodied.q1.sdk-readonly-state/v1"


class StateCache:
    """Private single-writer cache; never follows a symlink or replaces operator files."""
    def __init__(self, path):
        self.path = path.absolute()
        self.lock = None
        self.path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        if self.path.parent.resolve() != self.path.parent:
            raise ValueError("state-file parent must not use symlinks")
        self._validate_existing()
        descriptor = os.open(str(self.path) + ".lock", os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        try:
            metadata = os.fstat(descriptor)
            if not stat.S_ISREG(metadata.st_mode) or metadata.st_uid != os.geteuid() or metadata.st_mode & 0o077:
                raise ValueError("state cache lock is not a private owned regular file")
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BaseException:
            os.close(descriptor)
            raise
        self.lock = descriptor

    def _validate_existing(self):
        if self.path.is_symlink():
            raise ValueError("state-file must not be a symlink")
        if not self.path.exists():
            return
        metadata = self.path.stat()
        if not stat.S_ISREG(metadata.st_mode) or metadata.st_uid != os.geteuid() or metadata.st_mode & 0o077 or metadata.st_size > 131072:
            raise ValueError("state-file must be a private owned bounded regular file")
        value = json.loads(self.path.read_text())
        if value.get("schema") != SCHEMA or value.get("read_only") is not True or value.get("motor_permission") is not False:
            raise ValueError("refusing to overwrite unrelated state-file")

    def write(self, value):
        self._validate_existing()
        descriptor, filename = tempfile.mkstemp(prefix=self.path.name + ".", suffix=".tmp", dir=self.path.parent)
        try:
            with os.fdopen(descriptor, "w") as stream:
                json.dump(value, stream, separators=(",", ":"))
                stream.write("\n")
                stream.flush()
                os.fsync(stream.fileno())
            self._validate_existing()
            os.replace(filename, self.path)
        finally:
            if os.path.exists(filename):
                os.unlink(filename)

    def close(self):
        if self.lock is not None:
            os.close(self.lock)
            self.lock = None


def file_digest(stream):
    result = hashlib.sha256()
    for block in iter(lambda: stream.read(1024 * 1024), b""):
        result.update(block)
    return result.hexdigest()


def verify_package(package):
    package = package.resolve(strict=True)
    manifest = (package / "SHA256SUMS").read_bytes()
    for line in manifest.decode().splitlines():
        digest, relative = line.split("  ", 1)
        path = package / relative
        if not re.fullmatch(r"[0-9a-f]{64}", digest) or not path.resolve().is_relative_to(package):
            raise ValueError("invalid package manifest path/digest")
        if path.is_symlink() or not path.is_file():
            raise ValueError("package contains a missing file or symlink")
        with path.open("rb") as stream:
            if file_digest(stream) != digest:
                raise ValueError("package contents changed: " + relative)
    for name in ("bin/q1-sdk-inspect", "run", "config/source.readonly.json"):
        if not any(line.endswith("  " + name) for line in manifest.decode().splitlines()):
            raise ValueError("required package file missing")
    return hashlib.sha256(manifest).hexdigest()


def envelope(diagnostics=None, connected=False, error=None):
    return {"schema": SCHEMA, "robot_id": "q1", "connected": connected,
            "read_only": True, "motor_permission": False,
            "received_unix_ms": time.time_ns() // 1_000_000,
            "diagnostics": diagnostics, "error": error}


def run(args, cache=None):
    ipaddress.ip_address(args.host)
    if not re.fullmatch(r"[a-z_][a-z0-9_-]{0,31}", args.user):
        raise ValueError("invalid SSH user")
    if not 1 <= args.seconds <= 3600:
        raise ValueError("seconds requires 1..3600")
    identity = verify_package(args.package)
    options = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=3",
               "-o", "ServerAliveCountMax=3", "-o", "IdentitiesOnly=yes", "-o", "StrictHostKeyChecking=yes",
               "-i", str(args.ssh_key.resolve(strict=True))]
    target = args.user + "@" + args.host
    remote_base = "/home/" + args.user + "/embodied-edge-sdk"
    remote = remote_base + "/" + identity
    quote = shlex.quote

    def ssh(command, **kwargs):
        return subprocess.run(["ssh", *options, target, command], check=True, **kwargs)

    exists = subprocess.run(["ssh", *options, target, "test -d " + quote(remote)], timeout=15).returncode == 0
    if not exists:
        stage = remote_base + "/.incoming-" + uuid.uuid4().hex
        ssh("mkdir -p " + quote(stage), timeout=15)
        with tempfile.TemporaryDirectory(prefix="q1-sdk-readonly-") as folder:
            archive = pathlib.Path(folder) / "sdk.tar.gz"
            with tarfile.open(archive, "w:gz", compresslevel=1) as tar:
                # Add individual verified files only; never include local symlinks or build debris.
                for line in (args.package / "SHA256SUMS").read_text().splitlines():
                    relative = line.split("  ", 1)[1]
                    tar.add(args.package / relative, arcname=relative, recursive=False)
                tar.add(args.package / "SHA256SUMS", arcname="SHA256SUMS", recursive=False)
            subprocess.run(["scp", "-q", *options, str(archive), target + ":" + stage + "/sdk.tar.gz"], check=True, timeout=90)
        ssh("tar -xzf " + quote(stage + "/sdk.tar.gz") + " -C " + quote(stage)
            + " && rm -- " + quote(stage + "/sdk.tar.gz") + " && cd " + quote(stage)
            + " && sha256sum -c SHA256SUMS >/dev/null && test ! -e " + quote(remote)
            + " && mv -- " + quote(stage) + " " + quote(remote), timeout=30)
    ssh("cd " + quote(remote) + " && sha256sum -c SHA256SUMS >/dev/null", timeout=30)
    if args.deploy_only:
        print(json.dumps({"schema": SCHEMA, "remote_package": remote, "sha256": identity,
                          "started": False, "motor_permission": False}))
        return
    # The only launchable target is inspect, with bounded fixed arguments and no publisher.
    command = ("cd " + quote(remote) + " && exec timeout --signal=INT --kill-after=2 "
               + str(args.seconds + 5) + " ./run q1-sdk-inspect --config config/source.readonly.json --seconds " + str(args.seconds))
    child = subprocess.Popen(["ssh", *options, target, command], stdout=subprocess.PIPE, text=True, bufsize=1)
    latest = envelope(error="awaiting_sdk_diagnostics")
    try:
        for line in child.stdout:
            if len(line) > 131072:
                raise ValueError("SDK diagnostic exceeds bounded size")
            try:
                diagnostic = json.loads(line)
            except json.JSONDecodeError:
                continue  # ROS informational output is not a diagnostic frame.
            if not isinstance(diagnostic, dict) or diagnostic.get("mode") != "READ_ONLY" or not isinstance(diagnostic.get("blockers"), list):
                continue
            latest = envelope(diagnostic, connected=True)
            if cache:
                cache.write(latest)
            if args.stream:
                print(json.dumps(latest, separators=(",", ":")), flush=True)
        status = child.wait(timeout=5)
        if status:
            raise RuntimeError("readonly SSH inspector exited: " + str(status))
        if not args.stream:
            print(json.dumps(latest, separators=(",", ":")), flush=True)
        elif args.stream:
            print(json.dumps(envelope(error="readonly_session_ended")), flush=True)
    finally:
        if child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        # Remote command has its own timeout even if this SSH client disappears.
        if cache:
            cache.write(envelope(error="readonly_session_ended"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True)
    parser.add_argument("--user", default="run")
    parser.add_argument("--ssh-key", type=pathlib.Path, required=True)
    parser.add_argument("--package", type=pathlib.Path, required=True)
    parser.add_argument("--seconds", type=int, default=10)
    output = parser.add_mutually_exclusive_group()
    output.add_argument("--stream", action="store_true")
    output.add_argument("--json", action="store_true", help="emit latest diagnostic as one JSON object (default)")
    parser.add_argument("--deploy-only", action="store_true")
    parser.add_argument("--state-file", type=pathlib.Path, help="private atomic latest-envelope cache for PC status consumers")
    args = parser.parse_args()
    def interrupted(_signal, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    cache = None
    try:
        cache = StateCache(args.state_file) if args.state_file else None
        run(args, cache)
    except (KeyboardInterrupt, ValueError, OSError, RuntimeError, subprocess.SubprocessError) as error:
        value = envelope(error="readonly_session_cancelled" if isinstance(error, KeyboardInterrupt) else str(error))
        print(json.dumps(value), flush=True)
        if cache:
            cache.write(value)
        raise SystemExit(1)
    finally:
        if cache:
            cache.close()


if __name__ == "__main__":
    main()
