#!/usr/bin/env python3
"""Owned Q1 read-only service launcher; never accepts publisher or motion arguments."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import stat
import sys
import tempfile

SCHEMA = "embodied.q1.readonly-runtime/v1"
ACTIVE_SCHEMA = "embodied.q1.readonly-active/v1"
BIND = "127.0.0.1:9733"
PRINCIPAL = "policy"


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(block)
    return result.hexdigest()


def regular(path, private=False, maximum=None):
    if path.absolute() != path.resolve():
        raise ValueError("symlink path refused: " + str(path))
    metadata = path.stat()
    if not stat.S_ISREG(metadata.st_mode) or (maximum is not None and metadata.st_size > maximum):
        raise ValueError("bounded regular file required: " + str(path))
    if private and (metadata.st_uid != os.geteuid() or metadata.st_mode & 0o077):
        raise ValueError("private owned file required: " + str(path))
    return metadata


def verify_package(home, package):
    home = home.resolve(strict=True)
    package = package.absolute()
    if package.parent != home / "embodied-edge-sdk" or not re.fullmatch(r"[0-9a-f]{64}", package.name):
        raise ValueError("package must be a digest-named SDK release beneath home")
    if package.resolve(strict=True) != package:
        raise ValueError("package path must not use symlinks")
    manifest = package / "SHA256SUMS"
    regular(manifest, maximum=1048576)
    if digest(manifest) != package.name:
        raise ValueError("package manifest identity changed")
    entries = set()
    for line in manifest.read_text().splitlines():
        if "  " not in line:
            raise ValueError("invalid SDK manifest")
        expected, name = line.split("  ", 1)
        path = PurePosixPath(name)
        if not re.fullmatch(r"[0-9a-f]{64}", expected) or not name or path.is_absolute() or any(part in (".", "..") for part in name.split("/")) or name in entries or "\\" in name:
            raise ValueError("unsafe or duplicate SDK manifest path")
        candidate = package / name
        regular(candidate)
        if digest(candidate) != expected:
            raise ValueError("SDK package file changed: " + name)
        entries.add(name)
    actual = set()
    for path in package.rglob("*"):
        if path.is_symlink():
            raise ValueError("SDK package contains symlink")
        if path.is_dir():
            continue
        regular(path)
        if path.name != "SHA256SUMS" or path.parent != package:
            actual.add(path.relative_to(package).as_posix())
    required = {"run", "bin/q1-sdk-server", "config/entry.readonly.json", "config/source.readonly.json"}
    if actual != entries or not required <= entries:
        raise ValueError("SDK package has unlisted or missing files")
    if not os.access(package / "run", os.X_OK):
        raise ValueError("SDK package launcher is not executable")
    entry = package / "config/entry.readonly.json"
    regular(entry, maximum=65536)
    config = json.loads(entry.read_text())
    if set(config) != {"source", "write"} or not isinstance(config["source"], dict) or config["write"] is not None:
        raise ValueError("service accepts only explicit read-only SDK configuration")
    return package


def state_directory(home):
    home = home.resolve(strict=True)
    path = home / ".config/embodied-edge"
    path.mkdir(parents=True, exist_ok=True, mode=0o700)
    if path.resolve() != path or path.stat().st_uid != os.geteuid() or path.stat().st_mode & 0o022:
        raise ValueError("runtime state must be owned and must not be writable by others")
    return path


def key_file(home):
    path = state_directory(home) / "runtime.key"
    metadata = regular(path, private=True, maximum=4096)
    if metadata.st_size < 32:
        raise ValueError("runtime key must contain at least 32 bytes")
    return path


def read_json(path):
    regular(path, private=True, maximum=65536)
    return json.loads(path.read_text())


def atomic_json(path, value):
    if path.exists() or path.is_symlink():
        regular(path, private=True, maximum=65536)
    descriptor, filename = tempfile.mkstemp(prefix="." + path.name + ".", dir=path.parent)
    try:
        with os.fdopen(descriptor, "w") as stream:
            json.dump(value, stream, sort_keys=True, separators=(",", ":"))
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(filename, path)
    finally:
        if os.path.exists(filename):
            os.unlink(filename)


def pointer(home, required=True):
    path = state_directory(home) / "readonly-active.json"
    if not path.exists() and not path.is_symlink() and not required:
        return None
    value = read_json(path)
    if set(value) != {"schema", "current", "previous"} or value["schema"] != ACTIVE_SCHEMA:
        raise ValueError("refusing unrelated active configuration")
    for name in ("current", "previous"):
        if value[name] is not None and not re.fullmatch(r"[0-9a-f]{64}", value[name]):
            raise ValueError("invalid read-only release identity")
    if value["current"] is None:
        raise ValueError("read-only active release is missing")
    return value


def revision(home, identity):
    path = state_directory(home) / "readonly-releases" / (identity + ".json")
    value = read_json(path)
    if digest(path) != identity:
        raise ValueError("read-only release configuration changed")
    expected = {"schema", "package", "package_sha256", "config_sha256", "bind", "key_file", "principal", "motor_permission"}
    if set(value) != expected or value["schema"] != SCHEMA or value["bind"] != BIND or value["principal"] != PRINCIPAL or value["motor_permission"] is not False or value["key_file"] != str(key_file(home)):
        raise ValueError("invalid fixed read-only release configuration")
    package = verify_package(home, Path(value["package"]))
    if value["package_sha256"] != package.name or value["config_sha256"] != digest(package / "config/entry.readonly.json"):
        raise ValueError("read-only package pin changed")
    return value


def current(home):
    return revision(home, pointer(home)["current"])


def activation_lock(home):
    path = state_directory(home) / "readonly-lifecycle.lock"
    descriptor = os.open(path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    metadata = os.fstat(descriptor)
    if not stat.S_ISREG(metadata.st_mode) or metadata.st_uid != os.geteuid() or metadata.st_mode & 0o077:
        os.close(descriptor)
        raise ValueError("private lifecycle lock required")
    fcntl.flock(descriptor, fcntl.LOCK_EX)
    return os.fdopen(descriptor, "r+")


def activate(home, package):
    with activation_lock(home):
        old = pointer(home, required=False)
        package = verify_package(home, package)
        value = {"schema": SCHEMA, "package": str(package), "package_sha256": package.name,
                 "config_sha256": digest(package / "config/entry.readonly.json"), "bind": BIND,
                 "key_file": str(key_file(home)), "principal": PRINCIPAL, "motor_permission": False}
        releases = state_directory(home) / "readonly-releases"
        releases.mkdir(mode=0o700, exist_ok=True)
        if releases.resolve() != releases:
            raise ValueError("release directory must not use symlinks")
        data = (json.dumps(value, sort_keys=True, separators=(",", ":")) + "\n").encode()
        identity = hashlib.sha256(data).hexdigest()
        target = releases / (identity + ".json")
        if target.exists() or target.is_symlink():
            if read_json(target) != value or digest(target) != identity:
                raise ValueError("immutable read-only release changed")
        else:
            descriptor = os.open(target, os.O_CREAT | os.O_EXCL | os.O_WRONLY | os.O_NOFOLLOW, 0o600)
            with os.fdopen(descriptor, "wb") as stream:
                stream.write(data)
                stream.flush()
                os.fsync(stream.fileno())
        previous = old["current"] if old and old["current"] != identity else old["previous"] if old else None
        atomic_json(state_directory(home) / "readonly-active.json", {"schema": ACTIVE_SCHEMA, "current": identity, "previous": previous})
        return value


def rollback(home):
    with activation_lock(home):
        old = pointer(home)
        if old["previous"] is None:
            raise ValueError("no previous owned read-only release; stop the service to return to pre-deployment state")
        value = revision(home, old["previous"])
        atomic_json(state_directory(home) / "readonly-active.json", {"schema": ACTIVE_SCHEMA, "current": old["previous"], "previous": old["current"]})
        return value



def retire_record(home, identity):
    """Forget only an explicitly archived inactive record; package removal is separate."""
    if not re.fullmatch(r"[0-9a-f]{64}", identity):
        raise ValueError("invalid archived record identity")
    with activation_lock(home):
        old = pointer(home)
        if old["current"] == identity:
            raise ValueError("cannot retire the active read-only release")
        value = revision(home, identity)
        current(home)
        if old["previous"] == identity:
            atomic_json(state_directory(home) / "readonly-active.json", {"schema": ACTIVE_SCHEMA, "current": old["current"], "previous": None})
        (state_directory(home) / "readonly-releases" / (identity + ".json")).unlink()
        return value



def retire_archived(home, keep, obsolete, record_ids):
    """Commit an externally verified archive only after every retirement preflight."""
    identities = [keep, *obsolete, *record_ids]
    if not obsolete or len(set(obsolete)) != len(obsolete) or len(set(record_ids)) != len(record_ids) or keep in obsolete or any(not re.fullmatch(r"[0-9a-f]{64}", item) for item in identities):
        raise ValueError("invalid distinct archived retirement identities")
    with activation_lock(home):
        home = home.resolve(strict=True)
        active = current(home)
        selected = pointer(home)
        if active["package_sha256"] != keep or selected["current"] in record_ids:
            raise ValueError("active package changed or active record selected for retirement")
        package_root = home / "embodied-edge-sdk"
        if {p.name for p in package_root.iterdir()} != {keep, *obsolete}:
            raise ValueError("retirement must explicitly account for all obsolete SDK releases")
        records = state_directory(home) / "readonly-releases"
        if {p.stem for p in records.iterdir()} != {selected["current"], *record_ids}:
            raise ValueError("retirement must explicitly account for all inactive launch records")
        paths = [verify_package(home, package_root / identity) for identity in obsolete]
        for identity in record_ids:
            if revision(home, identity)["package_sha256"] not in obsolete:
                raise ValueError("archived launch record references a package outside retirement")
        for item in Path("/proc").iterdir():
            if not item.name.isdigit():
                continue
            try:
                executable, cwd = os.readlink(item / "exe"), os.readlink(item / "cwd")
                args = (item / "cmdline").read_bytes().decode(errors="replace").split("\0")
            except OSError:
                continue
            for path in paths:
                name = str(path)
                if executable == name or executable.startswith(name + "/") or cwd == name or cwd.startswith(name + "/") or any(arg == name or arg.startswith(name + "/") for arg in args):
                    raise ValueError("obsolete package still has a running process: " + item.name)
        # All state, package, record and process checks precede the first mutation.
        # Preserve rollback metadata if package deletion itself fails.
        for path in paths:
            shutil.rmtree(path)
        if selected["previous"] in record_ids:
            atomic_json(state_directory(home) / "readonly-active.json", {"schema": ACTIVE_SCHEMA, "current": selected["current"], "previous": None})
        for identity in record_ids:
            (records / (identity + ".json")).unlink()
        return {"remaining_packages": sorted(p.name for p in package_root.iterdir()),
                "remaining_records": sorted(p.name for p in records.iterdir()), "active": current(home)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--home", type=Path, default=Path.home())
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("exec")
    commands.add_parser("status")
    commands.add_parser("rollback")
    command = commands.add_parser("retire-record")
    command.add_argument("--revision-sha", required=True)
    command = commands.add_parser("activate")
    command.add_argument("--package", type=Path, required=True)
    args = parser.parse_args()
    home = args.home.resolve(strict=True)
    if args.command == "activate":
        value = activate(home, args.package)
    elif args.command == "rollback":
        value = rollback(home)
    elif args.command == "retire-record":
        value = retire_record(home, args.revision_sha)
    else:
        value = current(home)
    if args.command == "exec":
        package = Path(value["package"])
        os.execv(str(package / "run"), [str(package / "run"), "q1-sdk-server", "--config", str(package / "config/entry.readonly.json"),
                                     "--config-sha256", value["config_sha256"], "--readonly-bind", BIND,
                                     "--key-file", value["key_file"], "--principal", PRINCIPAL])
    print(json.dumps(value, sort_keys=True))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, json.JSONDecodeError) as error:
        print("read-only lifecycle refused: " + str(error), file=sys.stderr)
        sys.exit(1)
