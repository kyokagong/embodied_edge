#!/usr/bin/env python3
"""Own one bounded read-only SSH feedback helper; stop by request, never by disk PID."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import stat
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = ROOT / ".local/q1-sdk/feedback-source.json"
DEFAULT_STATE = ROOT / ".local/q1-sdk/feedback-service"


def private_read(path):
    if path.is_symlink():
        raise ValueError("private configuration must not be a symlink")
    metadata = path.stat()
    if not stat.S_ISREG(metadata.st_mode) or metadata.st_uid != os.geteuid() or metadata.st_mode & 0o077 or metadata.st_size > 65536:
        raise ValueError("private configuration must be an owned bounded0600 regular file")
    return json.loads(path.read_text())


def state_lock(state):
    state.mkdir(mode=0o700, parents=True, exist_ok=True)
    if state.resolve() != state.absolute() or state.stat().st_mode & 0o077:
        raise ValueError("state-dir must be private and without symlink parents")
    descriptor = os.open(state / "owner.lock", os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    metadata = os.fstat(descriptor)
    if not stat.S_ISREG(metadata.st_mode) or metadata.st_uid != os.geteuid() or metadata.st_mode & 0o077:
        os.close(descriptor)
        raise ValueError("owner lock must be a private regular file")
    try:
        fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BaseException:
        os.close(descriptor)
        raise
    return descriptor


def status(config, state):
    try:
        descriptor = state_lock(state)
    except BlockingIOError:
        owned = True
    else:
        os.close(descriptor)
        owned = False
    data = private_read(config)
    feedback = Path(data["state_file"])
    latest = private_read(feedback) if feedback.exists() else {}
    age = max(0, time.time_ns() // 1_000_000 - latest.get("received_unix_ms", 0))
    return {"schema": "embodied.q1.readonly-feedback-service/v1", "owner_present": owned,
            "data_fresh": owned and latest.get("connected") is True and age < 2000,
            "age_ms": age, "state_file": str(feedback), "motor_permission": False,
            "latest_error": latest.get("error")}


def run(config, state):
    lock = state_lock(state)
    child = None
    stop = False
    request = state / "stop.request"
    try:
        data = private_read(config)
        expected = {"schema", "host", "user", "ssh_key", "package", "seconds", "state_file"}
        if set(data) != expected or data["schema"] != "embodied.q1.readonly-feedback-source/v1" or not 1 <= data["seconds"] <= 3600:
            raise ValueError("invalid fixed readonly feedback configuration")
        if request.exists() or request.is_symlink():
            if request.is_symlink() or not request.is_file() or request.stat().st_uid != os.geteuid():
                raise ValueError("invalid stop request")
            request.unlink()
        def interrupted(_signal, _frame):
            nonlocal stop
            stop = True
        signal.signal(signal.SIGINT, interrupted)
        signal.signal(signal.SIGTERM, interrupted)
        argv = [sys.executable, str(ROOT / "scripts/q1/inspect-sdk-ssh.py"), "--host", data["host"],
                "--user", data["user"], "--ssh-key", data["ssh_key"], "--package", data["package"],
                "--seconds", str(data["seconds"]), "--stream", "--state-file", data["state_file"]]
        child = subprocess.Popen(argv, cwd=ROOT, stdout=subprocess.DEVNULL)
        print(json.dumps({"event": "readonly_feedback_started", "max_seconds": data["seconds"], "motor_permission": False}), flush=True)
        while not stop and not request.exists() and child.poll() is None:
            time.sleep(0.1)
        result = child.poll()
        if result is not None and result != 0 and not stop and not request.exists():
            raise RuntimeError("readonly feedback helper exited: " + str(result))
    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        if request.exists() and not request.is_symlink():
            request.unlink()
        os.close(lock)
        print(json.dumps({"event": "readonly_feedback_stopped", "motor_permission": False}), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["start", "run", "status", "stop"])
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--state-dir", type=Path, default=DEFAULT_STATE)
    args = parser.parse_args()
    state = args.state_dir.absolute()
    if args.command == "status":
        print(json.dumps(status(args.config, state)))
    elif args.command == "run":
        run(args.config, state)
    elif args.command == "start":
        if status(args.config, state)["owner_present"]:
            raise ValueError("readonly feedback service already running")
        descriptor = os.open(state / "supervisor.log", os.O_WRONLY | os.O_APPEND | os.O_CREAT | os.O_NOFOLLOW, 0o600)
        with os.fdopen(descriptor, "a") as log:
            child = subprocess.Popen([sys.executable, str(Path(__file__).resolve()), "run", "--config", str(args.config.absolute()), "--state-dir", str(state)],
                                     stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if child.poll() is not None:
                raise RuntimeError("readonly supervisor failed; see private supervisor.log")
            value = status(args.config, state)
            if value["owner_present"]:
                print(json.dumps(value))
                return
            time.sleep(0.05)
        raise RuntimeError("readonly supervisor startup timeout")
    else:
        if not status(args.config, state)["owner_present"]:
            print(json.dumps({"stopped": True, "already_stopped": True}))
            return
        descriptor = os.open(state / "stop.request", os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
        os.close(descriptor)
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            if not status(args.config, state)["owner_present"]:
                print(json.dumps({"stopped": True}))
                return
            time.sleep(0.1)
        raise RuntimeError("readonly supervisor stop timeout")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError) as error:
        print(json.dumps({"error": str(error), "motor_permission": False}), file=sys.stderr)
        raise SystemExit(1)
