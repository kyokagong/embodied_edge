#!/usr/bin/env python3
"""Deploy/control only the owned authenticated read-only Q1 SDK service.

Deployment copies a sealed ARM64 package, private HMAC key, and a User=run systemd
unit. No command publisher, MC/HAL control, or robot motion option exists here.
"""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import shlex
import stat
import subprocess
import sys
import uuid

ROOT = Path(__file__).resolve().parents[2]
UNIT = "embodied-edge-q1-readonly.service"
REMOTE_HELPER = "/usr/local/lib/embodied-edge-q1-readonly/manage.py"


def private_key(path):
    path = path.absolute()
    if path.resolve(strict=True) != path:
        raise ValueError("key path must not use symlinks")
    metadata = path.stat()
    if not stat.S_ISREG(metadata.st_mode) or metadata.st_mode & 0o077 or not 32 <= metadata.st_size <= 4096:
        raise ValueError("runtime key must be private regular 32..4096 bytes")
    return path.read_bytes()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["deploy", "start", "restart", "status", "health", "stop", "rollback"])
    parser.add_argument("--host", choices=["192.168.54.41"], default="192.168.54.41")
    parser.add_argument("--ssh-key", type=Path, required=True)
    parser.add_argument("--package", type=Path)
    parser.add_argument("--key-file", type=Path, default=ROOT / ".local/q1-sdk/runtime.key")
    args = parser.parse_args()
    options = ["-o", "BatchMode=yes", "-o", "IdentitiesOnly=yes", "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=3", "-i", str(args.ssh_key.resolve(strict=True))]
    target = "run@" + args.host
    def ssh(command, **kwargs):
        return subprocess.run(["ssh", *options, target, command], check=True, **kwargs)
    def helper(command):
        return json.loads(ssh("python3 " + REMOTE_HELPER + " " + command, text=True, capture_output=True).stdout)
    if args.command == "deploy":
        if args.package is None:
            parser.error("deploy requires --package")
        key = private_key(args.key_file)
        # The existing installer verifies and transports only manifest-listed files.
        spec = importlib.util.spec_from_file_location("q1_inspect_install", ROOT / "scripts/q1/inspect-sdk-ssh.py")
        inspect = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(inspect)
        identity = inspect.verify_package(args.package)
        subprocess.run([sys.executable, str(ROOT / "scripts/q1/inspect-sdk-ssh.py"), "--host", args.host, "--user", "run", "--ssh-key", str(args.ssh_key), "--package", str(args.package), "--seconds", "1", "--deploy-only"], check=True)
        stage = "/tmp/embodied-q1-readonly-install-" + uuid.uuid4().hex
        ssh("umask 077 && mkdir -- " + shlex.quote(stage))
        try:
            subprocess.run(["scp", "-q", *options, str(ROOT / "deploy/q1/readonly/manage.py"), str(ROOT / "deploy/q1/readonly" / UNIT), target + ":" + stage + "/"], check=True, timeout=30)
            install_key = r'''
import os,stat,sys
from pathlib import Path
key=sys.stdin.buffer.read(4097)
if not 32<=len(key)<=4096:raise ValueError("invalid runtime key length")
folder=Path("/home/run/.config/embodied-edge")
folder.mkdir(mode=0o700,parents=True,exist_ok=True)
if folder.resolve()!=folder or folder.stat().st_uid!=os.geteuid() or folder.stat().st_mode&0o077:raise ValueError("private owned state directory required")
path=folder/"runtime.key"
if path.exists() or path.is_symlink():
 m=path.lstat()
 if not stat.S_ISREG(m.st_mode) or m.st_uid!=os.geteuid() or m.st_mode&0o077 or path.read_bytes()!=key:raise ValueError("existing runtime key differs or is unsafe; implicit key rotation refused")
else:
 fd=os.open(path,os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_NOFOLLOW,0o600)
 with os.fdopen(fd,"wb") as f:f.write(key);f.flush();os.fsync(f.fileno())
'''
            ssh("python3 -c " + shlex.quote(install_key), input=key, timeout=15)
            guard = "if test -e /etc/systemd/system/" + UNIT + "; then grep -q '^# Managed-By: embodied-edge-q1-readonly-v1$' /etc/systemd/system/" + UNIT + "; fi"
            ssh(guard)
            ssh("sudo -n install -d -o root -g root -m 755 /usr/local/lib/embodied-edge-q1-readonly && sudo -n install -o root -g root -m 644 " + shlex.quote(stage + "/manage.py") + " " + REMOTE_HELPER + " && sudo -n install -o root -g root -m 644 " + shlex.quote(stage + "/" + UNIT) + " /etc/systemd/system/" + UNIT + " && sudo -n systemd-analyze verify /etc/systemd/system/" + UNIT)
            value = helper("activate --package " + shlex.quote("/home/run/embodied-edge-sdk/" + identity))
            ssh("sudo -n systemctl daemon-reload && sudo -n systemctl enable " + UNIT + " && sudo -n systemctl restart " + UNIT)
            print(json.dumps({"event": "readonly_runtime_deployed", **value}))
        finally:
            ssh("rm -f -- " + shlex.quote(stage + "/manage.py") + " " + shlex.quote(stage + "/" + UNIT) + " && rmdir -- " + shlex.quote(stage))
        return
    if args.command in ("start", "restart", "stop"):
        if args.command != "stop":
            helper("status")  # Verify package/key pins before asking systemd to launch.
            ssh("sudo -n systemctl reset-failed " + UNIT)
        ssh("sudo -n systemctl " + args.command + " " + UNIT)
    elif args.command == "rollback":
        value = helper("rollback")
        ssh("sudo -n systemctl restart " + UNIT)
        print(json.dumps({"event": "readonly_runtime_rollback", **value}))
        return
    value = helper("status")
    state = ssh("systemctl show " + UNIT + " --property=ActiveState,SubState,MainPID,ExecMainStatus,NRestarts,UnitFileState", text=True, capture_output=True).stdout
    value["systemd"] = dict(line.split("=", 1) for line in state.splitlines() if "=" in line)
    if args.command == "health":
        probe = "import socket;s=socket.create_connection(('127.0.0.1',9733),timeout=3);s.close()"
        ssh("python3 -c " + shlex.quote(probe))
        if value["systemd"]["ActiveState"] != "active":
            raise ValueError("read-only service is not active")
        value["transport_listening"] = True
        value["probe_scope"] = "loopback_tcp_only; authenticated_observe_checked_by_PC_controller"
    print(json.dumps(value, sort_keys=True))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        print("Q1 read-only service operation failed: " + str(error), file=sys.stderr)
        sys.exit(1)
