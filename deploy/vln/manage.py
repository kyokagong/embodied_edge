#!/usr/bin/env python3
"""Ordinary process manager for the standalone `vln-runner` service on Jetson AGX Orin.

Uses PID + /proc/<pid>/stat start_ticks + /proc/<pid>/exe triple identity checks
to avoid PID-reuse mis-kills. Never invokes systemd or modifies host services.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.request


def proc_identity(pid: int):
    try:
        raw = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        if raw[0] == "Z":
            return None
        return {
            "pid": pid,
            "start_ticks": raw[19],
            "exe": os.readlink(f"/proc/{pid}/exe"),
        }
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        return None


def matches(record) -> bool:
    if not record or "pid" not in record:
        return False
    cur = proc_identity(record["pid"])
    return cur == {k: record[k] for k in ("pid", "start_ticks", "exe")}


def atomic_json(path: Path, value: dict, mode: int = 0o600):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n")
    tmp.chmod(mode)
    tmp.replace(path)


def read_state(state_file: Path):
    if not state_file.is_file():
        return None
    try:
        return json.loads(state_file.read_text())
    except Exception:
        return None


def probe_health(listen_addr: str, timeout: float = 2.0):
    host, _, port = listen_addr.rpartition(":")
    if host in ("", "0.0.0.0", "::", "[::]"):
        host = "127.0.0.1"
    url = f"http://{host}:{port}/health"
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except Exception as exc:
        return {"connected": False, "error": str(exc)}


def cmd_start(args) -> int:
    state_file = Path(args.state_file)
    cur = read_state(state_file)
    if matches(cur):
        print(json.dumps({"ok": True, "already_running": True, "pid": cur["pid"]}))
        return 0

    binary = Path(args.binary).resolve()
    config = Path(args.config).resolve()
    if not binary.is_file():
        print(f"error: binary not found: {binary}", file=sys.stderr)
        return 1
    if not config.is_file():
        print(f"error: config not found: {config}", file=sys.stderr)
        return 1

    cfg = json.loads(config.read_text())
    log_dir = Path(cfg.get("log_dir", "/tmp/embodied_edge_vln"))
    log_dir.mkdir(parents=True, exist_ok=True)
    stdout_log = log_dir / "vln-runner.stdout.log"

    env = os.environ.copy()
    env.setdefault("APXINF_CUDA_ALLOC_CACHE", "1")

    with open(stdout_log, "ab") as log_fp:
        proc = subprocess.Popen(
            [str(binary), "--config", str(config)],
            stdout=log_fp,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            env=env,
        )

    ident = None
    for _ in range(20):
        ident = proc_identity(proc.pid)
        if ident is not None:
            break
        time.sleep(0.05)
    if ident is None:
        print("error: vln-runner exited immediately; inspect log", file=sys.stderr)
        return 1

    ident["config"] = str(config)
    ident["listen_addr"] = cfg.get("listen_addr", "0.0.0.0:9750")
    ident["log"] = str(stdout_log)
    atomic_json(state_file, ident)

    if args.wait_health_s > 0:
        deadline = time.monotonic() + args.wait_health_s
        while time.monotonic() < deadline:
            if not matches(ident):
                print("error: vln-runner terminated during startup", file=sys.stderr)
                return 1
            health = probe_health(ident["listen_addr"], timeout=1.0)
            if health.get("model_loaded"):
                print(json.dumps({"ok": True, "pid": proc.pid, "health": health}, ensure_ascii=False))
                return 0
            time.sleep(0.5)
        print(json.dumps({"ok": False, "pid": proc.pid, "error": "health_timeout"}))
        return 1

    print(json.dumps({"ok": True, "pid": proc.pid, "state_file": str(state_file)}))
    return 0


def cmd_stop(args) -> int:
    state_file = Path(args.state_file)
    rec = read_state(state_file)
    if not matches(rec):
        if state_file.exists():
            state_file.unlink()
        print(json.dumps({"ok": True, "was_running": False}))
        return 0
    pid = rec["pid"]
    try:
        os.kill(pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    deadline = time.monotonic() + 8.0
    while matches(rec) and time.monotonic() < deadline:
        time.sleep(0.1)
    if matches(rec):
        try:
            os.killpg(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    if state_file.exists():
        state_file.unlink()
    print(json.dumps({"ok": True, "was_running": True, "stopped_pid": pid}))
    return 0


def cmd_status(args) -> int:
    state_file = Path(args.state_file)
    rec = read_state(state_file)
    running = matches(rec)
    out = {"running": running, "record": rec if running else None}
    if running:
        out["health"] = probe_health(rec.get("listen_addr", "0.0.0.0:9750"))
    print(json.dumps(out, indent=2, ensure_ascii=False))
    return 0 if running else 3


def main() -> int:
    p = argparse.ArgumentParser(description="Standalone vln-runner ordinary process manager")
    p.add_argument("action", choices=("start", "stop", "restart", "status"))
    p.add_argument("--binary", default="/opt/embodied_edge/bin/vln-runner")
    p.add_argument("--config", default="/home/kyoka/embodied_edge/config/vln-runner.json")
    p.add_argument("--state-file", default="/tmp/embodied_edge_vln/vln-runner.pid.json")
    p.add_argument("--wait-health-s", type=float, default=60.0)
    args = p.parse_args()
    if args.action == "start":
        return cmd_start(args)
    if args.action == "stop":
        return cmd_stop(args)
    if args.action == "restart":
        cmd_stop(args)
        return cmd_start(args)
    return cmd_status(args)


if __name__ == "__main__":
    sys.exit(main())
