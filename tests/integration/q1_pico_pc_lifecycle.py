#!/usr/bin/env python3
"""Read-only Q1 sampling and optional PC-only service stop/start verification.

All HTTP requests are GET. The optional lifecycle only changes the five named
PC units; Q1 is inspected with read-only systemctl show over SSH.
"""
import argparse
import datetime
import errno
import hashlib
import json
from pathlib import Path
import re
import socket
import subprocess
import sys
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[2]
UNITS = ["embodied-edge-pico-service", "embodied-edge-pico-preview", "embodied-edge-q1-tunnel",
         "embodied-edge-pico-setup", "embodied-edge-policy-console"]
BASE = "http://192.168.54.49:8772"
SSH_KEY = "/home/kyokagong/code/QY01BAL2610000105/id_ed25519_QY01BAL2610000105.lf"
OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n")


def fetch(path, token=None):
    request = urllib.request.Request(BASE + path, headers={"X-BlinkMorph-Token": token} if token else {})
    with OPENER.open(request, timeout=3) as response:
        return response.read()


def token():
    match = re.search(rb'<meta name="blinkmorph-token" content="([^"]+)"', fetch("/blinkmorph"))
    if not match:
        raise RuntimeError("console token meta missing")
    return match.group(1).decode()


def systemd_units():
    result = {}
    for unit in UNITS:
        text = subprocess.check_output(["systemctl", "show", unit,
                                       "--property=ActiveState,SubState,UnitFileState,MainPID,NRestarts,PrivateTmp,Environment"], text=True)
        result[unit] = dict(line.split("=", 1) for line in text.splitlines() if "=" in line)
    return result


def q1_identity():
    text = subprocess.check_output(["ssh", "-F", "/dev/null", "-T", "-o", "BatchMode=yes",
                                    "-o", "IdentitiesOnly=yes", "-o", "StrictHostKeyChecking=yes",
                                    "-o", "ConnectTimeout=8", "-i", SSH_KEY, "run@192.168.54.41",
                                    "systemctl show embodied-edge-q1-readonly.service --property=ActiveState,SubState,MainPID,NRestarts,ExecMainStartTimestampMonotonic"],
                                   text=True, timeout=15)
    return dict(line.split("=", 1) for line in text.splitlines() if "=" in line)


def native_processes():
    result = {"preview": [], "pc_service": []}
    for entry in Path("/proc").iterdir():
        if not entry.name.isdecimal():
            continue
        try:
            args = (entry / "cmdline").read_bytes().split(b"\0")
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        if not args:
            continue
        executable = args[0].decode(errors="replace").rsplit("/", 1)[-1]
        if executable == "mocap-service" and b"preview-native" in args:
            result["preview"].append(int(entry.name))
        if executable == "RoboticsServiceProcess":
            result["pc_service"].append(int(entry.name))
    return result


def read_snapshot(auth):
    state = json.loads(fetch("/v1/blinkmorph/state", auth))
    feedback = json.loads(fetch("/v1/q1/feedback"))
    preview = json.loads(fetch("/v2/mocap/preview"))
    return state, feedback, preview


def invariants(state, feedback, preview):
    backend = state["backend"]
    reasons = []
    expected = {"connected": True, "runtime_read_only": True, "execution_available": False,
                "phase": "disarmed"}
    for field, value in expected.items():
        if backend.get(field) != value:
            reasons.append("backend." + field + "=" + repr(backend.get(field)))
    if backend.get("metrics", {}).get("published") != 0:
        reasons.append("published_count_not_zero")
    for field in ("connected", "fresh", "sdk_joint_fresh", "sdk_imu_fresh", "read_only"):
        if feedback.get(field) is not True:
            reasons.append("feedback." + field + "_not_true")
    for field in ("motor_permission", "publication_ready"):
        if feedback.get(field) is not False:
            reasons.append("feedback." + field + "_not_false")
    diagnostic = feedback.get("diagnostics") or {}
    if len((diagnostic.get("native") or {}).get("position", [])) != 22:
        reasons.append("fresh_native22_missing")
    if backend.get("runtime_diagnostics") is None:
        reasons.append("authenticated_runtime_diagnostics_missing")
    if preview.get("motor_permission") is not False or preview.get("teleop_ready") is not False:
        reasons.append("raw_preview_claimed_execution_permission")
    if preview.get("service_connected") is not True:
        reasons.append("pico_pc_service_not_connected")
    return reasons


def wait_ready(timeout=90):
    deadline = time.monotonic() + timeout
    last_error = None
    while time.monotonic() < deadline:
        try:
            auth = token()
            state, feedback, preview = read_snapshot(auth)
            failures = invariants(state, feedback, preview)
            if not failures:
                return auth, (state, feedback, preview)
            last_error = "; ".join(failures)
        except Exception as error:
            last_error = str(error)
        time.sleep(0.25)
    raise RuntimeError("PC readiness timeout: " + str(last_error))


def save_snapshot(output, prefix, snapshots):
    for name, value in zip(("console-state", "q1-feedback", "pico-preview"), snapshots):
        write_json(output / (prefix + name + ".json"), value)


def pc_lifecycle(output):
    before_auth, snapshots = wait_ready()
    del before_auth
    if snapshots[2].get("recording", {}).get("active") is True:
        raise RuntimeError("active operator recording; PC lifecycle test refused")
    save_snapshot(output, "before-", snapshots)
    before = {"units": systemd_units(), "processes": native_processes(), "q1": q1_identity()}
    write_json(output / "lifecycle-before.json", before)
    print("PC-only lifecycle: stopping five owned PC services", flush=True)
    try:
        subprocess.run([str(ROOT / "scripts/pico/pc-services.sh"), "stop"], check=True, timeout=75)
        stopped = {"units": systemd_units(), "processes": native_processes()}
        config = json.loads((ROOT / ".local/q1-sdk/console.hardware.json").read_text())
        stopped["feedback_cache"] = json.loads(Path(config["runtime_feedback_file"]).read_text())
        write_json(output / "lifecycle-stopped.json", stopped)
        if any(value["ActiveState"] != "inactive" for value in stopped["units"].values()):
            raise RuntimeError("PC units did not all stop")
        if any(stopped["processes"].values()):
            raise RuntimeError("native SDK process remained after PC stop")
        if stopped["feedback_cache"].get("connected") is not False:
            raise RuntimeError("feedback cache claimed connection after controller stop")
        for host, port in [("192.168.54.49", 8771), ("192.168.54.49", 8772), ("127.0.0.1", 8773),
                           ("127.0.0.1", 9733), ("127.0.0.1", 60061), ("127.0.0.1", 63901)]:
            try:
                connection = socket.create_connection((host, port), timeout=1)
            except OSError as error:
                if error.errno != errno.ECONNREFUSED:
                    raise
            else:
                connection.close()
                raise RuntimeError("PC listener remained after stop: " + str(port))
    finally:
        print("PC-only lifecycle: restoring five owned PC services", flush=True)
        subprocess.run([str(ROOT / "scripts/pico/pc-services.sh"), "start"], check=True, timeout=45)
    auth, snapshots = wait_ready()
    after = {"units": systemd_units(), "processes": native_processes(), "q1": q1_identity()}
    write_json(output / "lifecycle-after.json", after)
    if before["q1"] != after["q1"]:
        raise RuntimeError("Q1 service identity changed during PC-only lifecycle test")
    for role in ("preview", "pc_service"):
        if len(after["processes"][role]) != 1:
            raise RuntimeError("expected exactly one native process for " + role)
    if any(value["ActiveState"] != "active" or value["SubState"] != "running" or value["UnitFileState"] != "enabled"
           for value in after["units"].values()):
        raise RuntimeError("not all PC units restored active/running/enabled")
    return auth, snapshots


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=45, choices=range(30, 301), metavar="30..300")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--lifecycle", action="store_true", help="stop/start only the five owned PC units before sampling; refuse active recording")
    args = parser.parse_args()
    output = args.output.absolute()
    output.mkdir(parents=True, exist_ok=False)
    started_wall = datetime.datetime.now(datetime.timezone.utc).isoformat()
    start_logs = subprocess.check_output(["date", "--iso-8601=seconds"], text=True).strip()
    summary = {"schema": "embodied.q1.pc-readonly-lifecycle-verification/v1", "started_at": started_wall,
               "requested_seconds": args.seconds, "pc_lifecycle_requested": args.lifecycle,
               "http_methods": ["GET"], "robot_control_commands_sent": 0, "q1_restart_requested": False}
    try:
        auth, first = pc_lifecycle(output) if args.lifecycle else wait_ready()
        save_snapshot(output, "initial-", first)
        body = fetch("/blinkmorph/control.js")
        summary["served_source_matches"] = hashlib.sha256(body).digest() == hashlib.sha256((ROOT / "console-web/src/components/blinkmorph.js").read_bytes()).digest()
        failures = []; count = 0; last = first
        started = time.monotonic(); next_progress = 10
        with (output / "samples.jsonl").open("x") as stream:
            while time.monotonic() - started < args.seconds:
                sample = {"elapsed_ms": round((time.monotonic() - started) * 1000, 1), "received_unix_ms": time.time_ns() // 1_000_000}
                try:
                    last = read_snapshot(auth)
                    state, feedback, preview = last
                    backend = state["backend"]; diagnostic = feedback.get("diagnostics") or {}
                    problems = invariants(*last)
                    sample.update({"connected": backend.get("connected"), "runtime_read_only": backend.get("runtime_read_only"),
                                   "execution_available": backend.get("execution_available"), "phase": backend.get("phase"),
                                   "published": backend.get("metrics", {}).get("published"), "blockers": backend.get("blockers"),
                                   "runtime_session": (backend.get("source") or {}).get("stream_id"),
                                   "feedback_connected": feedback.get("connected"), "feedback_age_ms": feedback.get("receive_age_ms"),
                                   "sdk_joint_fresh": feedback.get("sdk_joint_fresh"), "sdk_imu_fresh": feedback.get("sdk_imu_fresh"),
                                   "sdk_joint_receive_age_ms": feedback.get("sdk_joint_receive_age_ms"), "sdk_imu_receive_age_ms": feedback.get("sdk_imu_receive_age_ms"),
                                   "generated_at_ns": diagnostic.get("generated_at_ns"), "joint_received_at_ns": diagnostic.get("joint_received_at_ns"),
                                   "imu_received_at_ns": diagnostic.get("imu_received_at_ns"), "native22_count": len((diagnostic.get("native") or {}).get("position", [])),
                                   "pico_service_connected": preview.get("service_connected"), "pico_device_connected": preview.get("connected"),
                                   "pico_packets": preview.get("packets"), "pico_recording_active": preview.get("recording", {}).get("active")})
                except Exception as error:
                    problems = [str(error)]
                sample["failures"] = problems
                if problems:
                    failures.append(sample)
                stream.write(json.dumps(sample, ensure_ascii=False) + "\n"); stream.flush(); count += 1
                elapsed = time.monotonic() - started
                if elapsed >= next_progress:
                    print("Read-only samples:", count, "failures:", len(failures), "elapsed:", round(elapsed, 1), flush=True)
                    next_progress += 10
                time.sleep(0.25)
        save_snapshot(output, "final-", last)
        units = systemd_units(); processes = native_processes()
        write_json(output / "final-units.json", units); write_json(output / "final-processes.json", processes)
        deployment = json.loads((ROOT / ".local/q1-sdk/pc-release.current.json").read_text())
        bin_dir = Path(deployment["bin_dir"])
        subprocess.run([sys.executable, str(ROOT / "scripts/pico/pc_release.py"), "verify", "--bin-dir", str(bin_dir)], check=True, stdout=subprocess.DEVNULL)
        identities = {"mocap-console": int(units["embodied-edge-pico-setup"]["MainPID"]),
                      "blinkmorph-console": int(units["embodied-edge-policy-console"]["MainPID"])}
        if len(processes["preview"]) == 1:
            identities["mocap-service"] = processes["preview"][0]
        deployment["actual_executables"] = {name: str((Path("/proc") / str(pid) / "exe").readlink()) for name, pid in identities.items()}
        sealed_paths = len(identities) == 3 and all(path == str(bin_dir / name) for name, path in deployment["actual_executables"].items())
        write_json(output / "pc-release.json", deployment)
        healthy_units = all(value["ActiveState"] == "active" and value["SubState"] == "running" and value["UnitFileState"] == "enabled" for value in units.values())
        unique_sdk = len(processes["preview"]) == 1 and len(processes["pc_service"]) == 1
        summary.update({"sample_count": count, "sampled_seconds": round(time.monotonic() - started, 2),
                        "failure_count": len(failures), "first_failures": failures[:5], "pc_units_active_enabled": healthy_units,
                        "single_native_sdk_watcher": unique_sdk, "sealed_pc_release_sha256": deployment["manifest_sha256"],
                        "sealed_binary_paths_verified": sealed_paths,
                        "passed": not failures and healthy_units and unique_sdk and sealed_paths and summary["served_source_matches"]})
    except Exception as error:
        summary.update({"passed": False, "error": str(error)})
    finally:
        log = subprocess.run(["journalctl", "--no-pager", "--since", start_logs, "-u", "embodied-edge-policy-console", "-u", "embodied-edge-q1-tunnel",
                              "-u", "embodied-edge-pico-preview", "-u", "embodied-edge-pico-service"], text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (output / "pc-journal.log").write_text(log.stdout)
        write_json(output / "summary.json", summary)
        print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
