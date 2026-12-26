#!/usr/bin/env python3
"""Ordinary process manager for Lingxi X2 Phase 1 three-process stack.

Start order: x2-sdk-server -> policy-runner (--adapter x2-passthrough) -> control-core (--robot x2).
Stop order:  reverse; if writable and active, triggers best-effort POST /v1/stop before teardown.
Never invokes systemd and never modifies vendor services or /home/agi/aimdk*.
"""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import urllib.request

NAMES = ("runtime", "media", "visual", "yolo", "policy", "navi", "console", "agent")
ROLE_MAP = {
    "sdk": "runtime",
    "media": "media",
    "visual": "visual",
    "yolo": "yolo",
    "policy": "policy",
    "navi": "navi",
    "console": "console",
    "agent": "agent",
}
ACTIONS = (
    "start",
    "stop",
    "restart",
    "status",
    "set-readonly",
    "set-writable",
    "start-sdk",
    "stop-sdk",
    "start-media",
    "stop-media",
    "start-visual",
    "stop-visual",
    "start-yolo",
    "stop-yolo",
    "start-policy",
    "stop-policy",
    "start-navi",
    "stop-navi",
    "start-console",
    "stop-console",
    "start-agent",
    "stop-agent",
)


def read_json(path: Path) -> dict:
    return json.loads(path.read_text())


def atomic_json(path: Path, value: dict, mode: int = 0o600):
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n")
    tmp.chmod(mode)
    tmp.replace(path)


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


def verify_release(release: Path):
    sums = release / "SHA256SUMS"
    if not sums.is_file():
        raise RuntimeError(f"missing SHA256SUMS in {release}")
    manifest = sums.read_bytes()
    if hashlib.sha256(manifest).hexdigest() != release.name:
        raise RuntimeError("release identity mismatch")
    for line in manifest.decode().splitlines():
        digest, rel = line.split("  ", 1)
        p = release / rel
        if p.is_symlink() or not p.resolve().is_relative_to(release.resolve()):
            raise RuntimeError(f"rejected release path: {rel}")
        if hashlib.sha256(p.read_bytes()).hexdigest() != digest:
            raise RuntimeError(f"release digest mismatch: {rel}")


def stop_one(record):
    if not matches(record):
        return
    pid = record["pid"]
    try:
        os.kill(pid, signal.SIGTERM)
    except ProcessLookupError:
        return
    until = time.monotonic() + 5.0
    while matches(record) and time.monotonic() < until:
        time.sleep(0.05)
    if matches(record):
        try:
            os.killpg(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def best_effort_stop_and_stand(active: dict):
    if not active.get("writable", False):
        return
    port = active.get("listen", "0.0.0.0:8772").rsplit(":", 1)[-1]
    url = f"http://127.0.0.1:{port}/v1/stop"
    req = urllib.request.Request(
        url,
        data=json.dumps({"request_id": f"mgr-stop-{int(time.time())}", "reason": "service_stop"}).encode(),
        headers={"Content-Type": "application/json", "Host": f"127.0.0.1:{port}"},
        method="POST",
    )
    try:
        urllib.request.urlopen(req, timeout=1.0).close()
        until = time.monotonic() + 1.2
        while time.monotonic() < until:
            time.sleep(0.15)
            try:
                treq = urllib.request.Request(
                    f"http://127.0.0.1:{port}/v1/x2/telemetry",
                    headers={"Host": f"127.0.0.1:{port}"},
                )
                with urllib.request.urlopen(treq, timeout=0.5) as resp:
                    tel = json.loads(resp.read())
                if (tel.get("runtime") or {}).get("stop_state") in ("stood_stable", "stop_failed"):
                    break
            except Exception:
                break
    except Exception:
        pass


def make_commands(release: Path, active: dict) -> dict:
    listen = active.get("listen", "0.0.0.0:8772")
    media_listen = active.get("media_listen", "127.0.0.1:9741")
    stereo_listen = active.get("stereo_listen", "127.0.0.1:9745")
    agent_listen = active.get("agent_listen", "127.0.0.1:8780")
    media_host, media_port = media_listen.rsplit(":", 1)
    port = listen.rsplit(":", 1)[-1]
    data_dir = active.get("agent_data_dir", str(Path(active["log_dir"]).parent / "data"))
    agent_cfg = active.get("agent_config", str(Path(active["runtime_config"]).parent / "agent-config.json"))
    console_cmd = [
        str(release / "bin/control-core"),
        "--robot",
        "x2",
        "--policy-socket",
        active["policy_socket"],
        "--listen",
        listen,
        "--allow-loopback-forwarding",
        "--x2-media-url",
        f"http://{media_listen}",
        "--x2-stereo-url",
        f"http://{stereo_listen}",
        "--x2-navi-socket",
        active["navi_socket"],
        "--x2-agent-url",
        f"http://{agent_listen}",
        "--x2-log-dir",
        active["log_dir"],
    ]
    if not listen.startswith("127.0.0.1:"):
        console_cmd.append("--allow-remote")

    return {
        "runtime": [
            str(release / "bin/x2-sdk-server"),
            "--config",
            active["runtime_config"],
            "--socket",
            active["runtime_socket"],
        ],
        "media": [
            str(release / "bin/x2-media-server"),
            "--host",
            media_host,
            "--port",
            media_port,
            "--lidar-topic",
            "/aima/hal/sensor/lidar_chest_front/lidar_pointcloud_down_sampling",
            "--maps-dir",
            "/agibot/data/var/MapManagerModule",
        ],
        "visual": [
            str(release / "bin/visual-runner"),
            "--config",
            active["visual_config"],
        ],
        "yolo": [
            str(release / "bin/yolo-runner"),
            "--config",
            active["yolo_config"],
        ],
        "policy": [
            str(release / "bin/policy-runner"),
            "--adapter",
            "x2-passthrough",
            "--config",
            active["policy_config"],
            "--socket",
            active["policy_socket"],
        ],
        "navi": [
            str(release / "bin/navi-core"),
            "--config",
            active["navi_config"],
        ],
        "console": console_cmd,
        "agent": [
            str(release / "bin/agent"),
            "--config",
            agent_cfg,
            "--listen",
            agent_listen,
            "--control-core-url",
            f"http://127.0.0.1:{port}",
            "--skills-dir",
            str(release / "skills"),
            "--memory-db",
            str(Path(data_dir) / "agent_memory.db"),
            "--audit-dir",
            str(Path(active["log_dir"]) / "agent_audit"),
            "--work-root",
            str(release),
        ],
    }


def start_one(name: str, command: list, release: Path, config_digest: str, log_dir: Path, active_path: Path | None = None) -> dict:
    env = os.environ.copy()
    env.pop("LD_PRELOAD", None)
    # Normalize proxy variables (mirror lower/upper case, drop empty overrides, keep loopback in no_proxy)
    for lo, up in (("http_proxy", "HTTP_PROXY"), ("https_proxy", "HTTPS_PROXY"), ("all_proxy", "ALL_PROXY")):
        val = (env.get(lo) or env.get(up) or "").strip()
        if val:
            env[lo] = val
            env[up] = val
        else:
            env.pop(lo, None)
            env.pop(up, None)
    if any(k in env for k in ("http_proxy", "https_proxy", "all_proxy")):
        raw_np = (env.get("no_proxy") or env.get("NO_PROXY") or "").replace(" ", "")
        parts = [p for p in raw_np.split(",") if p]
        for loop in ("localhost", "127.0.0.1", "::1"):
            if loop not in parts:
                parts.append(loop)
        np_val = ",".join(parts)
        env["no_proxy"] = np_val
        env["NO_PROXY"] = np_val
    if active_path is not None:
        env["EMBODIED_EDGE_X2_ACTIVE"] = str(active_path)
    if name in ("runtime", "media"):
        # Native Rust r2r in x2-sdk-server & x2-media-server links librcl + libaimdk_msgs__*.so and uses
        # pure UDPv4 FastDDS profile on 10.0.1.41 to avoid cross-user SHM mutex stalls.
        ld_parts = []
        aimdk_lib = release / "aimdk_msgs/lib"
        if aimdk_lib.is_dir():
            ld_parts.append(str(aimdk_lib))
        ld_parts.extend(["/opt/ros/humble/lib/aarch64-linux-gnu", "/opt/ros/humble/lib"])
        if env.get("LD_LIBRARY_PATH"):
            ld_parts.append(env["LD_LIBRARY_PATH"])
        env["LD_LIBRARY_PATH"] = ":".join(ld_parts)
        env["ROS_DISTRO"] = "humble"
        env["ROS_VERSION"] = "2"
        env["ROS_LOCALHOST_ONLY"] = "0"
        env["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
        udp_profile = release / "config/x2-fastdds-udp.xml"
        if udp_profile.is_file():
            env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(udp_profile)
        elif Path("/agibot/data/home/agi/.aima/env/ros_dds_configuration.xml").is_file():
            env["FASTRTPS_DEFAULT_PROFILES_FILE"] = "/agibot/data/home/agi/.aima/env/ros_dds_configuration.xml"
    with (log_dir / f"{name}.log").open("ab", buffering=0) as log:
        child = subprocess.Popen(
            command,
            cwd=release,
            env=env,
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=log,
            start_new_session=True,
        )
    until = time.monotonic() + 2.5
    rec = proc_identity(child.pid)
    while rec and rec["exe"] != command[0] and time.monotonic() < until:
        time.sleep(0.02)
        rec = proc_identity(child.pid)
    if not rec or rec["exe"] != command[0]:
        raise RuntimeError(f"{name} failed to start; see {log_dir}/{name}.log")
    rec["config_digest"] = config_digest
    return rec


def config_digest_for(active: dict) -> str:
    h = hashlib.sha256()
    h.update(json.dumps(active, sort_keys=True).encode())
    for key in ("runtime_config", "policy_config", "visual_config", "yolo_config", "navi_config"):
        if active.get(key) and Path(active[key]).is_file():
            h.update(Path(active[key]).read_bytes())
    return h.hexdigest()


def do_stop(active: dict, state_file: Path):
    old = read_json(state_file) if state_file.exists() else {}
    best_effort_stop_and_stand(active)
    for name in reversed(NAMES):
        stop_one(old.get(name))
    atomic_json(state_file, {})


def do_start(active: dict, state_file: Path, active_path: Path | None = None):
    release = Path(active["release"])
    verify_release(release)
    old = read_json(state_file) if state_file.exists() else {}
    digest = config_digest_for(active)
    if any(matches(r) for r in old.values()):
        if all(matches(old.get(n)) for n in NAMES):
            if any(old[n].get("config_digest") != digest for n in NAMES):
                raise RuntimeError("active configuration changed; stop before start")
            print(json.dumps({"already_running": True, "writable": active.get("writable", False)}))
            return
        raise RuntimeError("partial process stack detected; stop before start")

    commands = make_commands(release, active)
    log_dir = Path(active["log_dir"]) / "processes" / str(time.time_ns())
    log_dir.mkdir(parents=True, mode=0o700, exist_ok=True)
    port = active.get("listen", "0.0.0.0:8772").rsplit(":", 1)[-1]

    records = {}
    try:
        # 1. Start x2-sdk-server and wait for x2-runtime.sock
        records["runtime"] = start_one("runtime", commands["runtime"], release, digest, log_dir)
        atomic_json(state_file, records)
        until = time.monotonic() + 8.0
        while time.monotonic() < until and matches(records["runtime"]):
            if Path(active["runtime_socket"]).exists():
                break
            time.sleep(0.1)
        if not matches(records["runtime"]) or not Path(active["runtime_socket"]).exists():
            raise RuntimeError(f"x2-sdk-server failed readiness; see {log_dir}/runtime.log")

        # Stagger >= 0.7s before starting second FastDDS participant (x2-media-server)
        time.sleep(0.7)

        # 2. Start pure-Rust x2-media-server (read-only RGB/Depth/LiDAR/Map HTTP & SSE)
        media_listen = active.get("media_listen", "127.0.0.1:9741")
        records["media"] = start_one("media", commands["media"], release, digest, log_dir)
        atomic_json(state_file, records)
        until = time.monotonic() + 8.0
        media_ok = False
        while time.monotonic() < until and matches(records["media"]):
            try:
                with urllib.request.urlopen(f"http://{media_listen}/health", timeout=0.8) as resp:
                    if json.loads(resp.read()).get("ok") is True:
                        media_ok = True
                        break
            except Exception:
                pass
            time.sleep(0.15)
        if not media_ok:
            raise RuntimeError(f"x2-media-server failed readiness; see {log_dir}/media.log")

        # 3. Start visual-runner (TRT stereo + 3D projection) and wait for x2-visual.sock
        records["visual"] = start_one("visual", commands["visual"], release, digest, log_dir)
        atomic_json(state_file, records)
        until = time.monotonic() + 8.0
        while time.monotonic() < until and matches(records["visual"]):
            if Path(active["visual_socket"]).exists():
                break
            time.sleep(0.1)
        if not matches(records["visual"]) or not Path(active["visual_socket"]).exists():
            raise RuntimeError(f"visual-runner failed readiness; see {log_dir}/visual.log")

        # 4. Start yolo-runner (2D open-vocab detector) and wait for x2-yolo.sock
        records["yolo"] = start_one("yolo", commands["yolo"], release, digest, log_dir)
        atomic_json(state_file, records)
        until = time.monotonic() + 8.0
        while time.monotonic() < until and matches(records["yolo"]):
            if Path(active["yolo_socket"]).exists():
                break
            time.sleep(0.1)
        if not matches(records["yolo"]) or not Path(active["yolo_socket"]).exists():
            raise RuntimeError(f"yolo-runner failed readiness; see {log_dir}/yolo.log")

        # 5. Start policy-runner (--adapter x2-passthrough) and wait for x2-policy.sock
        records["policy"] = start_one("policy", commands["policy"], release, digest, log_dir)
        atomic_json(state_file, records)
        until = time.monotonic() + 8.0
        while time.monotonic() < until and matches(records["policy"]):
            if Path(active["policy_socket"]).exists():
                break
            time.sleep(0.1)
        if not matches(records["policy"]) or not Path(active["policy_socket"]).exists():
            raise RuntimeError(f"policy-runner failed readiness; see {log_dir}/policy.log")

        # 6. Start navi-core (SLAM/Exploration/Semantic Mapping/Nav) and wait for x2-navi.sock
        records["navi"] = start_one("navi", commands["navi"], release, digest, log_dir)
        atomic_json(state_file, records)
        until = time.monotonic() + 8.0
        while time.monotonic() < until and matches(records["navi"]):
            if Path(active["navi_socket"]).exists():
                break
            time.sleep(0.1)
        if not matches(records["navi"]) or not Path(active["navi_socket"]).exists():
            raise RuntimeError(f"navi-core failed readiness; see {log_dir}/navi.log")

        # 7. Start control-core (--robot x2) and wait for /health
        records["console"] = start_one("console", commands["console"], release, digest, log_dir, active_path=active_path)
        atomic_json(state_file, records)
        until = time.monotonic() + 12.0
        last_health = None
        console_ready = False
        while time.monotonic() < until:
            if not all(matches(records[n]) for n in ("runtime", "media", "visual", "yolo", "policy", "navi", "console")):
                raise RuntimeError(f"process exited during startup; see {log_dir}")
            try:
                req = urllib.request.Request(
                    f"http://127.0.0.1:{port}/health",
                    headers={"Host": f"127.0.0.1:{port}"},
                )
                with urllib.request.urlopen(req, timeout=1.0) as resp:
                    last_health = json.loads(resp.read())
                if last_health.get("ready") is True and last_health.get("model_loaded") is False:
                    console_ready = True
                    break
            except Exception:
                pass
            time.sleep(0.2)
        if not console_ready:
            raise RuntimeError(f"X2 readiness timeout (last_health={last_health}); see {log_dir}")

        # 4. Start System 2 agent (startup read-only, never executes hardware actions on boot)
        agent_listen = active.get("agent_listen", "127.0.0.1:8780")
        agent_port = agent_listen.rsplit(":", 1)[-1]
        records["agent"] = start_one("agent", commands["agent"], release, digest, log_dir)
        atomic_json(state_file, records)
        until = time.monotonic() + 8.0
        agent_ok = False
        while time.monotonic() < until and matches(records["agent"]):
            try:
                areq = urllib.request.Request(f"http://127.0.0.1:{agent_port}/health")
                with urllib.request.urlopen(areq, timeout=1.0) as aresp:
                    ahealth = json.loads(aresp.read())
                if ahealth.get("ok") is True:
                    agent_ok = True
                    break
            except Exception:
                pass
            time.sleep(0.15)
        if not agent_ok:
            raise RuntimeError(f"agent failed readiness; see {log_dir}/agent.log")

        print(
            json.dumps(
                {
                    "ready": True,
                    "writable": active.get("writable", False),
                    "policy_mode": last_health.get("policy_mode"),
                    "model_loaded": last_health.get("model_loaded"),
                    "runtime_read_only": last_health.get("runtime_read_only"),
                    "agent_ready": True,
                    "log_dir": str(log_dir),
                },
                indent=2,
            )
        )
        return
    except BaseException:
        for n in reversed(NAMES):
            stop_one(records.get(n))
        atomic_json(state_file, {})
        raise


def do_role(active: dict, state_file: Path, active_path: Path, op: str, role: str):
    name = ROLE_MAP[role]
    records = read_json(state_file) if state_file.exists() else {}
    if op == "stop":
        if name == "runtime":
            best_effort_stop_and_stand(active)
        stop_one(records.get(name))
        records.pop(name, None)
        atomic_json(state_file, records)
        print(json.dumps({"stopped": role, "ok": True}))
        return
    # op == "start"
    if matches(records.get(name)):
        print(json.dumps({"started": role, "already_running": True}))
        return
    release = Path(active["release"])
    digest = config_digest_for(active)
    commands = make_commands(release, active)
    log_dir = Path(active["log_dir"]) / "processes" / str(time.time_ns())
    log_dir.mkdir(parents=True, mode=0o700, exist_ok=True)
    records[name] = start_one(
        name,
        commands[name],
        release,
        digest,
        log_dir,
        active_path=active_path if name == "console" else None,
    )
    atomic_json(state_file, records)
    until = time.monotonic() + 8.0
    if name == "runtime":
        while time.monotonic() < until and matches(records[name]):
            if Path(active["runtime_socket"]).exists():
                break
            time.sleep(0.1)
    elif name == "policy":
        while time.monotonic() < until and matches(records[name]):
            if Path(active["policy_socket"]).exists():
                break
            time.sleep(0.1)
    print(json.dumps({"started": role, "running": matches(records[name]), "pid": records[name]["pid"]}))


def run(active_path: Path, action: str):
    active = read_json(active_path)
    run_dir = Path(active["run_dir"])
    run_dir.mkdir(parents=True, mode=0o700, exist_ok=True)
    state_file = run_dir / "processes.json"

    if action == "status":
        old = read_json(state_file) if state_file.exists() else {}
        print(
            json.dumps(
                {
                    "writable": active.get("writable", False),
                    "policy_mode": active.get("policy_mode", "x2-passthrough"),
                    "release": active.get("release"),
                    "processes": {
                        n: {"running": matches(old.get(n)), "identity": old.get(n)}
                        for n in NAMES
                    },
                },
                indent=2,
            )
        )
        return

    with (run_dir / "manager.lock").open("a") as lock_f:
        fcntl.flock(lock_f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if action == "stop":
            do_stop(active, state_file)
            print(json.dumps({"stopped": True}))
        elif action == "start":
            do_start(active, state_file, active_path=active_path)
        elif action == "restart":
            do_stop(active, state_file)
            do_start(active, state_file, active_path=active_path)
        elif action.startswith(("start-", "stop-")) and action.split("-", 1)[1] in ROLE_MAP:
            op, role = action.split("-", 1)
            do_role(active, state_file, active_path, op, role)
        elif action in ("set-readonly", "set-writable"):
            new_writable = action == "set-writable"
            do_stop(active, state_file)
            active["writable"] = new_writable
            atomic_json(active_path, active)
            rt_cfg_path = Path(active["runtime_config"])
            rt_cfg = read_json(rt_cfg_path)
            rt_cfg["writable"] = new_writable
            atomic_json(rt_cfg_path, rt_cfg)
            print(json.dumps({"writable": new_writable, "restarting": True}))
            do_start(active, state_file, active_path=active_path)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--active",
        default="/home/agi/embodied_edge/config/x2-active.json",
        type=Path,
    )
    parser.add_argument("action", choices=ACTIONS)
    args = parser.parse_args()
    run(args.active, args.action)
