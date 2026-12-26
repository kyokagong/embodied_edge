#!/usr/bin/env python3
"""Install a sealed Lingxi X2 Phase 1 release under /home/agi/embodied_edge/.

Never touches /home/agi/aimdk* (reads prebuilt aimdk_msgs read-only to bundle an isolated copy
inside the release directory), never touches /opt, /etc, or systemd.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import pwd
import shutil
import sys
import time

sys.path.insert(0, str(Path(__file__).parent))
from manage import atomic_json, matches, verify_release


def seal_directory(path: Path) -> str:
    lines = []
    for p in sorted(path.rglob("*")):
        if p.is_file() and p.name != "SHA256SUMS":
            if p.is_symlink():
                raise RuntimeError(f"refusing to seal symlink: {p}")
            digest = hashlib.sha256(p.read_bytes()).hexdigest()
            lines.append(f"{digest}  {p.relative_to(path)}\n")
    manifest = "".join(lines).encode("utf-8")
    (path / "SHA256SUMS").write_bytes(manifest)
    return hashlib.sha256(manifest).hexdigest()


def install(package: Path, base_dir: Path, user: str, writable: bool, listen: str, media_listen: str):
    verify_release(package)
    account = pwd.getpwnam(user)

    config_dir = base_dir / "config"
    releases_dir = base_dir / "releases"
    run_dir = base_dir / "run"
    log_dir = base_dir / "logs"
    data_dir = base_dir / "data"

    active_path = config_dir / "x2-active.json"
    if active_path.exists():
        prev = json.loads(active_path.read_text())
        state_file = Path(prev.get("run_dir", str(run_dir))) / "processes.json"
        if state_file.exists():
            old = json.loads(state_file.read_text())
            if any(matches(r) for r in old.values()):
                raise RuntimeError("stop existing X2 processes before installing")

    for d in (
        base_dir,
        config_dir,
        releases_dir,
        run_dir,
        log_dir,
        log_dir / "processes",
        log_dir / "agent_audit",
        data_dir,
        data_dir / "semantic_maps",
    ):
        d.mkdir(parents=True, exist_ok=True)
        if os.geteuid() == 0:
            os.chown(d, account.pw_uid, account.pw_gid)
        d.chmod(0o700)

    # Assemble release with a self-contained snapshot of prebuilt aarch64 aimdk_msgs
    stage = releases_dir / f".staging-{time.time_ns()}"
    shutil.copytree(package, stage)
    (stage / "SHA256SUMS").unlink(missing_ok=True)

    # Prefer bundled aarch64 aimdk_msgs/lib from the sealed release (ABI-matched to native r2r x2-sdk-server);
    # keep optional Python dist-packages snapshot only if needed by auxiliary tools.
    bundled_lib = stage / "aimdk_msgs/lib"
    common_py = Path("/agibot/software/common/local/lib/python3.10/dist-packages/aimdk_msgs")
    common_lib = Path("/agibot/software/common/lib")
    prebuilt = Path("/home/agi/aimdk/src/aimdk_msgs/prebuilt_aarch64")
    aimdk_py_dst = None
    aimdk_lib_dst = bundled_lib if bundled_lib.is_dir() and any(bundled_lib.glob("libaimdk_msgs__*.so")) else None
    if aimdk_lib_dst is None:
        if common_py.is_dir() and common_lib.is_dir():
            aimdk_py_dst = stage / "aimdk_msgs/python"
            aimdk_lib_dst = stage / "aimdk_msgs/lib"
            shutil.copytree(common_py, aimdk_py_dst / "aimdk_msgs", symlinks=False)
            aimdk_lib_dst.mkdir(parents=True, exist_ok=True)
            for lib in common_lib.glob("libaimdk_msgs__*.so*"):
                if lib.is_file():
                    shutil.copy2(lib.resolve(), aimdk_lib_dst / lib.name)
        elif (prebuilt / "local/lib/python3.10/dist-packages").is_dir() and (prebuilt / "lib").is_dir():
            aimdk_py_dst = stage / "aimdk_msgs/python"
            aimdk_lib_dst = stage / "aimdk_msgs/lib"
            shutil.copytree(prebuilt / "local/lib/python3.10/dist-packages", aimdk_py_dst, symlinks=False)
            shutil.copytree(prebuilt / "lib", aimdk_lib_dst, symlinks=False)

    identity = seal_directory(stage)
    release = releases_dir / identity
    if release.exists():
        verify_release(release)
        shutil.rmtree(stage)
    else:
        stage.rename(release)

    for p in [release, *release.rglob("*")]:
        if os.geteuid() == 0:
            os.chown(p, account.pw_uid, account.pw_gid)
        if p.is_dir():
            p.chmod(0o755)
        elif p.parent.name == "bin" or p.suffix in (".py", ".sh"):
            p.chmod(0o755)
        else:
            p.chmod(0o644)

    runtime_socket = str(run_dir / "x2-runtime.sock")
    policy_socket = str(run_dir / "x2-policy.sock")
    visual_socket = str(run_dir / "x2-visual.sock")
    yolo_socket = str(run_dir / "x2-yolo.sock")
    navi_socket = str(run_dir / "x2-navi.sock")
    lock_file = str(run_dir / "x2-sdk.lock")
    stereo_listen = "127.0.0.1:9745"
    semantic_maps_dir = data_dir / "semantic_maps"
    agent_cfg_path = config_dir / "agent-config.json"

    runtime_cfg = {
        "schema": "embodied.x2.runtime/v1",
        "writable": writable,
        "robot_sn": os.environ.get("AGIBOT_SN", "X220026C3Z0041"),
        "sku": os.environ.get("AGIBOT_SKU", "X2 Ultra"),
        "firmware_version": os.environ.get("AGIBOT_SOFTWARE_VERSION", "v1.1.4"),
        "aimdk_lib_dir": str(release / "aimdk_msgs/lib") if aimdk_lib_dst else None,
        "dds_profile": str(release / "config/x2-fastdds-udp.xml") if (release / "config/x2-fastdds-udp.xml").is_file() else "/agibot/data/home/agi/.aima/env/ros_dds_configuration.xml",
        "media_listen": media_listen,
        "lidar_topic": "/aima/hal/sensor/lidar_chest_front/lidar_pointcloud_down_sampling",
        "speed_bounds": {
            "forward": {"min": -0.4, "max": 0.4},
            "lateral": {"min": -0.6, "max": 0.6},
            "angular": {"min": -0.9, "max": 0.9},
        },
        "default_max_arm_vel_rad_s": 0.5,
        "default_max_claw_vel_per_s": 1.5,
        "lock_file": lock_file,
        "log_dir": str(log_dir),
    }

    policy_cfg = {
        "schema": "embodied.x2.passthrough_policy/v1",
        "model_contract": "x2-passthrough-v1",
        "policy_mode": "x2-passthrough",
        "runtime_socket": runtime_socket,
        "log_dir": str(log_dir),
    }

    visual_cfg = {
        "schema": "embodied.x2.visual_runner/v1",
        "socket": visual_socket,
        "log_dir": str(log_dir),
        "media_url": f"http://{media_listen}",
        "stereo_trt": {
            "enabled": True,
            "listen": stereo_listen,
            "shim_path": str(base_dir / "models/stereo/libx2_trt_stereo.so"),
            "engine_path": str(base_dir / "models/stereo/fast_foundationstereo_320x480_fp16.engine"),
            "eager_load": False,
        },
    }

    yolo_cfg = {
        "schema": "embodied.x2.yolo_runner/v1",
        "socket": yolo_socket,
        "log_dir": str(log_dir),
        "backend": "remote_vlm_async",
        "trt_shim_path": str(base_dir / "models/yolo/libx2_trt_yolo.so"),
        "trt_engine_path": str(base_dir / "models/yolo/yoloworld_v2_s_fp16.engine"),
        "idle_unload_secs": 60,
        "agent_config_path": str(agent_cfg_path),
    }

    navi_cfg = {
        "schema": "embodied.x2.navi_core/v1",
        "socket": navi_socket,
        "runtime_socket": runtime_socket,
        "visual_socket": visual_socket,
        "yolo_socket": yolo_socket,
        "media_url": f"http://{media_listen}",
        "vendor_maps_dir": "/agibot/data/var/MapManagerModule",
        "semantic_maps_dir": str(semantic_maps_dir),
        "log_dir": str(log_dir),
    }

    runtime_cfg_path = config_dir / "x2-runtime.json"
    policy_cfg_path = config_dir / "x2-policy.json"
    visual_cfg_path = config_dir / "x2-visual.json"
    yolo_cfg_path = config_dir / "x2-yolo.json"
    navi_cfg_path = config_dir / "x2-navi.json"
    for p, val in (
        (runtime_cfg_path, runtime_cfg),
        (policy_cfg_path, policy_cfg),
        (visual_cfg_path, visual_cfg),
        (yolo_cfg_path, yolo_cfg),
        (navi_cfg_path, navi_cfg),
    ):
        atomic_json(p, val, mode=0o600)
        if os.geteuid() == 0:
            os.chown(p, account.pw_uid, account.pw_gid)

    if active_path.exists():
        backup = config_dir / f"x2-active.before-{time.time_ns()}.json"
        shutil.copyfile(active_path, backup)
        if os.geteuid() == 0:
            os.chown(backup, account.pw_uid, account.pw_gid)

    agent_listen = "127.0.0.1:8780"
    active = {
        "schema": "embodied.x2.deployment/v1",
        "robot_family": "x2",
        "writable": writable,
        "policy_mode": "x2-passthrough",
        "release": str(release),
        "runtime_config": str(runtime_cfg_path),
        "policy_config": str(policy_cfg_path),
        "visual_config": str(visual_cfg_path),
        "yolo_config": str(yolo_cfg_path),
        "navi_config": str(navi_cfg_path),
        "agent_config": str(agent_cfg_path),
        "agent_listen": agent_listen,
        "agent_data_dir": str(data_dir),
        "runtime_socket": runtime_socket,
        "policy_socket": policy_socket,
        "visual_socket": visual_socket,
        "yolo_socket": yolo_socket,
        "navi_socket": navi_socket,
        "run_dir": str(run_dir),
        "log_dir": str(log_dir),
        "listen": listen,
        "media_listen": media_listen,
        "stereo_listen": stereo_listen,
    }
    atomic_json(active_path, active, mode=0o600)
    if os.geteuid() == 0:
        os.chown(active_path, account.pw_uid, account.pw_gid)

    print(
        json.dumps(
            {
                "active": str(active_path),
                "release": str(release),
                "user": user,
                "writable": writable,
                "aimdk_bundled": bool(aimdk_py_dst),
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package", required=True, type=Path)
    parser.add_argument("--base-dir", default="/home/agi/embodied_edge", type=Path)
    parser.add_argument("--user", default="agi")
    parser.add_argument("--writable", action="store_true", help="Authorize writable hardware control")
    parser.add_argument("--listen", default="0.0.0.0:8772")
    parser.add_argument("--media-listen", default="127.0.0.1:9741")
    args = parser.parse_args()
    install(
        args.package.resolve(),
        args.base_dir.resolve(),
        args.user,
        args.writable,
        args.listen,
        args.media_listen,
    )
