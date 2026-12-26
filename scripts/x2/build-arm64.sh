#!/usr/bin/env bash
# Build sealed ARM64 Lingxi X2 Phase 1 release package (x2-sdk-server, policy-runner, control-core).
# Run inside the Rust cross-build container (embodied-edge-build-20261117). Never contacts hardware.
set -euo pipefail

x2_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$x2_root/scripts/cargo-paths.sh"
x2_target="$(workspace_target_directory "$x2_root")"

x2_arm_ros="$x2_root/toolchains/q1/rootfs/opt/ros/humble"
x2_arm_sdk="$x2_root/toolchains/x2/aimdk_msgs"
x2_host_sdk="$x2_root/toolchains/x2/host_aimdk_msgs"

test -f "$x2_arm_ros/lib/librcl.so"
test -f "$x2_arm_sdk/lib/libaimdk_msgs__rosidl_typesupport_c.so"
test -f "$x2_host_sdk/lib/libaimdk_msgs__rosidl_typesupport_introspection_c.so"

export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc
export CC_aarch64_unknown_linux_gnu=aarch64-linux-gnu-gcc
export CXX_aarch64_unknown_linux_gnu=aarch64-linux-gnu-g++

cd "$x2_root"
# 1) Build non-ROS2 services (policy-runner, control-core, agent, navi-core, visual-runner, yolo-runner) cleanly without r2r
cargo build --offline --locked --release --target aarch64-unknown-linux-gnu \
    -p policy-runner -p control-core -p agent -p navi-core -p visual-runner -p yolo-runner \
    --features policy-runner/supermimic \
    --bin policy-runner --bin control-core --bin agent --bin navi-core --bin visual-runner --bin yolo-runner

# 2) Build x2-sdk-server and pure-Rust x2-media-server with native Rust r2r ROS 2 bindings against X2 aimdk_msgs
(
    set +u
    source /opt/ros/humble/setup.bash
    set -u
    export R2R_HOST_PREFIX_PATH="$x2_host_sdk:$AMENT_PREFIX_PATH"
    export R2R_TARGET_PREFIX_PATH="$x2_arm_sdk:$x2_arm_ros"
    export LD_LIBRARY_PATH="$x2_host_sdk/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export IDL_PACKAGE_FILTER="aimdk_msgs;builtin_interfaces;std_msgs;geometry_msgs;sensor_msgs;nav_msgs;visualization_msgs;std_srvs;rcl_interfaces;rosgraph_msgs;action_msgs;unique_identifier_msgs"
    export ROS_DISTRO=humble
    export AMENT_PREFIX_PATH="$x2_arm_sdk:$x2_arm_ros"
    export CMAKE_PREFIX_PATH="$AMENT_PREFIX_PATH"
    export BINDGEN_EXTRA_CLANG_ARGS_aarch64_unknown_linux_gnu='--sysroot=/usr/aarch64-linux-gnu'
    export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_RUSTFLAGS="-C link-arg=-Wl,-rpath-link,$x2_arm_ros/lib -C link-arg=-Wl,-rpath-link,$x2_arm_sdk/lib"
    cargo build --offline --locked --release --target aarch64-unknown-linux-gnu \
        -p robot-runtime \
        --features x2-ros2,execution-v3 \
        --bin x2-sdk-server --bin x2-media-server
)

x2_output="$x2_root/artifacts/x2/services/arm64"
mkdir -p "$x2_output"
x2_stage="$(mktemp -d "$x2_output/.incoming.XXXXXX")"
trap 'rm -rf -- "$x2_stage"' EXIT

mkdir -p "$x2_stage/bin" "$x2_stage/tools" "$x2_stage/notices" "$x2_stage/config/agent" "$x2_stage/resources/robots/x2" "$x2_stage/aimdk_msgs/lib"
cp "$x2_target/aarch64-unknown-linux-gnu/release/"{x2-sdk-server,x2-media-server,policy-runner,navi-core,visual-runner,yolo-runner,control-core,agent} "$x2_stage/bin/"
cp "$x2_arm_sdk/lib/"libaimdk_msgs__*.so "$x2_stage/aimdk_msgs/lib/"
cp "$x2_root/crates/visual-runner/csrc/trt_stereo_shim.cpp" "$x2_stage/tools/"
cp "$x2_root/scripts/x2/build-trt-shim-onboard.sh" "$x2_stage/tools/"
cp "$x2_root/deploy/x2/"{manage.py,install.py,run-podman.sh} "$x2_stage/tools/"
cp "$x2_root/config/runtime/x2-highlevel.example.json" "$x2_stage/config/"
cp "$x2_root/config/runtime/x2-fastdds-udp.xml" "$x2_stage/config/"
cp "$x2_root/config/agent/"* "$x2_stage/config/agent/"
cp -R "$x2_root/skills" "$x2_stage/skills"
find "$x2_stage/skills" -name "__pycache__" -type d -exec rm -rf {} + 2>/dev/null || true
cp -R "$x2_root/resources/robots/x2/"* "$x2_stage/resources/robots/x2/"
cp "$x2_root/Cargo.lock" "$x2_stage/notices/"
cp "$x2_root/vendor/aimdk_x2/"{README.md,provenance.json} "$x2_stage/notices/"
cp "$x2_root/vendor/r2r_common_cross/CROSS_PATCH.json" "$x2_stage/notices/"

python3 - "$x2_stage" "$x2_output" <<'PY'
import hashlib, shutil, sys
from pathlib import Path
stage, output = map(Path, sys.argv[1:])
manifest = "".join(
    f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(stage)}\n"
    for p in sorted(stage.rglob("*"))
    if p.is_file()
).encode("utf-8")
(stage / "SHA256SUMS").write_bytes(manifest)
identity = hashlib.sha256(manifest).hexdigest()
dest = output / identity
if dest.exists():
    if (dest / "SHA256SUMS").read_bytes() != manifest:
        raise SystemExit("immutable package mismatch")
    shutil.rmtree(stage)
else:
    stage.rename(dest)
print(dest)
PY
