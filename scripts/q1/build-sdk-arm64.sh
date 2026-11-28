#!/usr/bin/env bash
# Build/package the native SDK entry points only; never contacts a robot.
set -euo pipefail
q1_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
q1_package_only=false
q1_output="$q1_root/artifacts/q1/sdk/arm64"
while (($#)); do
    case "$1" in
        --package-only) q1_package_only=true; shift ;;
        --output) q1_output="${2:?Output directory required}"; shift 2 ;;
        --help|-h) printf 'Usage: %s [--package-only] [--output DIRECTORY]\nBuild q1-sdk-inspect/server in the existing cross-build container, audit ARM64 dependencies, and seal a local package. No robot access.\n' "$0"; exit 0 ;;
        *) printf 'Unknown argument: %s\n' "$1" >&2; exit 2 ;;
    esac
done
source "$q1_root/scripts/cargo-paths.sh"
q1_target_dir="$(workspace_target_directory "$q1_root")"
q1_arm_ros="$q1_root/toolchains/q1/rootfs/opt/ros/humble"
q1_arm_sdk="$q1_root/toolchains/q1/aimdk_msgs"
if ! "$q1_package_only"; then
    test -f "$q1_arm_ros/lib/librcl.so"
    command -v aarch64-linux-gnu-gcc
    python3 "$q1_root/scripts/q1/build_arm64_sdk.py"
    set +u
    source /opt/ros/humble/setup.bash
    source /opt/q1_ros/install/setup.bash
    set -u
    export R2R_HOST_PREFIX_PATH="$AMENT_PREFIX_PATH"
    export R2R_TARGET_PREFIX_PATH="$q1_arm_sdk:$q1_arm_ros"
    export IDL_PACKAGE_FILTER="aimdk_msgs;builtin_interfaces;std_msgs;geometry_msgs;sensor_msgs;nav_msgs;std_srvs;rcl_interfaces;rosgraph_msgs;action_msgs;unique_identifier_msgs"
    export ROS_DISTRO=humble
    export AMENT_PREFIX_PATH="$q1_arm_sdk:$q1_arm_ros"
    export CMAKE_PREFIX_PATH="$AMENT_PREFIX_PATH"
    export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc
    export CC_aarch64_unknown_linux_gnu=aarch64-linux-gnu-gcc
    export CXX_aarch64_unknown_linux_gnu=aarch64-linux-gnu-g++
    export BINDGEN_EXTRA_CLANG_ARGS_aarch64_unknown_linux_gnu='--sysroot=/usr/aarch64-linux-gnu'
    export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_RUSTFLAGS="-C link-arg=-Wl,-rpath-link,$q1_arm_ros/lib -C link-arg=-Wl,-rpath-link,$q1_arm_sdk/lib"
    (cd "$q1_root"; cargo build --offline --release --locked --target aarch64-unknown-linux-gnu -p robot-runtime --features ros2,execution-v3 --bin q1-sdk-inspect --bin q1-sdk-server)
fi
mkdir -p "$q1_output"
q1_stage="$(mktemp -d "$q1_output/.sdk-package.XXXXXX")"
trap 'rm -rf -- "$q1_stage"' EXIT
mkdir -p "$q1_stage/bin" "$q1_stage/lib" "$q1_stage/config" "$q1_stage/notices"
cp "$q1_target_dir/aarch64-unknown-linux-gnu/release/q1-sdk-inspect" "$q1_target_dir/aarch64-unknown-linux-gnu/release/q1-sdk-server" "$q1_stage/bin/"
cp "$q1_arm_sdk"/lib/*.so "$q1_stage/lib/"
cp -rL "$q1_arm_sdk/share" "$q1_stage/"
cp "$q1_root/config/runtime/q1-sdk-source.readonly.example.json" "$q1_stage/config/source.readonly.json"
cp "$q1_root/config/runtime/q1-sdk.readonly.example.json" "$q1_stage/config/entry.readonly.json"
cp "$q1_root/Cargo.lock" "$q1_stage/notices/"
cp "$q1_root/vendor/primebot_sdk/provenance.json" "$q1_stage/notices/sdk-provenance.json"
cp "$q1_root/vendor/r2r_common_cross/CROSS_PATCH.json" "$q1_stage/notices/"
cat > "$q1_stage/run" <<'RUN'
#!/usr/bin/env bash
set -eo pipefail
q1_sdk_release="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
export LD_LIBRARY_PATH="$q1_sdk_release/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export AMENT_PREFIX_PATH="$q1_sdk_release${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
q1_sdk_program="${1:?Select q1-sdk-inspect or q1-sdk-server}"
shift
case "$q1_sdk_program" in q1-sdk-inspect|q1-sdk-server) ;; *) exit 2 ;; esac
exec "$q1_sdk_release/bin/$q1_sdk_program" "$@"
RUN
chmod +x "$q1_stage/run"
python3 "$q1_root/deploy/q1/policy/validate_arm64.py" --package "$q1_stage" --sysroot "$q1_root/toolchains/q1/rootfs" --report "$q1_stage/notices/arm64-dependency-closure.json"
python3 - "$q1_stage" "$q1_output" <<'PY'
from pathlib import Path
import hashlib, json, os, shutil, sys
stage, output = map(Path, sys.argv[1:])
def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()
files = sorted(p for p in stage.rglob('*') if p.is_file())
manifest = ''.join(digest(p)+'  '+p.relative_to(stage).as_posix()+'\n' for p in files)
(stage/'SHA256SUMS').write_text(manifest)
identity = hashlib.sha256(manifest.encode()).hexdigest()
destination = output / identity
if destination.exists():
    if (destination/'SHA256SUMS').read_text() != manifest:
        raise SystemExit('Existing SDK package identity mismatch')
    for source in files:
        relative = source.relative_to(stage)
        if not (destination / relative).is_file() or digest(destination / relative) != digest(source):
            raise SystemExit('Existing SDK package contents changed: ' + str(relative))
    shutil.rmtree(stage)
else:
    stage.rename(destination)
print(json.dumps({'package':str(destination),'sha256':identity,'architecture':'aarch64','hardware_publisher_started':False}))
PY
