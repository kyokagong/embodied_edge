#!/usr/bin/env bash
# One control-core and one policy-runner, independent of compatible model version.
set -euo pipefail
q1_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
q1_model="$q1_root/resources/policies/q1/mimic/q1-mimic-26000-3ffa58cc561228b1"
q1_split=""
while (($#)); do
    case "$1" in
        --split-models) q1_split="${2:?Split directory required}"; shift 2 ;;
        --model-package) q1_model="${2:?Model package required}"; shift 2 ;;
        --help|-h) printf 'Usage: %s [--model-package IMMUTABLE_RELEASE_DIRECTORY] [--split-models DIRECTORY]\nBuild generic control-core/policy-runner for Q1. Never contacts hardware.\n' "$0"; exit 0 ;;
        *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
    esac
done
test -f "$q1_model/release.json"
source "$q1_root/scripts/cargo-paths.sh"
q1_target_dir="$(workspace_target_directory "$q1_root")"
export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc
export CC_aarch64_unknown_linux_gnu=aarch64-linux-gnu-gcc
export CXX_aarch64_unknown_linux_gnu=aarch64-linux-gnu-g++
cd "$q1_root"
cargo build --offline --locked --release --target aarch64-unknown-linux-gnu -p control-core -p policy-runner --features policy-runner/supermimic --bin control-core --bin policy-runner
q1_output="$q1_root/artifacts/q1/onboard-services/arm64"
mkdir -p "$q1_output"
q1_stage="$(mktemp -d "$q1_output/.incoming.XXXXXX")"
trap 'rm -rf -- "$q1_stage"' EXIT
mkdir -p "$q1_stage/bin" "$q1_stage/lib" "$q1_stage/notices" "$q1_stage/tools" "$q1_stage/model"
cp "$q1_target_dir/aarch64-unknown-linux-gnu/release/control-core" "$q1_target_dir/aarch64-unknown-linux-gnu/release/policy-runner" "$q1_stage/bin/"
cp "$q1_root"/artifacts/q1/guardian/ort-arm64/*.so* "$q1_stage/lib/"
cp "$q1_root/artifacts/q1/guardian/ort-arm64/provenance.json" "$q1_stage/notices/ort-provenance.json"
cp "$q1_root/Cargo.lock" "$q1_stage/notices/"
cp -rL "$q1_model/." "$q1_stage/model/"
if [[ -n "$q1_split" ]]; then
    test -f "$q1_split/manifest.json"
    mkdir "$q1_stage/split-models"
    cp -rL "$q1_split/." "$q1_stage/split-models/"
fi
cp "$q1_root/deploy/q1/onboard/manage.py" "$q1_root/deploy/q1/onboard/processes.py" "$q1_root/deploy/q1/onboard/install.py" "$q1_root/deploy/q1/onboard/cleanup.py" "$q1_root/deploy/q1/onboard/recovery.py" "$q1_stage/tools/"
cp "$q1_root/scripts/q1/supervised-trial.py" "$q1_stage/tools/"
cp "$q1_root/scripts/q1/sdk-session.py" "$q1_stage/tools/"
cp "$q1_root/crates/robot-runtime/src/adapters/q1/joint_stop.py" "$q1_stage/tools/q1-joint-stop.py"
cp "$q1_root/crates/robot-runtime/src/adapters/q1/odometry_process.py" "$q1_stage/tools/q1-odometry.py"
cp "$q1_root/crates/robot-runtime/src/adapters/q1/camera_process.py" "$q1_stage/tools/q1-camera.py"
cp "$q1_root/artifacts/q1/training-alignment/2026-11-07/deployed_hardware.json" "$q1_stage/notices/q1-historical-hardware.json"
cat > "$q1_stage/run" <<'RUN'
#!/usr/bin/env bash
set -euo pipefail
q1_release="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
q1_program="${1:?Select control-core or policy-runner}"
shift
case "$q1_program" in
    policy-runner)
        export ORT_DYLIB_PATH="$q1_release/lib/libonnxruntime.so.1.23.2"
        export LD_LIBRARY_PATH="$q1_release/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
        ;;
    q1-odometry|q1-camera)
        # ROS setup scripts read optional, unset variables during environment setup.
        set +u
        source /opt/ros/humble/setup.bash
        source /robot/software/interface/setup.bash
        set -u
        export FASTRTPS_DEFAULT_PROFILES_FILE=/robot/software/entry/cfg/develop/ros_dds_configuration.xml
        export ROS_LOCALHOST_ONLY=0
        export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        exec /usr/bin/python3 "$q1_release/tools/${q1_program}.py" "$@"
        ;;
    control-core) ;;
    *) exit 2 ;;
esac
exec "$q1_release/bin/$q1_program" "$@"
RUN
chmod +x "$q1_stage/run"
python3 "$q1_root/deploy/q1/policy/validate_arm64.py" --package "$q1_stage" --sysroot "$q1_root/toolchains/q1/rootfs" --report "$q1_stage/notices/arm64-dependency-closure.json"
python3 - "$q1_root" "$q1_stage" "$q1_output" <<'PY'
import sys, shutil
from pathlib import Path
sys.path.insert(0,str(Path(sys.argv[1])/'deploy/q1/policy'))
from manage import seal,verify_package
stage,output=map(Path,sys.argv[2:])
identity=seal(stage);destination=output/identity
if destination.exists():
    verify_package(destination)
    if (destination/'SHA256SUMS').read_bytes()!=(stage/'SHA256SUMS').read_bytes():
        raise SystemExit('Immutable package mismatch')
    shutil.rmtree(stage)
else:stage.rename(destination)
print('Unified onboard ARM64 package: '+str(destination))
print('Package identity: '+identity)
PY
