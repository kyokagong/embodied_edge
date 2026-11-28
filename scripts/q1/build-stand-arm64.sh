#!/usr/bin/env bash
set -euo pipefail
if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
    printf 'Usage: %s [arguments]\nBuild or package locally using the root workspace; no robot access.\n' "$0"
    exit 0
fi
q1_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$q1_root/scripts/cargo-paths.sh"
q1_target_dir="$(workspace_target_directory "$q1_root")"
# Reuse the checked Q1 SDK cross-build environment; never compile on the robot.
source "$q1_root/scripts/q1/build-onboard-edge-arm64.sh"
cd "$q1_root"
cargo build --release --locked --target aarch64-unknown-linux-gnu -p robot-runtime -p q1-legacy --features robot-runtime/ros2,robot-runtime/supermimic,q1-legacy/supermimic --bin q1-rt --bin q1-stand
stand_package="$q1_root/artifacts/q1/stand/arm64"
mkdir -p "$stand_package/bin" "$stand_package/lib" "$stand_package/config" "$stand_package/notices"
cp "$q1_target_dir/aarch64-unknown-linux-gnu/release/q1-rt" "$q1_target_dir/aarch64-unknown-linux-gnu/release/q1-stand" "$stand_package/bin/"
cp "$q1_root"/toolchains/q1/aimdk_msgs/lib/*.so "$stand_package/lib/"
cp -a "$q1_root/toolchains/q1/aimdk_msgs/share" "$stand_package/"
cp "$q1_root"/artifacts/q1/guardian/ort-arm64/*.so* "$stand_package/lib/"
cp "$q1_root/resources/robots/q1/config/supermimic-stand-trial.json" "$stand_package/config/hardware.json"
cp Cargo.lock "$stand_package/notices/"
cp "$q1_root/artifacts/q1/guardian/ort-arm64/provenance.json" "$stand_package/notices/ort-provenance.json"
cp "$q1_root/artifacts/q1/reports/stand-hardware-map.json" "$stand_package/notices/"
cp "$q1_root/deploy/q1/supermimic/start-stand-onboard.sh" "$stand_package/start"
cat > "$stand_package/run" <<'RUN'
#!/usr/bin/env bash
set -eo pipefail
stand_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
export LD_LIBRARY_PATH="$stand_root/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export AMENT_PREFIX_PATH="$stand_root${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export ORT_DYLIB_PATH="$stand_root/lib/libonnxruntime.so.1.23.2"
program="${1:?Select q1-rt or q1-stand}"; shift
case "$program" in q1-rt|q1-stand) ;; *) exit 2;; esac
exec "$stand_root/bin/$program" "$@"
RUN
chmod +x "$stand_package/run" "$stand_package/start"
(cd "$stand_package"; find bin lib config notices share run start -type f -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS; sha256sum -c SHA256SUMS >/dev/null)
printf 'Real stand package: %s\n' "$stand_package"
