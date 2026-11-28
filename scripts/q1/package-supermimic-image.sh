#!/usr/bin/env bash
set -euo pipefail
if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
    printf 'Usage: %s [arguments]\nBuild or package locally using the root workspace; no robot access.\n' "$0"
    exit 0
fi
# Run inside the project's Humble build container after the native release build.
q1_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$q1_root/scripts/cargo-paths.sh"
q1_target_dir="$(workspace_target_directory "$q1_root")"
q1_stage="$q1_root/artifacts/q1/supermimic/mini-runtime"
q1_archives="$q1_root/artifacts/q1/supermimic/mini-packages"
q1_ort="${Q1_ORT_SOURCE:-/opt/ort}"
for binary in q1-edge q1-guard-net q1-rt q1-air-check; do
    test -x "$q1_target_dir/release/$binary"
done
archive="$("$q1_root/scripts/q1/package-rust.sh" "$q1_target_dir/release/q1-edge" /opt/q1_ros/install/aimdk_msgs "$q1_archives")"
mkdir -p "$q1_stage/ort"
tar -xzf "$archive" --strip-components=1 -C "$q1_stage"
cp "$q1_ort/libonnxruntime.so.1.23.2" "$q1_ort/libonnxruntime_providers_shared.so" "$q1_stage/ort/"
(
    cd "$q1_stage"
    find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS
    sha256sum -c SHA256SUMS >/dev/null
)
printf 'Verified Mini PC runtime: %s\n' "$q1_stage"
