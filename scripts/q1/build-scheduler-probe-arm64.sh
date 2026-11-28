#!/usr/bin/env bash
set -euo pipefail
if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
    printf 'Usage: %s [arguments]\nBuild or package locally using the root workspace; no robot access.\n' "$0"
    exit 0
fi
q1_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$q1_root/scripts/cargo-paths.sh"
q1_target_dir="$(workspace_target_directory "$q1_root")"
mkdir -p "$q1_root/artifacts/q1/scheduler-probe/bin"
cd "$q1_root"
export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc
cargo build --release --locked --target aarch64-unknown-linux-gnu -p robot-runtime --features scheduler-probe --bin scheduler-probe
cp "$q1_target_dir/aarch64-unknown-linux-gnu/release/scheduler-probe" "$q1_root/artifacts/q1/scheduler-probe/bin/scheduler-probe"
(
    cd "$q1_root/artifacts/q1/scheduler-probe"
    sha256sum bin/scheduler-probe > SHA256SUMS
)
