#!/usr/bin/env bash
set -euo pipefail
if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
    printf 'Usage: %s [arguments]\nBuild or package locally using the root workspace; no robot access.\n' "$0"
    exit 0
fi
q1_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$q1_root/scripts/cargo-paths.sh"
q1_target_dir="$(workspace_target_directory "$q1_root")"
cd "$q1_root"
export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc
cargo build --release --locked --target aarch64-unknown-linux-gnu -p policy-runner --features supermimic --bin q1-model-check
printf 'Built read-only model checker: %s\n' "$q1_target_dir/aarch64-unknown-linux-gnu/release/q1-model-check"
