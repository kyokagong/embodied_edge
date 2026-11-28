#!/usr/bin/env bash
# Build SDK-optional receiver and native capture together, preserve a stable PC binary.
set -euo pipefail
if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    echo 'Usage: scripts/pico/build-pc.sh (Rust toolchain required; no device access)'
    exit 0
fi
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd -- "$root"
source "$root/scripts/cargo-paths.sh"
target_dir="$(workspace_target_directory "$root")"
cargo build --locked -p mocap-service --features native
cargo build --locked -p control-core --bin mocap-console
mkdir -p "$target_dir/pico-pc/bin"
cp "$target_dir/debug/mocap-service" "$target_dir/debug/mocap-console" "$target_dir/pico-pc/bin/"
printf 'PC binaries: %s\n' "$target_dir/pico-pc/bin"
echo 'Set PICO_BIN_DIR to this directory if using a custom Cargo target directory.'
