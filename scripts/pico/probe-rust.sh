#!/usr/bin/env bash
# Real Rust C ABI diagnostic; never runs alongside this project's capture client.
set -euo pipefail
if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    echo 'Usage: scripts/pico/probe-rust.sh [--seconds N]'
    echo 'Start run-pc-service.sh separately. Outputs actual SDK events/device IDs; no motion.'
    exit 0
fi
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$root/scripts/pico/env.sh"
binary="${PICO_BIN_DIR:-$root/target/pico-pc/bin}/mocap-service"
if [[ ! -x "$binary" ]]; then echo 'Build the native PC tools with scripts/pico/build-pc.sh first.' >&2; exit 2; fi
if (($# == 0)); then set -- --seconds 3; fi
exec env -u ALL_PROXY -u all_proxy -u HTTP_PROXY -u http_proxy -u HTTPS_PROXY -u https_proxy -u grpc_proxy \
    timeout --signal=TERM --kill-after=2s 75s "$binary" diagnose --native --sdk "$PICO_SDK_LIBRARY" "$@"
