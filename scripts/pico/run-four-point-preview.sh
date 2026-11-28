#!/usr/bin/env bash
# One local SDK subscription serves geometry and optional receiver-timed H1 input.
set -euo pipefail
if [[ ${1:-} == --help || ${1:-} == -h ]]; then
  echo 'Usage: scripts/pico/run-four-point-preview.sh [--seconds 1..3600] [--record-root DIR] [--sample-file NEW_JSONL] [--stop-file NEW_STOP_MARKER] [--h1-receive-time [--h1-calibration FILE]]'
  echo 'Serves real SDK geometry and optional H1 input at 127.0.0.1:8773. Motor authority is checked by the robot.'
  exit 0
fi
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$root/scripts/pico/env.sh"
binary="${PICO_BIN_DIR:-$root/target/debug}/mocap-service"
if [[ ! -x "$binary" ]]; then echo 'Build mocap-service with --features native first.' >&2; exit 2; fi
unset ALL_PROXY all_proxy HTTP_PROXY http_proxy HTTPS_PROXY https_proxy grpc_proxy
exec flock --nonblock /tmp/embodied-edge-pico-sdk-feedback.lock \
  "$binary" preview-native --sdk "$PICO_SDK_LIBRARY" "$@"
