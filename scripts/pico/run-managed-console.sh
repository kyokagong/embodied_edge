#!/usr/bin/env bash
# Foreground PC pages; policy always starts disarmed and runtime grants no authority here.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$root/scripts/pico/env.sh"
# The installed active release also updates existing managed launchers.
if [[ -f "$root/.local/q1-sdk/pc-release.current.json" ]]; then
  PICO_BIN_DIR="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["bin_dir"])' "$root/.local/q1-sdk/pc-release.current.json")"
  export PICO_BIN_DIR
fi
bin_dir="${PICO_BIN_DIR:?PICO_BIN_DIR must name a sealed PC release}"
python3 "$root/scripts/pico/pc_release.py" verify --bin-dir "$bin_dir"
listen_ip="${PC_CONSOLE_IP:-192.168.54.49}"
feedback="${Q1_FEEDBACK_FILE:-$root/.local/q1-sdk/feedback.json}"
remote=()
if [[ "$listen_ip" != 127.0.0.1 && "$listen_ip" != ::1 ]]; then remote=(--allow-remote); fi
unset ALL_PROXY all_proxy HTTP_PROXY http_proxy HTTPS_PROXY https_proxy grpc_proxy
cd -- "$root"
case "${1:-}" in
  setup)
    exec "$bin_dir/mocap-console" --listen "$listen_ip:8771" "${remote[@]}" \
      --pico-preview-receiver 127.0.0.1:8773 --q1-feedback-file "$feedback"
    ;;
  policy)
    : "${ORT_DYLIB_PATH:?ORT_DYLIB_PATH must name the installed ONNX Runtime library}"
    exec "$bin_dir/blinkmorph-console" --config "$root/.local/q1-sdk/console.hardware.json" \
      --listen "$listen_ip:8772" "${remote[@]}" --q1-feedback-file "$feedback"
    ;;
  *) echo 'Usage: scripts/pico/run-managed-console.sh setup|policy' >&2; exit 2 ;;
esac
