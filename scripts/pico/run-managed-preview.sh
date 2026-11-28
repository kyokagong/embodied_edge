#!/usr/bin/env bash
# One native SDK watcher; a stop marker lets the Rust writer finish the recording.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
# The installed active release also updates existing managed launchers.
if [[ -f "$root/.local/q1-sdk/pc-release.current.json" ]]; then
  PICO_BIN_DIR="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["bin_dir"])' "$root/.local/q1-sdk/pc-release.current.json")"
  export PICO_BIN_DIR
fi
: "${PICO_BIN_DIR:?PICO_BIN_DIR must name a sealed PC release}"
python3 "$root/scripts/pico/pc_release.py" verify --bin-dir "$PICO_BIN_DIR"
runtime_dir="${PICO_RUNTIME_DIR:-/run/embodied-edge-pico}"
record_root="${PICO_RECORD_ROOT:-$root/artifacts/pico/native-recordings}"
if [[ -L "$runtime_dir" || ! -d "$runtime_dir" || $(stat -c %u "$runtime_dir") != "$EUID" ]]; then
  echo 'PICO_RUNTIME_DIR must be an existing owned directory without symlink.' >&2; exit 2
fi
stop_file="$runtime_dir/preview.stop"
if [[ -e "$stop_file" || -L "$stop_file" ]]; then
  if [[ -L "$stop_file" || ! -f "$stop_file" || $(stat -c %u "$stop_file") != "$EUID" ]]; then
    echo 'Refusing an unrelated preview stop marker.' >&2; exit 2
  fi
  rm -- "$stop_file"
fi
mkdir -p -- "$record_root"
request_stop(){ : > "$stop_file"; }
trap request_stop INT TERM
preview_args=()
if [[ ${PICO_H1_RECEIVE_TIME:-0} == 1 ]]; then
  preview_args+=(--h1-receive-time)
fi
if [[ -n ${PICO_H1_CALIBRATION:-} ]]; then
  preview_args+=(--h1-calibration "$PICO_H1_CALIBRATION")
fi
while [[ ! -e "$stop_file" ]]; do
  "$root/scripts/pico/run-four-point-preview.sh" --listen 127.0.0.1:8773 \
    --seconds 3600 --auto-reconnect --record-root "$record_root" --stop-file "$stop_file" "${preview_args[@]}" &
  capture_pid=$!
  while true; do
    if wait "$capture_pid"; then result=0; else result=$?; fi
    if ! kill -0 "$capture_pid" 2>/dev/null; then break; fi
  done
  if [[ -e "$stop_file" ]]; then exit "$result"; fi
  case "$result" in
    76|74) python3 "$root/scripts/pico/reconnect-pc-service.py" ;;
    0|75) ;; # A normal bounded capture interval also renews the subscription.
    *) exit "$result" ;;
  esac
  sleep 2
done
