#!/usr/bin/env bash
# Initializes only the native callback SDK for 1..300 seconds; bounded outer exit.
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
seconds="${1:-10}"
if ! [[ $seconds =~ ^[0-9]{1,3}$ ]]; then
  echo 'Probe duration must be an integer from 1 to 300 seconds.' >&2; exit 2
fi
seconds=$((10#$seconds))
if ((seconds < 1 || seconds > 300)); then
  echo 'Probe duration must be an integer from 1 to 300 seconds.' >&2; exit 2
fi
output="${2:-$PICO_INSTALL_ROOT/evidence/native-probe-$(date -u +%Y%m%dT%H%M%SZ)}"
mkdir -p "$PICO_INSTALL_ROOT/bin" "$output"
output="$(cd -- "$output" && pwd)"
g++ -std=c++17 -O2 -pthread -I"$PICO_REPOSITORY_ROOT/vendor/xrobotoolkit-pc-service" \
  "$PICO_REPOSITORY_ROOT/scripts/pico/native-probe.cpp" -ldl -o "$PICO_INSTALL_ROOT/bin/native-probe"
# The SDK reads PXREASetting.ini from CWD; isolate this diagnostic from user configs.
cd -- "$output"
printf '[Client]\nconnectAddr=127.0.0.1\nconnectPort=60061\n' > PXREASetting.ini
env -u ALL_PROXY -u all_proxy -u HTTP_PROXY -u http_proxy -u HTTPS_PROXY -u https_proxy -u grpc_proxy \
  timeout --signal=TERM --kill-after=2s "$((seconds + 8))s" "$PICO_INSTALL_ROOT/bin/native-probe" "$PICO_SDK_LIBRARY" "$seconds" "$output"
