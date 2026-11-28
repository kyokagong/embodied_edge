#!/usr/bin/env bash
# PC preparation page only; no SDK subscription, robot connection or motor commands.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
if [[ ${1:-} == --help ]]; then
    echo 'Usage: scripts/pico/run-setup.sh [mocap-console options]'
    echo 'Serves /pico/setup at 127.0.0.1:8771; does not start PC Service or capture.'
    exit 0
fi
bin_dir="${PICO_BIN_DIR:-$root/target/pico-pc/bin}"
if [[ ! -x "$bin_dir/mocap-console" ]]; then
    echo 'Build the current mocap-console first (scripts/pico/build-pc.sh).' >&2
    exit 2
fi
exec "$bin_dir/mocap-console" "$@"
