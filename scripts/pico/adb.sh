#!/usr/bin/env bash
# Use the project-local Ubuntu Android tools without changing system libraries.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
prefix="$root/toolchains/pico/android-tools/root/usr"
if [[ ! -x "$prefix/bin/adb" ]]; then
  echo 'Project-local adb is not installed under toolchains/pico/android-tools/root.' >&2
  exit 2
fi
export LD_LIBRARY_PATH="$prefix/lib/x86_64-linux-gnu/android${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$prefix/bin/adb" "$@"
