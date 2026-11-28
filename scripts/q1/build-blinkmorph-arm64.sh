#!/usr/bin/env bash
# Compatibility command only; builds generic services, never a model-specific process.
set -euo pipefail
q1_script="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$q1_script/build-onboard-arm64.sh" "$@"
