#!/usr/bin/env bash
# Read-only diagnostics. Does not initialize the SDK or start a service.
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
printf 'Host: '; uname -sm
printf 'Service: %s\nSDK: %s\n' "$PICO_SERVICE_DIR/RoboticsServiceProcess" "$PICO_SDK_LIBRARY"
sha256sum "$PICO_SERVICE_DIR/RoboticsServiceProcess" "$PICO_SDK_LIBRARY" "$PICO_SDK_INCLUDE/PXREARobotSDK.h"
ldd "$PICO_SERVICE_DIR/RoboticsServiceProcess"
ldd "$PICO_SDK_LIBRARY"
nm -D --defined-only "$PICO_SDK_LIBRARY" | sed -n '/ T PXREA/p'
ss -lntup
