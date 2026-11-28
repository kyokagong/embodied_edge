#!/usr/bin/env bash
# Runs in the foreground. Ctrl-C/TERM affects only this new process.
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
if [[ ! -x $PICO_SERVICE_DIR/RoboticsServiceProcess ]]; then
  echo 'Run scripts/pico/install-pc-service.sh first.' >&2; exit 2
fi
if pgrep -f '/RoboticsServiceProcess([[:space:]]|$)' >/dev/null 2>&1; then
  echo 'An existing RoboticsServiceProcess was found; refusing a duplicate.' >&2; exit 3
fi
for port in 60061 63901; do
  if ss -H -lnt "sport = :$port" | read -r _; then
    echo "TCP $port is occupied; refusing to change or stop the owner." >&2; exit 3
  fi
done
# Qt uses inherited SOCKS proxies for QTcpServer and fails before bind().
# Local discovery and SDK traffic must go directly to the LAN/loopback.
unset ALL_PROXY all_proxy HTTP_PROXY http_proxy HTTPS_PROXY https_proxy grpc_proxy
export XDG_DATA_HOME="$PICO_INSTALL_ROOT/state/data"
export XDG_CONFIG_HOME="$PICO_INSTALL_ROOT/state/config"
export XDG_CACHE_HOME="$PICO_INSTALL_ROOT/state/cache"
mkdir -p "$XDG_DATA_HOME" "$XDG_CONFIG_HOME" "$XDG_CACHE_HOME"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}"
cd -- "$PICO_SERVICE_DIR"
exec "$PICO_SERVICE_DIR/RoboticsServiceProcess" "$@"
