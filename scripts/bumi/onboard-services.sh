#!/usr/bin/env bash
# Bumi onboard service manager wrapper.
# Reads /home/user/embodied_edge/config/onboard-active.json dynamically (never hardcodes a release SHA256).
# Uses ordinary processes managed by processes.py (no systemd, no vendor service changes).
# Starting services never enables motors or executes motion (remains disarmed, published=0).
set -euo pipefail

ACTIVE="${BUMI_ACTIVE_CONFIG:-/home/user/embodied_edge/config/onboard-active.json}"

usage() {
    cat <<'EOF'
Usage: bumi-services.sh <command>

Commands:
  start          Start runtime -> policy -> console and wait for /health readiness
  stop           Stop console -> policy -> runtime
  restart        Stop then start all three services
  status         Show process status and /health summary
  health         Query http://127.0.0.1:8772/health
  logs           Show the latest process log directory and tail recent lines
  start-sdk      Start robot-runtime (bumi-sdk-server) only
  stop-sdk       Stop robot-runtime only
  start-policy   Start policy-runner only
  stop-policy    Stop policy-runner only
  start-console  Start control-core only
  stop-console   Stop control-core only
EOF
}

if [[ $# -lt 1 || "$1" == "-h" || "$1" == "--help" ]]; then
    usage
    exit 0
fi

ACTION="$1"

if [[ "$(id -u)" -eq 0 ]]; then
    echo "ERROR: do not run as root; run as the deployment user (noetix) so sockets/logs keep correct ownership." >&2
    exit 1
fi

if [[ ! -f "$ACTIVE" ]]; then
    echo "ERROR: active config not found: $ACTIVE" >&2
    exit 1
fi

RELEASE="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["release"])' "$ACTIVE")"
PROCESSES="$RELEASE/tools/processes.py"

if [[ ! -f "$PROCESSES" ]]; then
    echo "ERROR: process manager not found: $PROCESSES" >&2
    exit 1
fi

case "$ACTION" in
    start)
        python3 "$PROCESSES" --active "$ACTIVE" start
        echo "--- /health ---"
        curl -sS --max-time 3 http://127.0.0.1:8772/health || true
        echo
        echo "Services ready (disarmed, published=0). Forward console from Mac/PC with:"
        echo "  ssh -p 2222 -N -L 18772:127.0.0.1:8772 noetix@192.168.54.58"
        echo "Then open: http://127.0.0.1:18772/console"
        ;;
    stop)
        python3 "$PROCESSES" --active "$ACTIVE" stop
        ;;
    restart)
        python3 "$PROCESSES" --active "$ACTIVE" stop
        python3 "$PROCESSES" --active "$ACTIVE" start
        echo "--- /health ---"
        curl -sS --max-time 3 http://127.0.0.1:8772/health || true
        echo
        ;;
    status)
        python3 "$PROCESSES" --active "$ACTIVE" status
        echo "--- /health ---"
        curl -sS --max-time 2 http://127.0.0.1:8772/health || echo "(console not reachable)"
        echo
        ;;
    health)
        curl -sS --max-time 3 http://127.0.0.1:8772/health
        echo
        ;;
    logs)
        LOG_ROOT="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["process_log_dir"])' "$ACTIVE")"
        LATEST="$(ls -1dt "$LOG_ROOT"/* 2>/dev/null | head -n 1 || true)"
        if [[ -z "$LATEST" ]]; then
            echo "No process logs found under $LOG_ROOT"
            exit 0
        fi
        echo "Latest log dir: $LATEST"
        for f in runtime.log policy.log console.log; do
            if [[ -f "$LATEST/$f" ]]; then
                echo "=== $f ==="
                tail -n 20 "$LATEST/$f"
            fi
        done
        ;;
    start-sdk|stop-sdk|start-policy|stop-policy|start-console|stop-console)
        python3 "$PROCESSES" --active "$ACTIVE" "$ACTION"
        ;;
    *)
        echo "ERROR: unknown command: $ACTION" >&2
        usage >&2
        exit 2
        ;;
esac
