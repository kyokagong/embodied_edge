#!/usr/bin/env bash
# One local read-only PICO pipeline. Owns only the children it starts.
set -euo pipefail
usage() {
    cat <<'HELP'
Usage: scripts/pico/run-local.sh --device-id ACTUAL_ID [--seconds 3600] [--no-service] [--no-record]
Starts local PC Service, receiver, native Rust capture and read-only preview.
Discover the real device ID with mocap-service diagnose --native first.
Build mocap-service with feature native and control-core --bin mocap-console first.
PICO_BIN_DIR selects prebuilt executables (default: repository target/pico-pc/bin).
PICO_RUN_DIR selects private logs/token/recordings (default: artifacts/pico).
No robot connection or motion commands are sent. Ctrl-C stops only this run's children.
HELP
}
device_id=''; duration=3600; service=true; recording=true
while (($#)); do
    case "$1" in
        --device-id) device_id="${2:?Actual SDK device ID required}"; shift 2 ;;
        --seconds) duration="${2:?Duration required}"; shift 2 ;;
        --no-service) service=false; shift ;;
        --no-record) recording=false; shift ;;
        --help|-h) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
if [[ -z "$device_id" || ${#device_id} -gt 31 || ! "$duration" =~ ^[0-9]+$ || ${#duration} -gt 5 ]]; then
    usage >&2; exit 2
fi
if ((10#$duration < 1 || 10#$duration > 3600)); then
    echo 'Duration must be between 1 and 3600 seconds.' >&2; exit 2
fi
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$root/scripts/pico/env.sh"
bin_dir="${PICO_BIN_DIR:-$root/target/pico-pc/bin}"
for binary in mocap-service mocap-console; do
    if [[ ! -x "$bin_dir/$binary" ]]; then
        echo "Missing $bin_dir/$binary; build the PC tools first." >&2; exit 2
    fi
done
for port in 8770 8771; do
    if ss -H -lnt "sport = :$port" | read -r _; then
        echo "TCP $port is occupied; refusing to change or stop the owner." >&2; exit 3
    fi
done
umask 077
run_dir="${PICO_RUN_DIR:-$root/artifacts/pico}"
mkdir -p "$run_dir"
exec 9>"$run_dir/local-run.lock"
if ! flock -n 9; then echo 'Another local PICO pipeline owns this run directory.' >&2; exit 3; fi
token="$run_dir/source-token"
if [[ ! -e "$token" ]]; then
    (set -o noclobber; head -c 32 /dev/urandom | od -An -tx1 | tr -d ' \n' > "$token")
fi
chmod 600 "$token"
session_dir="$run_dir/session-$(date -u +%Y%m%dT%H%M%SZ)-$$"
mkdir "$session_dir"
children=()
receiver_pid=''
stop_file="$session_dir/stop-receiver"
cleanup() {
    trap - EXIT INT TERM
    # Let the recorder finish its manifest before any forced termination.
    : > "$stop_file"
    for pid in "${children[@]}"; do
        if [[ "$pid" != "$receiver_pid" ]]; then kill -TERM "$pid" 2>/dev/null || true; fi
    done
    # Bound cleanup even if a vendor library stalls at process shutdown.
    for _ in {1..20}; do
        alive=false
        for pid in "${children[@]}"; do if kill -0 "$pid" 2>/dev/null; then alive=true; fi; done
        if ! "$alive"; then break; fi
        sleep .1
    done
    for pid in "${children[@]}"; do kill -KILL "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
wait_port() {
    local port="$1" pid="$2"
    for _ in {1..50}; do
        if ! kill -0 "$pid" 2>/dev/null; then echo 'A child failed; inspect the private session logs.' >&2; return 1; fi
        if ss -H -lnt "sport = :$port" | read -r _; then return 0; fi
        sleep .1
    done
    echo "Timed out waiting for local TCP $port." >&2; return 1
}
if "$service"; then
    "$root/scripts/pico/run-pc-service.sh" >"$session_dir/pc-service.log" 2>&1 &
    children+=("$!")
    wait_port 60061 "$!"
fi
record_args=()
if "$recording"; then record_args=(--record-dir "$session_dir/recording"); fi
"$bin_dir/mocap-service" receive --listen 127.0.0.1:8770 --token-file "$token" \
    --source-id pico --device-id "$device_id" --seconds "$((10#$duration + 3))" --stop-file "$stop_file" "${record_args[@]}" \
    >"$session_dir/receiver.log" 2>&1 &
children+=("$!")
receiver_pid="$!"
wait_port 8770 "$!"
"$bin_dir/mocap-console" --listen 127.0.0.1:8771 --receiver 127.0.0.1:8770 >"$session_dir/console.log" 2>&1 &
children+=("$!")
wait_port 8771 "$!"
printf 'Read-only preview: http://127.0.0.1:8771/mocap\nSession records: %s\n' "$session_dir"
# Only the SDK child bypasses inherited proxy variables; the shell is unchanged.
env -u ALL_PROXY -u all_proxy -u HTTP_PROXY -u http_proxy -u HTTPS_PROXY -u https_proxy -u grpc_proxy \
    "$bin_dir/mocap-service" capture --endpoint ws://127.0.0.1:8770/v1/mocap/native \
    --token-file "$token" --source-id pico --device-id "$device_id" --sdk "$PICO_SDK_LIBRARY" --seconds "$duration" \
    >"$session_dir/capture.log" 2>&1 &
children+=("$!")
capture_pid="$!"
wait "$capture_pid"
: > "$stop_file"
wait "$receiver_pid"
