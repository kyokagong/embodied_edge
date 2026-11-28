#!/usr/bin/env bash
# One PC lifecycle entry point. Does not prepare, arm, or command the robot.
set -euo pipefail
units=(embodied-edge-pico-service.service embodied-edge-pico-preview.service embodied-edge-q1-tunnel.service embodied-edge-pico-setup.service embodied-edge-policy-console.service)
case "${1:-status}" in
  start) systemctl start "${units[@]}" ;;
  stop)
    systemctl stop embodied-edge-policy-console.service embodied-edge-pico-setup.service
    systemctl stop embodied-edge-pico-preview.service
    systemctl stop embodied-edge-q1-tunnel.service embodied-edge-pico-service.service
    ;;
  restart)
    "$0" stop
    "$0" start
    ;;
  enable) systemctl enable "${units[@]}" ;;
  disable) systemctl disable "${units[@]}" ;;
  status)
    for unit in "${units[@]}"; do
      printf '%s: ' "$unit"
      systemctl show "$unit" --property=ActiveState,SubState,UnitFileState --value | paste -sd ' ' -
    done
    echo 'Setup: http://192.168.54.49:8771/pico/setup'
    echo 'Console: http://192.168.54.49:8772/blinkmorph'
    echo 'Q1 transport: authenticated read-only; starting services grants no motor permission.'
    ;;
  logs) exec journalctl --no-pager -n 100 -u embodied-edge-pico-service -u embodied-edge-pico-preview -u embodied-edge-q1-tunnel -u embodied-edge-pico-setup -u embodied-edge-policy-console ;;
  *) echo 'Usage: scripts/pico/pc-services.sh start|stop|restart|status|enable|disable|logs' >&2; exit 2 ;;
esac
