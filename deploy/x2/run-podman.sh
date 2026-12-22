#!/usr/bin/env bash
# Container-compatible launcher for AimDK v1.2.0+ (Podman/Docker) on Jetson Orin NX.
# Preserves FastDDS SHM + 10.0.1.41 (develop0) access with --network=host --ipc=host.
set -euo pipefail

ACTION="${1:-start}"
IMAGE="${X2_CONTAINER_IMAGE:-ubuntu:22.04}"
RUNTIME="${X2_CONTAINER_RUNTIME:-podman}"
ACTIVE="/home/agi/embodied_edge/config/x2-active.json"
RELEASE="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["release"])' "$ACTIVE")"

exec "$RUNTIME" run --rm --network=host --ipc=host \
    -v /home/agi/embodied_edge:/home/agi/embodied_edge:rw \
    -v /opt/ros:/opt/ros:ro \
    -v /agibot/data/home/agi/.aima/env/ros_dds_configuration.xml:/agibot/data/home/agi/.aima/env/ros_dds_configuration.xml:ro \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/agibot/data/home/agi/.aima/env/ros_dds_configuration.xml \
    -e ROS_LOCALHOST_ONLY=0 \
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    "$IMAGE" \
    python3 "$RELEASE/tools/manage.py" --active "$ACTIVE" "$ACTION"
