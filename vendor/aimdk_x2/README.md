# AimDK X2 Interface Freeze (`v1.1.4`)

This directory freezes the exact Phase 1 `aimdk_msgs` ROS 2 `.msg` and `.srv` interface definitions extracted from Lingxi X2 Ultra (`X220026C3Z0041`, firmware `v1.1.4`, `aimdk v0.0.0-g14fe2e8`) so that `embodied_edge` contracts are insulated from on-board `/home/agi/aimdk` firmware updates.

## Contents

- `aimdk_msgs/package.xml`
- `aimdk_msgs/interface/robot/{common,hal,hds,mc,sm,task_engine}/...`: Phase 1 high-level control and full telemetry message/service definitions.
- `provenance.json`: Source version, extraction date, and SHA-256 digest of every frozen file.

## Runtime Note

At deployment time on Jetson Orin NX (`aarch64`), the sealed release package bundles a snapshot of the matching `aimdk_msgs` ROS 2 runtime libraries (`libaimdk_msgs__rosidl_*.so` and Python dist-packages) under `/home/agi/embodied_edge/releases/<sha256>/aimdk_msgs/`, avoiding runtime dependency on `/home/agi/aimdk`.
