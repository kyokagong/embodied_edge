#!/usr/bin/env bash
# Source this file to select the fixed local PC Service and native C ABI SDK.
PICO_REPOSITORY_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
export PICO_INSTALL_ROOT="${PICO_INSTALL_ROOT:-$PICO_REPOSITORY_ROOT/toolchains/pico}"
export PICO_SERVICE_DIR="$PICO_INSTALL_ROOT/releases/v1.0.0-ubuntu24.04-amd64/opt/apps/roboticsservice"
export PICO_SDK_LIBRARY="$PICO_SERVICE_DIR/SDK/x64/libPXREARobotSDK.so"
export PICO_SDK_INCLUDE="$PICO_SERVICE_DIR/SDK/include"
export PICO_SDK_LIB_DIR="$PICO_SERVICE_DIR/SDK/x64"
export LD_LIBRARY_PATH="$PICO_SERVICE_DIR:$PICO_SERVICE_DIR/lib:$PICO_SDK_LIB_DIR${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export QT_PLUGIN_PATH="$PICO_SERVICE_DIR/plugins${QT_PLUGIN_PATH:+:$QT_PLUGIN_PATH}"
export QML2_IMPORT_PATH="$PICO_SERVICE_DIR/qml${QML2_IMPORT_PATH:+:$QML2_IMPORT_PATH}"
