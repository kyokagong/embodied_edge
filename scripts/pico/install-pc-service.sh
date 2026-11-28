#!/usr/bin/env bash
# Local-only installation: no dpkg -i, package hooks, systemd, or global libraries.
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
expected_package=bce661f0be0b8a246ceecb2e5f1675a81c26b834648dc7fdf23f8c0bfe2a5d19
expected_sdk=2348e1b0bf7f05cd13d95d628f04237b6b9fc50c6008b82f9bf4b046fc9373e6
package=XRoboToolkit_PC_Service_1.0.0_ubuntu_24.04_amd64.deb
url="https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/download/v1.0.0/$package"
if [[ $(uname -m) != x86_64 ]] || ! [[ -r /etc/os-release ]]; then
  echo 'This pinned package requires Ubuntu 24.04 x86_64.' >&2; exit 2
fi
if ! (source /etc/os-release; [[ $ID == ubuntu && $VERSION_ID == 24.04 ]]); then
  echo 'This pinned package requires Ubuntu 24.04 x86_64.' >&2; exit 2
fi
mkdir -p "$PICO_INSTALL_ROOT/downloads" "$PICO_INSTALL_ROOT/evidence"
archive="$PICO_INSTALL_ROOT/downloads/$package"
if [[ ! -f $archive ]]; then
  curl --fail --location --retry 3 --continue-at - "$url" --output "$archive.partial"
  echo "$expected_package  $archive.partial" | sha256sum --check
  mv -- "$archive.partial" "$archive"
fi
echo "$expected_package  $archive" | sha256sum --check
release_root="$PICO_INSTALL_ROOT/releases/v1.0.0-ubuntu24.04-amd64"
mkdir -p "$release_root"
if [[ -f $release_root/.installed-package-sha256 ]]; then
  [[ $(cat "$release_root/.installed-package-sha256") == "$expected_package" ]] || { echo 'Installed package marker differs.' >&2; exit 3; }
else
  dpkg-deb --extract "$archive" "$release_root"
fi
echo "$expected_sdk  $PICO_SDK_LIBRARY" | sha256sum --check
cmp -- "$PICO_SDK_INCLUDE/PXREARobotSDK.h" "$PICO_REPOSITORY_ROOT/vendor/xrobotoolkit-pc-service/PXREARobotSDK.h"
printf '%s\n' "$expected_package" > "$release_root/.installed-package-sha256"
if [[ -e $PICO_INSTALL_ROOT/current && ! -L $PICO_INSTALL_ROOT/current ]]; then
  echo 'Install root/current exists and is not a symlink; refusing to replace it.' >&2; exit 3
fi
ln -sfn -- releases/v1.0.0-ubuntu24.04-amd64 "$PICO_INSTALL_ROOT/current"
printf 'Installed PC Service: %s\nNative SDK: %s\n' "$PICO_SERVICE_DIR/RoboticsServiceProcess" "$PICO_SDK_LIBRARY"
