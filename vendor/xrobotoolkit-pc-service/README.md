# XRoboToolkit PC Service native ABI

Pinned upstream header, Apache-2.0 license and third-party notices for the Rust C ABI integration. See `provenance.json` for exact package, library and header hashes. The official Ubuntu 24.04 amd64 v1.0.0 release SDK binary has the same Git blob as upstream commit `85bac4dbc1fd5cef42c74a160d9c30aa3491f122`.

Install with `scripts/pico/install-pc-service.sh`. Binaries stay under the globally ignored `toolchains/pico/`; they are not vendored into Git. Source `scripts/pico/env.sh` to obtain `PICO_SDK_LIBRARY` and link/include paths. The header expects `<stdint.h>` / `<cstdint>` to be included first.

`PXREADeviceStateJson` callback data is a `PXREADevStateJson*`, not a JSON `char*`. Copy its two bounded arrays before returning. Callback events and ownership details are documented in `docs/teleoperation/2026-11-10-pico-pc-sdk-installation.md`.

Only `PXREAInit` and `PXREADeinit` are used by the diagnostic probe. Device control and byte-send exports are not called. The first real device/Body packet still requires the headset application and trackers to be active.
