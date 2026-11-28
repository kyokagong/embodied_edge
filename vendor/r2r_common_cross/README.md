# r2r_common cross-build helper

This is the internal build dependency of [r2r](https://github.com/sequenceplanner/r2r), based on `r2r_common 0.9.7` from crates.io. [CROSS_PATCH.json](CROSS_PATCH.json) records the original source digest and the local patch scope.

The root workspace patches this crate to distinguish host ROS prefixes used by build-time code generators from target ROS prefixes used to link AArch64 artifacts. The patch selects `R2R_HOST_PREFIX_PATH` / `R2R_TARGET_PREFIX_PATH`; it makes no robot runtime changes.

This directory is **not** the Primebot SDK, a device driver, a control transport or a hardware safety implementation. The actual pinned message/service schemas are in [primebot_sdk](../primebot_sdk/README.md). Start ongoing Q1 work from [SDK and low-level integration](../../docs/q1/sdk-and-lowlevel-integration.md); current build scripts live under the repository root `scripts/q1/`.
