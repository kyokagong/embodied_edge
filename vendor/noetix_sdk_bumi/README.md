# Bumi SDK provenance

Official source: https://github.com/Noetix-Robotics/noetix_sdk_bumi

Reviewed commit: `95b264598ed671a76f7959a69c21b1b99f40c0b2`, SDK 3.1.0.
Official manual: https://web.noetixrobotics.com/docs/

The onboard SDK static library SHA256 is
`3377f681636ee16db9bf45a1a65815580ea442c4befa084307b7897d2304133d`,
identical to `lib/aarch64/libnoetix_sdk.a` at the reviewed official commit.
The deployment copies the board's existing Python 3.10 highcontrol binding and
DDS 0.11 libraries into its sealed release. Their exact hashes are recorded in
`SHA256SUMS`; these are compiled SDK artifacts, not our Rust driver.

`robot-runtime/src/adapters/bumi` owns the Python callback bridge and the send
barrier. The barrier is project code, not a vendor SDK capability. It suppresses
SDK initialization's mode selection and exits before any motor/control or DDS
application write. Positive interception of exactly one mode request is required
before accepting telemetry. This adapter currently supports feedback and shadow
inference only. Low-level execution, stop/watchdog behavior and physical motion
have not been accepted.

Model `bumi-natural-21750` is an existing user model on the board. It is not
represented as an official Noetix policy or as validated for physical use.
