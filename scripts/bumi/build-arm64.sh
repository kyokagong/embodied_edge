#!/usr/bin/env bash
# Run inside the existing development container. Does not contact any robot.
set -euo pipefail
bumi_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$bumi_root/scripts/cargo-paths.sh"
bumi_target="$(workspace_target_directory "$bumi_root")"
export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc
cd "$bumi_root"
cargo build --offline --locked --release --target aarch64-unknown-linux-gnu \
    -p robot-runtime -p policy-runner -p control-core \
    --features robot-runtime/execution-v3,policy-runner/supermimic \
    --bin bumi-sdk-server --bin policy-runner --bin control-core
bumi_output="$bumi_root/artifacts/bumi/services/arm64"
mkdir -p "$bumi_output"
bumi_stage="$(mktemp -d "$bumi_output/.incoming.XXXXXX")"
trap 'rm -rf -- "$bumi_stage"' EXIT
mkdir -p "$bumi_stage/bin" "$bumi_stage/lib" "$bumi_stage/tools" "$bumi_stage/notices" "$bumi_stage/config" "$bumi_stage/model" "$bumi_stage/motions"
cp "$bumi_target/aarch64-unknown-linux-gnu/release/"{bumi-sdk-server,policy-runner,control-core} "$bumi_stage/bin/"
cp artifacts/bumi/ort-cuda-arm64/lib/*.so* "$bumi_stage/lib/"
cp artifacts/bumi/ort-cuda-arm64/provenance.json "$bumi_stage/notices/ort-provenance.json"
cp Cargo.lock "$bumi_stage/notices/"
cp vendor/noetix_sdk_bumi/{LICENSE,README.md} "$bumi_stage/notices/"
cp crates/robot-runtime/src/adapters/bumi/feedback_bridge.py "$bumi_stage/tools/"
cp deploy/bumi/{install,processes,materialize}.py "$bumi_stage/tools/"
cp scripts/bumi/onboard-services.sh "$bumi_stage/tools/"
cp scripts/bumi/verify-onboard.py "$bumi_stage/tools/"
cp config/runtime/bumi-dds.example.xml "$bumi_stage/config/dds.xml"
bumi_model_dir="${BUMI_MODEL_DIR:-artifacts/bumi/models/bumi-v9-26000-deploy-20261214}"
cp "$bumi_model_dir/model/motion.onnx" "$bumi_model_dir/model/metadata.json" "$bumi_stage/model/"
cp "$bumi_model_dir/motions/catalog.json" "$bumi_model_dir/motions/recovery_windows.json" "$bumi_model_dir/motions/"*.npz "$bumi_stage/motions/"
if [[ -f "$bumi_model_dir/motions/walk_windows.json" ]]; then
    cp "$bumi_model_dir/motions/walk_windows.json" "$bumi_stage/motions/"
fi
cp "$bumi_model_dir/manifest.json" "$bumi_stage/notices/model-manifest.json"
python3 - "$bumi_stage" "$bumi_output" <<'PY'
import hashlib, sys, shutil
from pathlib import Path
stage, output = map(Path, sys.argv[1:])
manifest=''.join(f'{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(stage)}\n' for p in sorted(stage.rglob('*')) if p.is_file()).encode()
(stage/'SHA256SUMS').write_bytes(manifest)
identity=hashlib.sha256(manifest).hexdigest()
destination=output/identity
if destination.exists():
    if (destination/'SHA256SUMS').read_bytes()!=manifest: raise SystemExit('immutable package mismatch')
    shutil.rmtree(stage)
else: stage.rename(destination)
print(destination)
PY
