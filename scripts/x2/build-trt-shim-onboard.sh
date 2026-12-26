#!/usr/bin/env bash
# Compile the tiny TensorRT 10.x C-ABI shim (libx2_trt_stereo.so) natively on Lingxi X2 (Jetson Orin NX).
set -euo pipefail

SRC="${1:-crates/policy-runner/csrc/trt_stereo_shim.cpp}"
OUT="${2:-/home/agi/embodied_edge/models/stereo/libx2_trt_stereo.so}"

mkdir -p "$(dirname "$OUT")"
g++ -O3 -std=c++17 -fPIC -shared \
  -I/usr/include/aarch64-linux-gnu \
  -I/usr/local/cuda/include \
  "$SRC" \
  -L/usr/lib/aarch64-linux-gnu \
  -L/usr/local/cuda/lib64 \
  -Wl,-rpath,/usr/local/cuda/lib64 \
  -lnvinfer -lcudart \
  -o "$OUT"

ls -lh "$OUT"
