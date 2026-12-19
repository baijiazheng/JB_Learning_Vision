#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
rm -rf build
cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CUDA_ARCHITECTURES=87 \
  -DSP_ENABLE_LEGACY_OPENVINO=OFF \
  -DSP_ENABLE_AUTO_BUFF=OFF \
  -DSP_ENABLE_OMNIPERCEPTION=OFF
cmake --build build -j"$(nproc)"
echo "Build complete: $ROOT/build"
