#!/usr/bin/env bash
set -u
printf '=== platform ===\n'
uname -a
printf '\n=== CUDA ===\n'
nvcc --version 2>/dev/null || true
printf '\n=== TensorRT ===\n'
dpkg -l 2>/dev/null | grep -E 'nvinfer|tensorrt' || true
ls -l /usr/include/aarch64-linux-gnu/NvInfer.h /usr/lib/aarch64-linux-gnu/libnvinfer.so* 2>/dev/null || true
printf '\n=== MVS ===\n'
ls -l /opt/MVS/lib/aarch64/libMvCameraControl.so* 2>/dev/null || true
printf '\n=== engine ===\n'
ls -lh assets/praysky_coord_noe2e_0331_640x640_fp16.engine 2>/dev/null || true
printf '\n=== power ===\n'
nvpmodel -q 2>/dev/null || true
