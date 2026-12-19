// CUDA预处理接口：声明Bayer/BGR图像到模型输入的转换函数。
#pragma once
#include <cuda_runtime_api.h>
#include <cstdint>

// Fused bilinear resize + centered letterbox (114) + RGB CHW normalization.
void launch_letterbox_bgr(const uint8_t* src, int width, int height, int pitch,
                          int new_width, int new_height, int left, int top,
                          bool model_bgr, bool half_output, void* dst, cudaStream_t stream);

// EXPERIMENTAL: Bayer8 demosaic + bilinear resize + letterbox in a single pass.
// bayer_pattern = 0:RGGB, 1:BGGR, 2:GBRG, 3:GRBG.
// Standard bilinear demosaic is not pixel-identical to OpenCV's conversion.
void launch_letterbox_bayer(const uint8_t* src, int width, int height, int pitch,
                            int new_width, int new_height, int left, int top,
                            int bayer_pattern, bool model_bgr, bool half_output,
                            void* dst, cudaStream_t stream, bool allow_2x = false);
