// CUDA工具头文件：统一CUDA运行时错误检查。
#pragma once
#include <cuda_runtime_api.h>
#include <stdexcept>
#include <string>

#define CUDA_CHECK(expr) do { \
  const cudaError_t _e = (expr); \
  if (_e != cudaSuccess) throw std::runtime_error(std::string(#expr) + ": " + cudaGetErrorString(_e)); \
} while (0)
