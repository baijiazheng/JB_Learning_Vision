// 预处理数据结构：声明Letterbox与CPU参照预处理接口。
#pragma once
#include <NvInfer.h>
#include <cuda_fp16.h>
#include <opencv2/core.hpp>
#include <array>
#include <vector>

struct Letterbox { float scale = 1.f; int left = 0, top = 0; int new_width = 640, new_height = 640; };
Letterbox letterboxFor(const cv::Size& size);

class CpuPreprocessor {
public:
    static constexpr int S = 640;
    static constexpr size_t ELEMENTS = 3u * S * S;
    CpuPreprocessor();
    Letterbox run(const cv::Mat& bgr, nvinfer1::DataType type, bool model_bgr);
    const void* data(nvinfer1::DataType type) const;
private:
    cv::Mat canvas_;
    std::vector<__half> fp16_;
    std::vector<float> fp32_;
    std::array<__half,256> lut16_{};
    std::array<float,256> lut32_{};
};
