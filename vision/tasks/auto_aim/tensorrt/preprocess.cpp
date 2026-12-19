// CPU预处理参照路径：执行Letterbox缩放、颜色通道和模型输入格式转换。
#include "preprocess.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <stdexcept>

Letterbox letterboxFor(const cv::Size& size) {
    if (size.width <= 0 || size.height <= 0) throw std::runtime_error("Invalid frame size");
    constexpr int S = 640;
    const float r = std::min(float(S) / size.width, float(S) / size.height);
    const int nw = std::max(1, std::min(S, int(size.width * r)));
    const int nh = std::max(1, std::min(S, int(size.height * r)));
    return {r, (S-nw)/2, (S-nh)/2, nw, nh};
}
CpuPreprocessor::CpuPreprocessor(): canvas_(S,S,CV_8UC3),fp16_(ELEMENTS),fp32_(ELEMENTS) {
    for (int i = 0; i < 256; ++i) {
        const float v = float(i) * (1.f / 255.f);
        lut16_[i] = __float2half(v);
        lut32_[i] = v;
    }
}
Letterbox CpuPreprocessor::run(const cv::Mat& bgr, nvinfer1::DataType type, bool model_bgr) {
    const auto lb = letterboxFor(bgr.size());
    canvas_.setTo(cv::Scalar(114,114,114));
    cv::resize(bgr, canvas_(cv::Rect(lb.left,lb.top,lb.new_width,lb.new_height)),
               cv::Size(lb.new_width,lb.new_height),0,0,cv::INTER_LINEAR);
    const int first = model_bgr ? 0 : 2, last = model_bgr ? 2 : 0;
    constexpr size_t P = size_t(S)*S;
    if (type == nvinfer1::DataType::kHALF) {
        for (int y=0;y<S;++y) {
            const auto* row = canvas_.ptr<cv::Vec3b>(y);
            for (int x=0;x<S;++x) {
                const auto& v = row[x]; const size_t i = size_t(y)*S+x;
                fp16_[i]=lut16_[v[first]]; fp16_[i+P]=lut16_[v[1]]; fp16_[i+2*P]=lut16_[v[last]];
            }
        }
    } else if (type == nvinfer1::DataType::kFLOAT) {
        for (int y=0;y<S;++y) {
            const auto* row = canvas_.ptr<cv::Vec3b>(y);
            for (int x=0;x<S;++x) {
                const auto& v = row[x]; const size_t i = size_t(y)*S+x;
                fp32_[i]=lut32_[v[first]]; fp32_[i+P]=lut32_[v[1]]; fp32_[i+2*P]=lut32_[v[last]];
            }
        }
    } else throw std::runtime_error("Unsupported engine input dtype");
    return lb;
}
const void* CpuPreprocessor::data(nvinfer1::DataType type) const {
    return type == nvinfer1::DataType::kHALF
        ? static_cast<const void*>(fp16_.data()) : static_cast<const void*>(fp32_.data());
}
