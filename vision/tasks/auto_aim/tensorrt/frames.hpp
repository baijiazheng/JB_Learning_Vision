// 图像帧定义：同时支持海康原始Bayer与BGR帧。
#pragma once
#include <opencv2/core.hpp>
#include <chrono>

// BayerPattern indices match gpu_letterbox_bayer() argument.
enum class BayerPattern : int { RGGB=0, BGGR=1, GBRG=2, GRBG=3, NONE=4 };

struct CameraFrame {
    std::chrono::steady_clock::time_point captured_at{};
    cv::Mat bgr;      // The established, color-correct BGR path.
    cv::Mat bayer;    // Raw MVS Bayer8; populated only with --gpu-bayer.
    BayerPattern pattern = BayerPattern::NONE;

    bool empty() const { return bgr.empty() && bayer.empty(); }
    int width() const { return !bayer.empty() ? bayer.cols : bgr.cols; }
    int height() const { return !bayer.empty() ? bayer.rows : bgr.rows; }
    cv::Size size() const { return {width(), height()}; }
    // Only invoke when visualization or saving is actually requested.
    const cv::Mat& visualizeBgr();
};
