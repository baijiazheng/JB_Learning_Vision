// 图像帧模块：管理BGR/Bayer相机数据，并在需要显示时解码为BGR。
#include "frames.hpp"
#include <opencv2/imgproc.hpp>

const cv::Mat& CameraFrame::visualizeBgr() {
    if (!bgr.empty()) return bgr;
    if (bayer.empty()) return bgr;
    int code = cv::COLOR_BayerRGGB2BGR;
    switch (pattern) {
        case BayerPattern::RGGB: code = cv::COLOR_BayerRGGB2BGR; break;
        case BayerPattern::BGGR: code = cv::COLOR_BayerBGGR2BGR; break;
        case BayerPattern::GBRG: code = cv::COLOR_BayerGBRG2BGR; break;
        case BayerPattern::GRBG: code = cv::COLOR_BayerGRBG2BGR; break;
        default: return bgr;
    }
    cv::cvtColor(bayer, bgr, code);
    return bgr;
}
