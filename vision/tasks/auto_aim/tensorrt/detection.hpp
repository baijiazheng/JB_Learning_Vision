// 检测结果接口：声明装甲板边框、角点与模型输出解析函数。
#pragma once
#include "preprocess.hpp"
#include <array>
#include <opencv2/core.hpp>
#include <vector>

struct Detection {
    cv::Rect box;
    std::array<cv::Point2f,4> corners;
    int class_id=0, color=0;
    float confidence=0;
};
std::vector<Detection> decodeDetections(const std::vector<float>& prediction,
                                         const Letterbox& lb,const cv::Size& original,
                                         float threshold,float& max_score);
void drawDetections(cv::Mat& frame,const std::vector<Detection>& detections,
                    double fps,double cam_ms,double pre_ms,double gpu_ms,
                    double run_ms,double post_ms,float max_score,float confidence);
