// 检测后处理：解析模型输出的装甲板类别、颜色、置信度与四个角点并绘制结果。
#include "detection.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {
int clipped(float v,int max_value) {
    return std::clamp(int(std::lround(v)),0,max_value-1);
}
const char* names[12] = {
    "Small Sentry", "Small Two", "Small Three", "Small Four", "Small Five", "Small Outpost",
    "Large Sentry", "Large One", "Large Three", "Large Four", "Large Five", "Large Base"
};
const char* colors[4]={"Blue","Red","Gray","Purple"};
const cv::Scalar box_colors[4]={cv::Scalar(255,110,0),cv::Scalar(0,50,255),
                                 cv::Scalar(170,170,170),cv::Scalar(220,50,180)};
const cv::Scalar corner_colors[4]={cv::Scalar(0,255,255),cv::Scalar(40,255,40),
                                    cv::Scalar(255,80,80),cv::Scalar(255,70,220)};
}
std::vector<Detection> decodeDetections(const std::vector<float>& pred,
                                        const Letterbox& lb,const cv::Size& size,
                                        float threshold,float& max_score) {
    if (pred.size()!=30u*18u) throw std::runtime_error("Expected [1,30,18] model output");
    std::vector<Detection> result;
    result.reserve(16);
    max_score=0.f;
    for(int i=0;i<30;++i) {
        const float* d=pred.data()+18*i;
        bool valid=true;
        for(int j=0;j<18;++j) if(!std::isfinite(d[j])) {valid=false;break;}
        if(!valid) continue;
        max_score=std::max(max_score,d[4]);
        if(d[4]<threshold || d[4]<=0.f) continue;
        const int cid=int(std::lround(d[5]));
        if(cid<0 || cid>=12) continue;
        int color=0;
        for(int k=1;k<4;++k) if(d[6+k]>d[6+color])color=k;
        auto X=[&](float x){return clipped((x-lb.left)/lb.scale,size.width);};
        auto Y=[&](float y){return clipped((y-lb.top)/lb.scale,size.height);};
        const int x1=X(d[0]),y1=Y(d[1]),x2=X(d[2]),y2=Y(d[3]);
        if(x2<=x1 || y2<=y1)continue;
        Detection item;
        item.box=cv::Rect(x1,y1,x2-x1,y2-y1);
        item.class_id=cid;item.color=color;item.confidence=d[4];
        for(int k=0;k<4;++k) item.corners[k]=cv::Point2f(
            std::clamp((d[10+2*k]-lb.left)/lb.scale,0.f,float(size.width-1)),
            std::clamp((d[11+2*k]-lb.top)/lb.scale,0.f,float(size.height-1)));
        result.push_back(item);
    }
    return result;
}
void drawDetections(cv::Mat& frame,const std::vector<Detection>& dets,
                    double fps,double cam_ms,double pre_ms,double gpu_ms,
                    double run_ms,double post_ms,float max_score,float conf) {
    for(const auto& d:dets) {
        cv::rectangle(frame,d.box,box_colors[d.color],2,cv::LINE_AA);
        // OpenCV accepts the four corners directly; no dynamic std::vector allocation.
        std::array<cv::Point,4> poly_points;
        for(int k=0;k<4;++k)poly_points[k]=d.corners[k];
        const cv::Point* poly[]={poly_points.data()};
        int lens[]={4};
        cv::polylines(frame,poly,lens,1,true,box_colors[d.color],2,cv::LINE_AA);
        for(int k=0;k<4;++k) {
            cv::circle(frame,cv::Point(d.corners[k]),5,corner_colors[k],-1,cv::LINE_AA);
            cv::putText(frame,std::to_string(k+1),cv::Point(d.corners[k])+cv::Point(7,-5),
                        cv::FONT_HERSHEY_SIMPLEX,0.55,corner_colors[k],2,cv::LINE_AA);
        }
        std::ostringstream label;
        label << names[d.class_id] << ' ' << colors[d.color] << ' '
              << std::fixed << std::setprecision(2) << d.confidence;
        auto pos=d.box.tl()+cv::Point(0,-7);
        if(pos.y<23)pos.y=d.box.y+23;
        cv::putText(frame,label.str(),pos,cv::FONT_HERSHEY_SIMPLEX,0.55,
                    cv::Scalar(255,255,255),2,cv::LINE_AA);
    }
    if(frame.empty())return;
    // Only operate on header ROI instead of copying/compositing the entire image.
    cv::Mat banner=frame(cv::Rect(0,0,std::min(frame.cols,960),std::min(frame.rows,118)));
    banner.convertTo(banner,-1,0.38);
    std::ostringstream a,b,c;
    a << "HEBUST YOLO26 CoordAtt | Armor: " << dets.size()
      << " | max score: " << std::fixed << std::setprecision(3) << max_score;
    b << std::fixed << std::setprecision(1) << "FULL FPS: " << fps
      << " | TensorRT GPU: " << gpu_ms << "ms | run: " << run_ms << "ms";
    c << "Cam: " << cam_ms << " ms | CPU Pre: " << pre_ms
      << " ms | Post: " << post_ms << " ms | conf: " << conf;
    const std::array<std::string,3> lines={a.str(),b.str(),c.str()};
    for(int i=0;i<3;++i)
        cv::putText(frame,lines[i],cv::Point(14,30+35*i),cv::FONT_HERSHEY_SIMPLEX,
                    0.66,cv::Scalar(80,255,130),2,cv::LINE_AA);
}
