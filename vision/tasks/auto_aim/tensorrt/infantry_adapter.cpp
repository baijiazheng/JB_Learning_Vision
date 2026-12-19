// 模型适配层：将PraySky装甲板结果映射为原SP步兵PnP与跟踪模块的数据结构。
#include "infantry_adapter.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace {
// Original SP supports sentry, 1, 2, 3, 4, 5, outpost and base.
// All 12 IDs of this specific PraySky engine are mapped explicitly.
auto_aim::ArmorName modelName(int id) {
  switch (id) {
    case 0: case 6: return auto_aim::sentry;
    case 1: return auto_aim::two;
    case 2: case 8: return auto_aim::three;
    case 3: case 9: return auto_aim::four;
    case 4: case 10: return auto_aim::five;
    case 5: return auto_aim::outpost;
    case 7: return auto_aim::one;
    case 11: return auto_aim::base;
    default: return auto_aim::not_armor;
  }
}
auto_aim::ArmorType modelType(int id) {
  return id >= 6 ? auto_aim::big : auto_aim::small;
}
auto_aim::Color modelColor(int c) {
  switch(c) {
    case 0: return auto_aim::blue;
    case 1: return auto_aim::red;
    case 2: return auto_aim::extinguish; // model Gray
    case 3: return auto_aim::purple;
    default: throw std::runtime_error("Unsupported model color");
  }
}
// This team's keypoints must match the TL -> TR -> BR -> BL order of Solver::solve.
std::vector<cv::Point2f> orderForPnP(const std::array<cv::Point2f,4>& p) {
  std::vector<cv::Point2f> a(p.begin(),p.end());
  std::sort(a.begin(),a.end(),[](auto u,auto v){return u.y<v.y;});
  auto t0=a[0],t1=a[1],b0=a[2],b1=a[3];
  if(t0.x>t1.x) std::swap(t0,t1);
  if(b0.x>b1.x) std::swap(b0,b1);
  return {t0,t1,b1,b0};
}
bool geometryOK(const std::vector<cv::Point2f>& p,cv::Size size) {
  if(size.width<=0||size.height<=0||p.size()!=4)return false;
  for(auto q:p) if(!std::isfinite(q.x)||!std::isfinite(q.y)) return false;
  const double w=std::min(cv::norm(p[0]-p[1]),cv::norm(p[3]-p[2]));
  const double h=std::min(cv::norm(p[0]-p[3]),cv::norm(p[1]-p[2]));
  const double area=std::abs(cv::contourArea(p));
  return w>=3.0 && h>=2.0 && area>=10.0;
}
}

InfantryAdapter::InfantryAdapter(const YAML::Node& y)
: recognize_all_(y["recognize_all"] ? y["recognize_all"].as<bool>() : false),
  threshold_(y["min_confidence"] ? y["min_confidence"].as<float>() : .25f) {
  if(!std::isfinite(threshold_) || threshold_<0.f || threshold_>1.f)
    throw std::runtime_error("min_confidence must be within [0,1]");

  // In recognize_all mode, neither enemy_color nor infantry_numbers limits detection.
  // Keep red as a harmless fallback for the original Tracker constructor.
  if(y["enemy_color"]) {
    const std::string c=y["enemy_color"].as<std::string>();
    if(c=="red") color_=auto_aim::red;
    else if(c=="blue") color_=auto_aim::blue;
    else if(!recognize_all_)
      throw std::runtime_error("enemy_color must be red or blue in filtered mode");
  } else if(!recognize_all_) {
    throw std::runtime_error("enemy_color is required when recognize_all=false");
  }

  if(!recognize_all_) {
    if(!y["infantry_numbers"])
      throw std::runtime_error("infantry_numbers is required when recognize_all=false");
    const auto numbers=y["infantry_numbers"].as<std::vector<int>>();
    for(const int n:numbers) {
      if(n<3 || n>5)
        throw std::runtime_error("Filtered mode supports infantry_numbers 3,4,5 only");
      allowed_[n-3]=true;      // Small Three/Four/Five, model ids 2/3/4
      allowed_[n-3+3]=true;    // Large Three/Four/Five, model ids 8/9/10
    }
    if(std::none_of(allowed_.begin(),allowed_.end(),[](bool x){return x;}))
      throw std::runtime_error("infantry_numbers may not be empty in filtered mode");
  }
}

bool InfantryAdapter::accepts(const Detection& d) const {
  if(d.class_id<0 || d.class_id>=12 || d.color<0 || d.color>=4 ||
     !std::isfinite(d.confidence) || d.confidence<threshold_ || d.confidence<=0.f)
    return false;
  if(recognize_all_) return true;

  int index=-1;
  switch(d.class_id) {
    case 2: index=0; break; // Small Three
    case 3: index=1; break; // Small Four
    case 4: index=2; break; // Small Five
    case 8: index=3; break; // Large Three
    case 9: index=4; break; // Large Four
    case 10:index=5; break; // Large Five
    default:return false;
  }
  return allowed_[index] && modelColor(d.color)==color_;
}

std::list<auto_aim::Armor> InfantryAdapter::convert(
    const std::vector<Detection>& detections, cv::Size frame_size) const {
  std::list<auto_aim::Armor> result;
  for(const auto& d:detections) {
    if(!accepts(d))continue;
    auto corners=orderForPnP(d.corners);
    if(!geometryOK(corners,frame_size))continue;
    result.emplace_back(d.class_id,d.confidence,d.box,corners);
    auto& a=result.back();
    a.color=modelColor(d.color);  // NEVER replace model color with configured enemy color.
    a.name=modelName(d.class_id);
    a.type=modelType(d.class_id);
    a.priority=auto_aim::ArmorPriority::first;
    a.class_id=d.class_id;
    a.center_norm=cv::Point2f(a.center.x/frame_size.width,a.center.y/frame_size.height);
    a.duplicated=false;
  }
  return result;
}
