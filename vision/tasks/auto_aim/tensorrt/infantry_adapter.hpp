// 步兵适配器接口：提供识别策略、类别映射与角点转化。
#pragma once
#include "detection.hpp"
#include "tasks/auto_aim/armor.hpp"
#include <yaml-cpp/yaml.h>
#include <list>
#include <array>
class InfantryAdapter {
public:
  explicit InfantryAdapter(const YAML::Node& settings);
  std::list<auto_aim::Armor> convert(const std::vector<Detection>& detections,
                                     cv::Size frame_size) const;
  bool accepts(const Detection& d) const;
  auto_aim::Color enemy() const {return color_;}
  bool recognizeAll() const {return recognize_all_;}
  float threshold() const {return threshold_;}
private:
  auto_aim::Color color_=auto_aim::red;
  bool recognize_all_=false;
  std::array<bool,6> allowed_{}; // model class IDs 2,3,4,8,9,10 map to indices 0..5
  float threshold_;
};
