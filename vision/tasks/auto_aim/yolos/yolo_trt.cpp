#include "yolo_trt.hpp"

#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "tasks/auto_aim/tensorrt/detection.hpp"
#include "tasks/auto_aim/tensorrt/frames.hpp"
#include "tasks/auto_aim/tensorrt/preprocess.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"

namespace auto_aim
{
namespace
{
bool optional_bool(const YAML::Node & yaml, const char * key, bool fallback)
{
  return yaml[key] ? yaml[key].as<bool>() : fallback;
}

int optional_int(const YAML::Node & yaml, const char * key, int fallback)
{
  return yaml[key] ? yaml[key].as<int>() : fallback;
}

std::string engine_path_from(const YAML::Node & yaml)
{
  if (yaml["trt_engine_path"]) return yaml["trt_engine_path"].as<std::string>();
  if (yaml["engine_path"]) return yaml["engine_path"].as<std::string>();
  throw std::runtime_error("TensorRT selected but trt_engine_path/engine_path is missing");
}
}  // namespace

YOLOTRT::YOLOTRT(const std::string & config_path, bool debug) : debug_(debug)
{
  auto yaml = YAML::LoadFile(config_path);
  const auto engine_path = engine_path_from(yaml);

  model_bgr_ = optional_bool(yaml, "trt_model_bgr", optional_bool(yaml, "model_bgr", false));
  profile_gpu_ = optional_bool(yaml, "trt_profile_gpu", optional_bool(yaml, "profile_gpu", false));
  const bool zero_copy_raw =
    optional_bool(yaml, "trt_zero_copy_raw", optional_bool(yaml, "zero_copy_raw", false));
  const bool cuda_graph =
    optional_bool(yaml, "trt_cuda_graph", optional_bool(yaml, "cuda_graph", false));
  log_interval_ = optional_int(yaml, "trt_log_interval", 0);

  use_roi_ = optional_bool(yaml, "use_roi", false);
  if (use_roi_) {
    if (!yaml["roi"]) throw std::runtime_error("use_roi=true but roi is missing");
    const auto r = yaml["roi"];
    roi_ = cv::Rect(
      r["x"].as<int>(), r["y"].as<int>(), r["width"].as<int>(), r["height"].as<int>());
  }

  YAML::Node adapter_yaml = YAML::Clone(yaml);
  if (yaml["trt_min_confidence"])
    adapter_yaml["min_confidence"] = yaml["trt_min_confidence"].as<float>();
  if (!adapter_yaml["recognize_all"]) adapter_yaml["recognize_all"] = true;
  adapter_ = std::make_unique<InfantryAdapter>(adapter_yaml);
  trt_ = std::make_unique<TensorRT>(engine_path, profile_gpu_, zero_copy_raw);
  if (cuda_graph) trt_->enableCudaGraph();

  tools::logger()->info(
    "[YOLOTRT] engine={} input=640x640 output=[1,30,18] RGB={} ROI={} threshold={:.3f}",
    engine_path, !model_bgr_, use_roi_, adapter_->threshold());
}

std::list<Armor> YOLOTRT::detect(const cv::Mat & raw_img, int frame_count)
{
  if (raw_img.empty()) {
    tools::logger()->warn("[YOLOTRT] Empty image, camera drop");
    return {};
  }
  if (raw_img.type() != CV_8UC3) {
    throw std::runtime_error("YOLOTRT expects CV_8UC3 BGR image from SP camera");
  }

  cv::Mat infer_img = raw_img;
  cv::Point2f offset{0.f, 0.f};
  if (use_roi_) {
    cv::Rect bounded = roi_;
    if (bounded.width < 0) bounded.width = raw_img.cols - bounded.x;
    if (bounded.height < 0) bounded.height = raw_img.rows - bounded.y;
    bounded &= cv::Rect(0, 0, raw_img.cols, raw_img.rows);
    if (bounded.width <= 0 || bounded.height <= 0)
      throw std::runtime_error("Configured ROI is outside the camera image");
    infer_img = raw_img(bounded);
    offset = cv::Point2f(static_cast<float>(bounded.x), static_cast<float>(bounded.y));
  }

  CameraFrame frame;
  frame.bgr = infer_img;
  GpuTimings timings;
  const auto & prediction = trt_->runGpu(frame, model_bgr_, timings);
  const auto lb = letterboxFor(infer_img.size());

  float max_score = 0.f;
  const auto detections =
    decodeDetections(prediction, lb, infer_img.size(), adapter_->threshold(), max_score);
  auto armors = adapter_->convert(detections, infer_img.size());
  if (use_roi_) apply_roi_offset(armors, offset, raw_img.size());

  ++detect_count_;
  if (log_interval_ > 0 && detect_count_ % static_cast<unsigned long long>(log_interval_) == 0) {
    tools::logger()->info(
      "[YOLOTRT] frames={} armors={} max_score={:.3f} H2D={:.3f}ms pre={:.3f}ms infer={:.3f}ms D2H={:.3f}ms",
      detect_count_, armors.size(), max_score, timings.h2d_ms, timings.preprocess_ms,
      timings.infer_ms, timings.d2h_ms);
  }

  if (debug_) draw_debug(raw_img, armors, frame_count, timings);
  return armors;
}

void YOLOTRT::apply_roi_offset(
  std::list<Armor> & armors, const cv::Point2f & offset, const cv::Size & full_size) const
{
  for (auto & armor : armors) {
    for (auto & p : armor.points) p += offset;
    armor.center += offset;
    armor.box.x += static_cast<int>(std::lround(offset.x));
    armor.box.y += static_cast<int>(std::lround(offset.y));
    armor.center_norm = {
      armor.center.x / static_cast<float>(full_size.width),
      armor.center.y / static_cast<float>(full_size.height)};
  }
}

void YOLOTRT::draw_debug(
  const cv::Mat & img, const std::list<Armor> & armors, int frame_count,
  const GpuTimings & timings) const
{
  cv::Mat view = img.clone();
  tools::draw_text(view, fmt::format("[TRT {}]", frame_count), {10, 30}, {255, 255, 255});
  tools::draw_text(
    view, fmt::format("infer {:.2f} ms | armors {}", timings.infer_ms, armors.size()),
    {10, 58}, {255, 255, 255});

  for (const auto & armor : armors) {
    const auto info = fmt::format(
      "{:.2f} {} {} {}", armor.confidence, COLORS[armor.color], ARMOR_NAMES[armor.name],
      ARMOR_TYPES[armor.type]);
    tools::draw_points(view, armor.points, {0, 255, 0});
    tools::draw_text(view, info, armor.center, {0, 255, 0});
  }
  if (use_roi_) cv::rectangle(view, roi_, cv::Scalar(0, 255, 0), 2);
  cv::resize(view, view, {}, 0.5, 0.5);
  cv::imshow("TensorRT detection", view);
}

std::list<Armor> YOLOTRT::postprocess(
  double, cv::Mat &, const cv::Mat &, int)
{
  throw std::runtime_error(
    "YOLOTRT::postprocess is not used: TensorRT detect() owns preprocessing and decoding");
}

}  // namespace auto_aim
