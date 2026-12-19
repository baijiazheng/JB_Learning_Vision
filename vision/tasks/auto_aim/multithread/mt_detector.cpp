#include "mt_detector.hpp"

#include <utility>

namespace auto_aim
{
namespace multithread
{

MultiThreadDetector::MultiThreadDetector(const std::string & config_path, bool debug)
: yolo_(config_path, false), debug_(debug)
{
  tools::logger()->info("[MultiThreadDetector] TensorRT backend initialized");
}

void MultiThreadDetector::push(cv::Mat img, std::chrono::steady_clock::time_point t)
{
  auto armors = yolo_.detect(img);
  queue_.push(Result{std::move(img), std::move(armors), t});
}

std::tuple<std::list<Armor>, std::chrono::steady_clock::time_point> MultiThreadDetector::pop()
{
  auto result = queue_.pop();
  return {std::move(result.armors), result.t};
}

std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point>
MultiThreadDetector::debug_pop()
{
  auto result = queue_.pop();
  return {std::move(result.img), std::move(result.armors), result.t};
}

}  // namespace multithread
}  // namespace auto_aim
