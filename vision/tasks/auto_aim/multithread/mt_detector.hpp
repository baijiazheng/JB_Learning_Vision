#ifndef AUTO_AIM__MT_DETECTOR_HPP
#define AUTO_AIM__MT_DETECTOR_HPP

#include <chrono>
#include <list>
#include <opencv2/opencv.hpp>
#include <tuple>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/logger.hpp"
#include "tools/thread_safe_queue.hpp"

namespace auto_aim
{
namespace multithread
{

class MultiThreadDetector
{
public:
  MultiThreadDetector(const std::string & config_path, bool debug = false);

  // This function is intentionally synchronous. The existing SP mt_* executables already call
  // push() from their dedicated camera/detection thread, so TensorRT runs off the control thread.
  void push(cv::Mat img, std::chrono::steady_clock::time_point t);

  std::tuple<std::list<Armor>, std::chrono::steady_clock::time_point> pop();

  std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point> debug_pop();

private:
  struct Result
  {
    cv::Mat img;
    std::list<Armor> armors;
    std::chrono::steady_clock::time_point t;
  };

  YOLO yolo_;
  bool debug_ = false;

  // Keep only the newest completed result. This avoids old frames accumulating when control-side
  // processing is momentarily slower than TensorRT.
  tools::ThreadSafeQueue<Result, true> queue_{2};
};

}  // namespace multithread
}  // namespace auto_aim

#endif  // AUTO_AIM__MT_DETECTOR_HPP
