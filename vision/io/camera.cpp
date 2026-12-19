#include "camera.hpp"

#include <stdexcept>

#include "hikrobot/hikrobot.hpp"
#include "mindvision/mindvision.hpp"
#include "tools/yaml.hpp"

namespace io
{
Camera::Camera(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto camera_name = tools::read<std::string>(yaml, "camera_name");
  auto exposure_ms = tools::read<double>(yaml, "exposure_ms");

  if (camera_name == "mindvision") {
    auto gamma = tools::read<double>(yaml, "gamma");
    auto vid_pid = tools::read<std::string>(yaml, "vid_pid");
    camera_ = std::make_unique<MindVision>(exposure_ms, gamma, vid_pid);
  }

  else if (camera_name == "hikrobot") {
    auto gain = tools::read<double>(yaml, "gain");
    auto vid_pid = tools::read<std::string>(yaml, "vid_pid");
    const int width = yaml["camera_width"] ? yaml["camera_width"].as<int>() : -1;
    const int height = yaml["camera_height"] ? yaml["camera_height"].as<int>() : -1;
    const bool disable_fps_limit =
      yaml["disable_camera_fps_limit"] ? yaml["disable_camera_fps_limit"].as<bool>() : true;
    const double timestamp_offset_ms =
      yaml["camera_timestamp_offset_ms"]
        ? yaml["camera_timestamp_offset_ms"].as<double>()
        : exposure_ms * 0.5;
    camera_ = std::make_unique<HikRobot>(
      exposure_ms, gain, vid_pid, width, height, disable_fps_limit, timestamp_offset_ms);
  }

  else {
    throw std::runtime_error("Unknow camera_name: " + camera_name + "!");
  }
}

void Camera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  camera_->read(img, timestamp);
}

}  // namespace io
