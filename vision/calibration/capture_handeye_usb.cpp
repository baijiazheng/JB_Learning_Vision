#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace fs = std::filesystem;

const std::string keys =
  "{help h usage ? |                          | 输出命令行参数说明}"
  "{@config-path   | configs/calibration.yaml | yaml配置文件路径 }"
  "{output-folder o| assets/handeye_data      | 输出图片和四元数 }";

struct PatternConfig
{
  std::string type{"chessboard"};
  cv::Size size{11, 8};
  double spacing_mm{15.0};
};

PatternConfig load_pattern_config(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  PatternConfig cfg;
  if (yaml["pattern_type"]) cfg.type = yaml["pattern_type"].as<std::string>();
  cfg.size.width = yaml["pattern_cols"].as<int>();
  cfg.size.height = yaml["pattern_rows"].as<int>();
  cfg.spacing_mm = yaml["center_distance_mm"].as<double>();
  return cfg;
}

Eigen::Matrix3d load_R_gimbal2imubody(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  const auto data = yaml["R_gimbal2imubody"].as<std::vector<double>>();
  if (data.size() != 9) throw std::runtime_error("R_gimbal2imubody must contain 9 values.");
  return Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(data.data());
}

bool detect_pattern(
  const cv::Mat & image, const PatternConfig & cfg, std::vector<cv::Point2f> & points)
{
  points.clear();

  if (cfg.type == "chessboard") {
    cv::Mat gray;
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);

    const double detect_scale = std::max(image.cols, image.rows) > 1000 ? 0.5 : 1.0;
    cv::Mat detect_gray;
    if (detect_scale < 1.0) {
      cv::resize(gray, detect_gray, cv::Size(), detect_scale, detect_scale, cv::INTER_AREA);
    } else {
      detect_gray = gray;
    }

    std::vector<cv::Point2f> detect_points;
    const bool found = cv::findChessboardCorners(
      detect_gray, cfg.size, detect_points,
      cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FAST_CHECK);

    if (!found) return false;

    points = detect_points;
    if (detect_scale < 1.0) {
      const float inv_scale = static_cast<float>(1.0 / detect_scale);
      for (auto & p : points) {
        p.x *= inv_scale;
        p.y *= inv_scale;
      }
    }

    cv::cornerSubPix(
      gray, points, cv::Size(11, 11), cv::Size(-1, -1),
      cv::TermCriteria(cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 40, 1e-3));
    return true;
  }

  if (cfg.type == "circles") {
    return cv::findCirclesGrid(image, cfg.size, points, cv::CALIB_CB_SYMMETRIC_GRID);
  }

  throw std::runtime_error("Unsupported pattern_type: " + cfg.type);
}

int next_index(const fs::path & folder)
{
  int max_index = 0;
  if (!fs::exists(folder)) return 1;
  for (const auto & entry : fs::directory_iterator(folder)) {
    if (!entry.is_regular_file() || entry.path().extension() != ".jpg") continue;
    try {
      max_index = std::max(max_index, std::stoi(entry.path().stem().string()));
    } catch (...) {
    }
  }
  return max_index + 1;
}

bool write_q(const fs::path & path, const Eigen::Quaterniond & q)
{
  std::ofstream out(path);
  if (!out.is_open()) return false;
  const Eigen::Quaterniond qn = q.normalized();
  out << fmt::format(
    "{:.17g} {:.17g} {:.17g} {:.17g}\n", qn.w(), qn.x(), qn.y(), qn.z());
  return static_cast<bool>(out);
}

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const auto config_path = cli.get<std::string>(0);
  const auto output_folder = cli.get<std::string>("output-folder");
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }

  const auto pattern = load_pattern_config(config_path);
  const auto R_gimbal2imubody = load_R_gimbal2imubody(config_path);
  fs::create_directories(output_folder);

  tools::logger()->info(
    "Hand-eye capture (USB): pattern={} {}x{}, spacing={:.3f} mm", pattern.type,
    pattern.size.width, pattern.size.height, pattern.spacing_mm);
  tools::logger()->info("Camera + io::Gimbal USB CDC are used. No CAN is used.");
  tools::logger()->info("Keep the board fixed. Stop the gimbal before pressing S.");
  tools::logger()->info("Press S to save image + matched WXYZ quaternion; Q/ESC to quit.");

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  cv::Mat image;
  std::chrono::steady_clock::time_point timestamp;
  int index = next_index(output_folder);

  const std::string window_name = "USB hand-eye capture";
  cv::namedWindow(window_name, cv::WINDOW_NORMAL);
  cv::resizeWindow(window_name, 960, 720);

  while (true) {
    camera.read(image, timestamp);
    if (image.empty()) continue;

    // Match the image timestamp against the IMU queue maintained by io::Gimbal.
    const Eigen::Quaterniond q = gimbal.q(timestamp).normalized();

    const Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
    const Eigen::Matrix3d R_gimbal2world =
      R_gimbal2imubody.transpose() * R_imubody2imuabs * R_gimbal2imubody;
    const Eigen::Vector3d ypr = tools::eulers(R_gimbal2world, 2, 1, 0) * 180.0 / CV_PI;

    std::vector<cv::Point2f> points;
    const bool found = detect_pattern(image, pattern, points);

    cv::Mat display = image.clone();
    cv::drawChessboardCorners(display, pattern.size, points, found);

    const cv::Scalar status_color = found ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
    cv::putText(
      display, found ? "BOARD FOUND - stop motion, press S" : "BOARD NOT FOUND",
      cv::Point(30, 50), cv::FONT_HERSHEY_SIMPLEX, 0.9, status_color, 2, cv::LINE_AA);
    tools::draw_text(display, fmt::format("yaw   {:.2f}", ypr[0]), {30, 90}, {0, 255, 255});
    tools::draw_text(display, fmt::format("pitch {:.2f}", ypr[1]), {30, 125}, {0, 255, 255});
    tools::draw_text(display, fmt::format("roll  {:.2f}", ypr[2]), {30, 160}, {0, 255, 255});

    cv::Mat view;
    const double scale = image.cols > 1000 ? 0.65 : 1.0;
    cv::resize(display, view, cv::Size(), scale, scale, cv::INTER_AREA);
    cv::imshow(window_name, view);

    const int key = cv::waitKey(1) & 0xff;
    if (key == 'q' || key == 'Q' || key == 27) break;
    if (key != 's' && key != 'S') continue;

    if (!found) {
      tools::logger()->warn(
        "Not saved: full {}x{} pattern was not detected.", pattern.size.width, pattern.size.height);
      continue;
    }

    const auto img_path = fs::path(output_folder) / fmt::format("{}.jpg", index);
    const auto q_path = fs::path(output_folder) / fmt::format("{}.txt", index);

    if (!cv::imwrite(img_path.string(), image)) {
      tools::logger()->error("Failed to save {}", img_path.string());
      continue;
    }
    if (!write_q(q_path, q)) {
      tools::logger()->error("Failed to save {}", q_path.string());
      fs::remove(img_path);
      continue;
    }

    tools::logger()->info(
      "[{}] saved image + WXYZ q: {:.6f} {:.6f} {:.6f} {:.6f}", index, q.w(), q.x(), q.y(), q.z());
    ++index;
  }

  cv::destroyAllWindows();
  return 0;
}
