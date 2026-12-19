#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <filesystem>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "io/camera.hpp"
#include "tools/logger.hpp"

namespace fs = std::filesystem;

const std::string keys =
  "{help h usage ? |                          | 输出命令行参数说明}"
  "{@config-path   | configs/calibration.yaml | yaml配置文件路径 }"
  "{output-folder o| assets/camera_calibration| 输出图片文件夹   }";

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

bool detect_pattern(
  const cv::Mat & image, const PatternConfig & cfg, std::vector<cv::Point2f> & points)
{
  points.clear();

  if (cfg.type == "chessboard") {
    cv::Mat gray;
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);

    // On Jetson, running findChessboardCorners() on the full 1280x960 frame
    // before imshow() can make the preview look frozen when the board is absent.
    // Detect on a smaller image, then refine the corner locations on full resolution.
    const double detect_scale = std::max(image.cols, image.rows) > 1000 ? 0.5 : 1.0;
    cv::Mat detect_gray;
    if (detect_scale < 1.0) {
      cv::resize(
        gray, detect_gray, cv::Size(), detect_scale, detect_scale, cv::INTER_AREA);
    } else {
      detect_gray = gray;
    }

    std::vector<cv::Point2f> detect_points;
    const bool found = cv::findChessboardCorners(
      detect_gray, cfg.size, detect_points,
      cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE |
        cv::CALIB_CB_FAST_CHECK);

    if (found) {
      points = detect_points;
      if (detect_scale < 1.0) {
        const float inv_scale = static_cast<float>(1.0 / detect_scale);
        for (auto & p : points) {
          p.x *= inv_scale;
          p.y *= inv_scale;
        }
      }

      // Full-resolution sub-pixel refinement keeps the calibration precision.
      cv::cornerSubPix(
        gray, points, cv::Size(11, 11), cv::Size(-1, -1),
        cv::TermCriteria(cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 40, 1e-3));
    }
    return found;
  }

  if (cfg.type == "circles") {
    return cv::findCirclesGrid(image, cfg.size, points, cv::CALIB_CB_SYMMETRIC_GRID);
  }

  throw std::runtime_error("Unsupported pattern_type: " + cfg.type);
}

int next_image_index(const fs::path & folder)
{
  int max_index = 0;
  if (!fs::exists(folder)) return 1;

  for (const auto & entry : fs::directory_iterator(folder)) {
    if (!entry.is_regular_file() || entry.path().extension() != ".jpg") continue;
    try {
      max_index = std::max(max_index, std::stoi(entry.path().stem().string()));
    } catch (...) {
      // Ignore non-numeric jpg filenames.
    }
  }
  return max_index + 1;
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
  fs::create_directories(output_folder);

  tools::logger()->info(
    "Intrinsic capture: pattern={} {}x{}, spacing={:.3f} mm", pattern.type,
    pattern.size.width, pattern.size.height, pattern.spacing_mm);
  tools::logger()->info("Only camera is used; STM32/IMU/CAN/USB serial are not required.");
  tools::logger()->info("Press S to save a valid frame, Q/ESC to quit.");

  io::Camera camera(config_path);
  cv::Mat image;
  std::chrono::steady_clock::time_point timestamp;
  int image_index = next_image_index(output_folder);

  const std::string window_name = "Intrinsic calibration capture";
  cv::namedWindow(window_name, cv::WINDOW_NORMAL);
  cv::resizeWindow(window_name, 960, 720);

  // Create the window immediately, without alternating raw and annotated frames.
  cv::Mat startup_view(480, 640, CV_8UC3, cv::Scalar(35, 35, 35));
  cv::putText(
    startup_view, "Waiting for camera / chessboard...", cv::Point(20, 55),
    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(230, 230, 230), 2, cv::LINE_AA);
  cv::imshow(window_name, startup_view);
  const int startup_key = cv::waitKey(1) & 0xff;
  if (startup_key == 'q' || startup_key == 'Q' || startup_key == 27) {
    cv::destroyAllWindows();
    return 0;
  }

  while (true) {
    camera.read(image, timestamp);
    if (image.empty()) continue;

    // Build a complete display frame before refreshing the window.
    std::vector<cv::Point2f> points;
    const bool found = detect_pattern(image, pattern, points);

    cv::Mat display = image.clone();
    cv::drawChessboardCorners(display, pattern.size, points, found);

    const std::string status = found ? "BOARD FOUND - press S to save" : "BOARD NOT FOUND";
    const cv::Scalar status_color = found ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
    cv::putText(
      display, status, cv::Point(30, 50), cv::FONT_HERSHEY_SIMPLEX, 1.0, status_color, 2,
      cv::LINE_AA);
    cv::putText(
      display,
      fmt::format(
        "pattern {}x{}  spacing {:.1f}mm  image {}x{}", pattern.size.width,
        pattern.size.height, pattern.spacing_mm, image.cols, image.rows),
      cv::Point(30, 90), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2,
      cv::LINE_AA);

    cv::Mat view;
    const double scale = image.cols > 1000 ? 0.65 : 1.0;
    cv::resize(display, view, cv::Size(), scale, scale, cv::INTER_AREA);
    // Exactly one refresh and one keyboard event poll per captured frame.
    cv::imshow(window_name, view);

    const int key = cv::waitKey(1) & 0xff;
    if (key == 'q' || key == 'Q' || key == 27) break;
    if (key != 's' && key != 'S') continue;

    if (!found) {
      tools::logger()->warn("Not saved: full {}x{} pattern was not detected.", pattern.size.width, pattern.size.height);
      continue;
    }

    const auto path = fs::path(output_folder) / fmt::format("{}.jpg", image_index);
    if (!cv::imwrite(path.string(), image)) {
      tools::logger()->error("Failed to save {}", path.string());
      continue;
    }

    tools::logger()->info("[{}] Saved {}", image_index, path.string());
    ++image_index;
  }

  cv::destroyAllWindows();
  return 0;
}
