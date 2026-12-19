#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cfloat>
#include <filesystem>
#include <fstream>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

const std::string keys =
  "{help h usage ? |                          | 输出命令行参数说明}"
  "{config-path c  | configs/calibration.yaml | yaml配置文件路径 }"
  "{output o       | configs/camera_intrinsics.yaml | 标定结果输出路径 }"
  "{no-display     | false                    | 不逐张显示检测结果 }"
  "{@input-folder  | assets/camera_calibration| 输入图片文件夹   }";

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

  if (cfg.size.width <= 1 || cfg.size.height <= 1 || cfg.spacing_mm <= 0.0) {
    throw std::runtime_error("Invalid calibration pattern settings in " + config_path);
  }
  return cfg;
}

std::vector<cv::Point3f> object_points(const PatternConfig & cfg)
{
  std::vector<cv::Point3f> points;
  points.reserve(static_cast<size_t>(cfg.size.width * cfg.size.height));

  for (int row = 0; row < cfg.size.height; ++row) {
    for (int col = 0; col < cfg.size.width; ++col) {
      points.emplace_back(
        static_cast<float>(col * cfg.spacing_mm), static_cast<float>(row * cfg.spacing_mm), 0.0F);
    }
  }
  return points;
}

bool detect_pattern(
  const cv::Mat & image, const PatternConfig & cfg, std::vector<cv::Point2f> & points)
{
  points.clear();

  if (cfg.type == "chessboard") {
    cv::Mat gray;
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);

    const bool found = cv::findChessboardCorners(
      gray, cfg.size, points,
      cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);

    if (found) {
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

std::vector<fs::path> list_images(const fs::path & folder)
{
  std::vector<fs::path> images;
  if (!fs::exists(folder)) return images;

  for (const auto & entry : fs::directory_iterator(folder)) {
    if (!entry.is_regular_file()) continue;
    const auto ext = entry.path().extension().string();
    if (ext == ".jpg" || ext == ".jpeg" || ext == ".png" || ext == ".bmp") {
      images.push_back(entry.path());
    }
  }

  auto numeric_stem = [](const fs::path & p, int & value) {
    try {
      value = std::stoi(p.stem().string());
      return true;
    } catch (...) {
      value = 0;
      return false;
    }
  };

  std::sort(images.begin(), images.end(), [&](const fs::path & a, const fs::path & b) {
    int ai = 0;
    int bi = 0;
    const bool an = numeric_stem(a, ai);
    const bool bn = numeric_stem(b, bi);
    if (an && bn) return ai < bi;
    if (an != bn) return an;
    return a.filename().string() < b.filename().string();
  });
  return images;
}

struct CalibrationData
{
  cv::Size image_size{};
  std::vector<std::vector<cv::Point3f>> object_points;
  std::vector<std::vector<cv::Point2f>> image_points;
  std::vector<std::string> image_names;
};

CalibrationData load_images(
  const std::string & input_folder, const PatternConfig & pattern, bool display)
{
  CalibrationData data;
  const auto images = list_images(input_folder);
  if (images.empty()) {
    throw std::runtime_error("No calibration images found in " + input_folder);
  }

  const auto board_3d = object_points(pattern);
  for (const auto & path : images) {
    const cv::Mat image = cv::imread(path.string(), cv::IMREAD_COLOR);
    if (image.empty()) {
      fmt::print("[failure] {} (cannot read)\n", path.string());
      continue;
    }

    if (data.image_size.area() == 0) {
      data.image_size = image.size();
    } else if (image.size() != data.image_size) {
      fmt::print(
        "[failure] {} (size {}x{}, expected {}x{})\n", path.string(), image.cols, image.rows,
        data.image_size.width, data.image_size.height);
      continue;
    }

    std::vector<cv::Point2f> points_2d;
    const bool found = detect_pattern(image, pattern, points_2d);
    fmt::print("[{}] {}\n", found ? "success" : "failure", path.string());

    if (display) {
      cv::Mat drawing = image.clone();
      cv::drawChessboardCorners(drawing, pattern.size, points_2d, found);
      cv::Mat view;
      const double scale = drawing.cols > 1000 ? 0.65 : 1.0;
      cv::resize(drawing, view, cv::Size(), scale, scale, cv::INTER_AREA);
      cv::imshow("Calibration image - press any key", view);
      cv::waitKey(0);
    }

    if (!found) continue;
    data.image_points.push_back(std::move(points_2d));
    data.object_points.push_back(board_3d);
    data.image_names.push_back(path.filename().string());
  }

  if (display) cv::destroyAllWindows();
  return data;
}

void save_yaml(
  const std::string & output_path, const PatternConfig & pattern, const cv::Size & image_size,
  const cv::Mat & camera_matrix, const cv::Mat & distort_coeffs, double calibrate_rms,
  double mean_error)
{
  YAML::Emitter out;
  const std::vector<double> camera_matrix_data(
    camera_matrix.begin<double>(), camera_matrix.end<double>());
  const std::vector<double> distort_coeffs_data(
    distort_coeffs.begin<double>(), distort_coeffs.end<double>());

  out << YAML::BeginMap;
  out << YAML::Key << "pattern_type" << YAML::Value << pattern.type;
  out << YAML::Key << "pattern_cols" << YAML::Value << pattern.size.width;
  out << YAML::Key << "pattern_rows" << YAML::Value << pattern.size.height;
  out << YAML::Key << "center_distance_mm" << YAML::Value << pattern.spacing_mm;
  out << YAML::Key << "image_width" << YAML::Value << image_size.width;
  out << YAML::Key << "image_height" << YAML::Value << image_size.height;
  out << YAML::Key << "calibrate_rms_px" << YAML::Value << calibrate_rms;
  out << YAML::Key << "mean_reprojection_error_px" << YAML::Value << mean_error;
  out << YAML::Key << "camera_matrix" << YAML::Value << YAML::Flow << camera_matrix_data;
  out << YAML::Key << "distort_coeffs" << YAML::Value << YAML::Flow << distort_coeffs_data;
  out << YAML::EndMap;

  const fs::path output_fs(output_path);
  if (output_fs.has_parent_path()) fs::create_directories(output_fs.parent_path());
  std::ofstream file(output_path);
  if (!file.is_open()) throw std::runtime_error("Cannot open output file: " + output_path);
  file << out.c_str() << '\n';

  fmt::print("\n===== Calibration result =====\n{}\n", out.c_str());
  fmt::print("Saved to: {}\n", output_path);
}

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const auto input_folder = cli.get<std::string>(0);
  const auto config_path = cli.get<std::string>("config-path");
  const auto output_path = cli.get<std::string>("output");
  const bool no_display = cli.get<bool>("no-display");
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }

  try {
    const auto pattern = load_pattern_config(config_path);
    fmt::print(
      "Pattern: {} {}x{}, spacing {:.3f} mm\n", pattern.type, pattern.size.width,
      pattern.size.height, pattern.spacing_mm);

    const auto data = load_images(input_folder, pattern, !no_display);
    if (data.image_points.size() < 5) {
      fmt::print(
        stderr, "Need at least 5 valid images, only {} were detected. 25-40 are recommended.\n",
        data.image_points.size());
      return 2;
    }

    fmt::print(
      "Using {} valid images at {}x{}\n", data.image_points.size(), data.image_size.width,
      data.image_size.height);

    cv::Mat camera_matrix;
    cv::Mat distort_coeffs;
    std::vector<cv::Mat> rvecs;
    std::vector<cv::Mat> tvecs;
    const auto criteria = cv::TermCriteria(
      cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, DBL_EPSILON);

    const double calibrate_rms = cv::calibrateCamera(
      data.object_points, data.image_points, data.image_size, camera_matrix, distort_coeffs,
      rvecs, tvecs, cv::CALIB_FIX_K3, criteria);

    double error_sum = 0.0;
    size_t point_count = 0;
    fmt::print("\nPer-image reprojection error:\n");
    for (size_t i = 0; i < data.object_points.size(); ++i) {
      std::vector<cv::Point2f> projected;
      cv::projectPoints(
        data.object_points[i], rvecs[i], tvecs[i], camera_matrix, distort_coeffs, projected);

      double image_error_sum = 0.0;
      for (size_t j = 0; j < projected.size(); ++j) {
        const double e = cv::norm(data.image_points[i][j] - projected[j]);
        image_error_sum += e;
        error_sum += e;
      }
      point_count += projected.size();
      const double image_mean = projected.empty() ? 0.0 : image_error_sum / projected.size();
      fmt::print("  {:>16}: {:.4f} px\n", data.image_names[i], image_mean);
    }

    const double mean_error = point_count == 0 ? 0.0 : error_sum / point_count;
    fmt::print("\ncalibrateCamera RMS: {:.6f} px\n", calibrate_rms);
    fmt::print("mean reprojection error: {:.6f} px\n", mean_error);

    save_yaml(
      output_path, pattern, data.image_size, camera_matrix, distort_coeffs, calibrate_rms,
      mean_error);
  } catch (const std::exception & e) {
    fmt::print(stderr, "Calibration failed: {}\n", e.what());
    return 1;
  }

  return 0;
}
