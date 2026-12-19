#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <opencv2/core/eigen.hpp>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "tools/img_tools.hpp"
#include "tools/math_tools.hpp"

namespace fs = std::filesystem;

const std::string keys =
  "{help h usage ? |                          | 输出命令行参数说明}"
  "{config-path c  | configs/calibration.yaml | yaml配置文件路径 }"
  "{output o       | configs/handeye_result.yaml | 输出结果yaml }"
  "{no-display     | false                    | 不逐张显示图像   }"
  "{@input-folder  | assets/handeye_data      | 输入文件夹路径   }";

struct Sample
{
  cv::Mat R_gimbal2world;
  cv::Mat R_world2gimbal;
  cv::Mat rvec_board2camera;
  cv::Mat t_board2camera_mm;
};

std::vector<cv::Point3f> board_points_vertical(
  const cv::Size & pattern_size, const float center_distance_mm)
{
  // Board is fixed approximately vertical in the SP mechanical frame:
  // +X forward, +Y left, +Z up. findChessboardCorners returns rows from
  // image top->bottom and columns from left->right, so assign top-left
  // to +Y,+Z and decrease Y/Z across the image.
  std::vector<cv::Point3f> points;
  points.reserve(pattern_size.width * pattern_size.height);
  for (int i = 0; i < pattern_size.height; ++i) {
    for (int j = 0; j < pattern_size.width; ++j) {
      const float x = 0.0f;
      const float y = (-j + 0.5f * (pattern_size.width - 1)) * center_distance_mm;
      const float z = (-i + 0.5f * (pattern_size.height - 1)) * center_distance_mm;
      points.emplace_back(x, y, z);
    }
  }
  return points;
}

Eigen::Quaterniond read_q(const fs::path & path)
{
  std::ifstream in(path);
  if (!in.is_open()) throw std::runtime_error("Cannot open quaternion file: " + path.string());
  double w, x, y, z;
  if (!(in >> w >> x >> y >> z)) {
    throw std::runtime_error("Invalid quaternion file: " + path.string());
  }
  Eigen::Quaterniond q(w, x, y, z);
  if (!std::isfinite(q.norm()) || q.norm() < 1e-9) {
    throw std::runtime_error("Invalid quaternion norm in: " + path.string());
  }
  return q.normalized();
}

bool detect_pattern(
  const cv::Mat & image, const std::string & type, const cv::Size & pattern_size,
  std::vector<cv::Point2f> & points)
{
  points.clear();

  if (type == "chessboard") {
    cv::Mat gray;
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);

    const double scale = std::max(image.cols, image.rows) > 1000 ? 0.5 : 1.0;
    cv::Mat detect_gray;
    if (scale < 1.0) {
      cv::resize(gray, detect_gray, cv::Size(), scale, scale, cv::INTER_AREA);
    } else {
      detect_gray = gray;
    }

    std::vector<cv::Point2f> small_points;
    const bool found = cv::findChessboardCorners(
      detect_gray, pattern_size, small_points,
      cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FAST_CHECK);
    if (!found) return false;

    points = small_points;
    if (scale < 1.0) {
      const float inv_scale = static_cast<float>(1.0 / scale);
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

  if (type == "circles") {
    return cv::findCirclesGrid(image, pattern_size, points, cv::CALIB_CB_SYMMETRIC_GRID);
  }

  throw std::runtime_error("Unsupported pattern_type: " + type);
}

double rotation_error_deg(const Eigen::Matrix3d & a, const Eigen::Matrix3d & b)
{
  const Eigen::Matrix3d d = a.transpose() * b;
  double c = (d.trace() - 1.0) * 0.5;
  c = std::max(-1.0, std::min(1.0, c));
  return std::acos(c) * 180.0 / CV_PI;
}

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const std::string input_folder = cli.get<std::string>(0);
  const std::string config_path = cli.get<std::string>("config-path");
  const std::string output_path = cli.get<std::string>("output");
  const bool no_display = cli.get<bool>("no-display");
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }

  const auto yaml = YAML::LoadFile(config_path);
  const std::string pattern_type =
    yaml["pattern_type"] ? yaml["pattern_type"].as<std::string>() : "chessboard";
  const int pattern_cols = yaml["pattern_cols"].as<int>();
  const int pattern_rows = yaml["pattern_rows"].as<int>();
  const double spacing_mm = yaml["center_distance_mm"].as<double>();
  const auto R_g2i_data = yaml["R_gimbal2imubody"].as<std::vector<double>>();
  const auto K_data = yaml["camera_matrix"].as<std::vector<double>>();
  const auto D_data = yaml["distort_coeffs"].as<std::vector<double>>();

  if (R_g2i_data.size() != 9 || K_data.size() != 9 || D_data.size() < 4) {
    throw std::runtime_error("Invalid matrix sizes in calibration.yaml");
  }

  const cv::Size pattern_size(pattern_cols, pattern_rows);
  const Eigen::Matrix<double, 3, 3, Eigen::RowMajor> R_gimbal2imubody(R_g2i_data.data());
  const cv::Matx33d camera_matrix(K_data.data());
  const cv::Mat distort_coeffs(D_data);
  const auto object_points = board_points_vertical(pattern_size, static_cast<float>(spacing_mm));

  std::vector<cv::Mat> R_world2gimbal_list;
  std::vector<cv::Mat> t_world2gimbal_list;
  std::vector<cv::Mat> rvecs_board2camera;
  std::vector<cv::Mat> tvecs_board2camera;
  std::vector<Sample> samples;

  int total_files = 0;
  int valid_samples = 0;

  for (int i = 1;; ++i) {
    const fs::path img_path = fs::path(input_folder) / fmt::format("{}.jpg", i);
    const fs::path q_path = fs::path(input_folder) / fmt::format("{}.txt", i);
    if (!fs::exists(img_path)) break;

    ++total_files;
    if (!fs::exists(q_path)) {
      fmt::print("[failure] {}: missing {}\n", img_path.string(), q_path.string());
      continue;
    }

    const cv::Mat img = cv::imread(img_path.string());
    if (img.empty()) {
      fmt::print("[failure] {}: cannot read image\n", img_path.string());
      continue;
    }

    const Eigen::Quaterniond q = read_q(q_path);
    const Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
    const Eigen::Matrix3d R_gimbal2world =
      R_gimbal2imubody.transpose() * R_imubody2imuabs * R_gimbal2imubody;
    const Eigen::Vector3d ypr = tools::eulers(R_gimbal2world, 2, 1, 0) * 180.0 / CV_PI;

    std::vector<cv::Point2f> corners;
    const bool found = detect_pattern(img, pattern_type, pattern_size, corners);

    if (!no_display) {
      cv::Mat drawing = img.clone();
      cv::drawChessboardCorners(drawing, pattern_size, corners, found);
      tools::draw_text(drawing, fmt::format("yaw   {:.2f}", ypr[0]), {40, 40}, {0, 0, 255});
      tools::draw_text(drawing, fmt::format("pitch {:.2f}", ypr[1]), {40, 80}, {0, 0, 255});
      tools::draw_text(drawing, fmt::format("roll  {:.2f}", ypr[2]), {40, 120}, {0, 0, 255});
      cv::resize(drawing, drawing, cv::Size(), 0.6, 0.6, cv::INTER_AREA);
      cv::imshow("Hand-eye samples - press any key", drawing);
      cv::waitKey(0);
    }

    if (!found) {
      fmt::print("[failure] {}: board not found\n", img_path.string());
      continue;
    }

    cv::Mat rvec, tvec;
    const bool pnp_ok = cv::solvePnP(
      object_points, corners, camera_matrix, distort_coeffs, rvec, tvec, false, cv::SOLVEPNP_IPPE);
    if (!pnp_ok) {
      fmt::print("[failure] {}: solvePnP failed\n", img_path.string());
      continue;
    }

    const Eigen::Matrix3d R_world2gimbal = R_gimbal2world.transpose();
    cv::Mat R_world2gimbal_cv;
    cv::eigen2cv(R_world2gimbal, R_world2gimbal_cv);
    cv::Mat t_world2gimbal = cv::Mat::zeros(3, 1, CV_64F);

    R_world2gimbal_list.emplace_back(R_world2gimbal_cv);
    t_world2gimbal_list.emplace_back(t_world2gimbal);
    rvecs_board2camera.emplace_back(rvec);
    tvecs_board2camera.emplace_back(tvec);

    cv::Mat R_gimbal2world_cv;
    cv::eigen2cv(R_gimbal2world, R_gimbal2world_cv);
    samples.push_back({R_gimbal2world_cv, R_world2gimbal_cv, rvec, tvec});

    ++valid_samples;
    fmt::print(
      "[success] {}  yaw={:.2f} pitch={:.2f} roll={:.2f}\n", img_path.string(), ypr[0], ypr[1],
      ypr[2]);
  }

  if (!no_display) cv::destroyAllWindows();

  if (valid_samples < 8) {
    fmt::print(
      "Need at least 8 valid samples for a meaningful first check; got {} valid / {} total.\n",
      valid_samples, total_files);
    return 2;
  }

  cv::Mat R_gimbal2camera, t_gimbal2camera;
  cv::Mat R_world2board, t_world2board;
  cv::calibrateRobotWorldHandEye(
    rvecs_board2camera, tvecs_board2camera, R_world2gimbal_list, t_world2gimbal_list,
    R_world2board, t_world2board, R_gimbal2camera, t_gimbal2camera);

  // PnP translations are in millimeters because the checker square is specified in mm.
  t_gimbal2camera /= 1e3;
  t_world2board /= 1e3;

  cv::Mat R_camera2gimbal, t_camera2gimbal;
  cv::Mat R_board2world, t_board2world;
  cv::transpose(R_gimbal2camera, R_camera2gimbal);
  cv::transpose(R_world2board, R_board2world);
  t_camera2gimbal = -R_camera2gimbal * t_gimbal2camera;
  t_board2world = -R_board2world * t_world2board;

  Eigen::Matrix3d R_camera2gimbal_eigen;
  Eigen::Vector3d t_camera2gimbal_eigen;
  Eigen::Matrix3d R_board2world_eigen;
  Eigen::Vector3d t_board2world_eigen;
  cv::cv2eigen(R_camera2gimbal, R_camera2gimbal_eigen);
  cv::cv2eigen(t_camera2gimbal, t_camera2gimbal_eigen);
  cv::cv2eigen(R_board2world, R_board2world_eigen);
  cv::cv2eigen(t_board2world, t_board2world_eigen);

  // Ideal OpenCV camera -> SP gimbal mapping:
  // camera +x(right)->gimbal -Y, +y(down)->gimbal -Z, +z(forward)->gimbal +X.
  const Eigen::Matrix3d R_camera2gimbal_ideal{
    {0, 0, 1},
    {-1, 0, 0},
    {0, -1, 0}};
  const Eigen::Matrix3d R_ideal_error =
    R_camera2gimbal_ideal.transpose() * R_camera2gimbal_eigen;
  const Eigen::Vector3d camera_error_ypr =
    tools::eulers(R_ideal_error, 2, 1, 0) * 180.0 / CV_PI;

  // Independent consistency check: the fixed board pose reconstructed from every sample
  // should be nearly constant in world coordinates.
  double trans_sq_sum = 0.0;
  double rot_sq_sum = 0.0;
  double max_trans_mm = 0.0;
  double max_rot_deg = 0.0;

  for (const auto & s : samples) {
    Eigen::Matrix3d R_g2w;
    Eigen::Matrix3d R_b2c;
    Eigen::Vector3d t_b2c_mm;
    cv::cv2eigen(s.R_gimbal2world, R_g2w);
    cv::Mat R_b2c_cv;
    cv::Rodrigues(s.rvec_board2camera, R_b2c_cv);
    cv::cv2eigen(R_b2c_cv, R_b2c);
    cv::cv2eigen(s.t_board2camera_mm, t_b2c_mm);
    const Eigen::Vector3d t_b2c_m = t_b2c_mm / 1000.0;

    const Eigen::Matrix3d R_b2w_i = R_g2w * R_camera2gimbal_eigen * R_b2c;
    const Eigen::Vector3d t_b2w_i =
      R_g2w * (R_camera2gimbal_eigen * t_b2c_m + t_camera2gimbal_eigen);

    const double trans_mm = (t_b2w_i - t_board2world_eigen).norm() * 1000.0;
    const double rot_deg = rotation_error_deg(R_board2world_eigen, R_b2w_i);
    trans_sq_sum += trans_mm * trans_mm;
    rot_sq_sum += rot_deg * rot_deg;
    max_trans_mm = std::max(max_trans_mm, trans_mm);
    max_rot_deg = std::max(max_rot_deg, rot_deg);
  }

  const double trans_rms_mm = std::sqrt(trans_sq_sum / samples.size());
  const double rot_rms_deg = std::sqrt(rot_sq_sum / samples.size());

  const double distance_m = std::hypot(t_board2world_eigen.x(), t_board2world_eigen.y());
  const Eigen::Vector3d board_ypr =
    tools::eulers(R_board2world_eigen, 2, 1, 0) * 180.0 / CV_PI;

  std::vector<double> R_camera2gimbal_data(
    R_camera2gimbal.begin<double>(), R_camera2gimbal.end<double>());
  std::vector<double> t_camera2gimbal_data(
    t_camera2gimbal.begin<double>(), t_camera2gimbal.end<double>());

  YAML::Emitter out;
  out << YAML::BeginMap;
  out << YAML::Key << "R_gimbal2imubody";
  out << YAML::Value << YAML::Flow << R_g2i_data;
  out << YAML::Key << "R_camera2gimbal";
  out << YAML::Value << YAML::Flow << R_camera2gimbal_data;
  out << YAML::Key << "t_camera2gimbal";
  out << YAML::Value << YAML::Flow << t_camera2gimbal_data;
  out << YAML::Key << "valid_samples" << YAML::Value << valid_samples;
  out << YAML::Key << "board_pose_translation_rms_mm" << YAML::Value << trans_rms_mm;
  out << YAML::Key << "board_pose_translation_max_mm" << YAML::Value << max_trans_mm;
  out << YAML::Key << "board_pose_rotation_rms_deg" << YAML::Value << rot_rms_deg;
  out << YAML::Key << "board_pose_rotation_max_deg" << YAML::Value << max_rot_deg;
  out << YAML::EndMap;

  fmt::print("\n===== Hand-eye result =====\n");
  fmt::print("valid samples: {}\n", valid_samples);
  fmt::print(
    "camera installation error vs ideal: yaw={:.3f} pitch={:.3f} roll={:.3f} deg\n",
    camera_error_ypr[0], camera_error_ypr[1], camera_error_ypr[2]);
  fmt::print("board horizontal distance from world origin: {:.4f} m\n", distance_m);
  fmt::print(
    "board ypr in world: yaw={:.3f} pitch={:.3f} roll={:.3f} deg\n", board_ypr[0],
    board_ypr[1], board_ypr[2]);
  fmt::print(
    "board-pose consistency: translation RMS={:.3f} mm, max={:.3f} mm; "
    "rotation RMS={:.3f} deg, max={:.3f} deg\n",
    trans_rms_mm, max_trans_mm, rot_rms_deg, max_rot_deg);
  fmt::print("{}\n", out.c_str());

  std::ofstream fout(output_path);
  if (!fout.is_open()) {
    fmt::print("Failed to save result to {}\n", output_path);
    return 3;
  }
  fout << out.c_str() << "\n";
  fmt::print("Saved to: {}\n", output_path);

  return 0;
}
