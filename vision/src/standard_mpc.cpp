#include <atomic>
#include <chrono>
#include <opencv2/opencv.hpp>
#include <optional>
#include <thread>

#include "io/camera.hpp"
#include "io/dm_imu/dm_imu.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/multithread/commandgener.hpp"
#include "tasks/auto_aim/multithread/mt_detector.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#ifdef SP_ENABLE_AUTO_BUFF
#include "tasks/auto_buff/buff_aimer.hpp"
#include "tasks/auto_buff/buff_detector.hpp"
#include "tasks/auto_buff/buff_solver.hpp"
#include "tasks/auto_buff/buff_target.hpp"
#include "tasks/auto_buff/buff_type.hpp"
#endif
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"
#include "tools/thread_safe_queue.hpp"
#include "tools/yaml.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | | yaml配置文件路径 }";

using namespace std::chrono_literals;

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;
  tools::Plotter plotter;
  tools::Recorder recorder;

  auto runtime_yaml = tools::load(config_path);
  const bool enable_recording =
    runtime_yaml["enable_recording"] ? runtime_yaml["enable_recording"].as<bool>() : false;
  const double chassis_linear_speed_scale_mps =
    runtime_yaml["chassis_linear_speed_scale_mps"]
      ? runtime_yaml["chassis_linear_speed_scale_mps"].as<double>()
      : 3.0;

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

#ifdef SP_ENABLE_AUTO_BUFF
  auto_buff::Buff_Detector buff_detector(config_path);
  auto_buff::Solver buff_solver(config_path);
  auto_buff::SmallTarget buff_small_target;
  auto_buff::BigTarget buff_big_target;
  auto_buff::Aimer buff_aimer(config_path);
#endif

  cv::Mat img;
  Eigen::Quaterniond q;
  std::chrono::steady_clock::time_point t;

  std::atomic<bool> quit = false;

  std::atomic<io::GimbalMode> mode{io::GimbalMode::IDLE};
  auto last_mode{io::GimbalMode::IDLE};

  auto plan_thread = std::thread([&]() {
    auto next_wakeup = std::chrono::steady_clock::now();

    while (!quit) {
      next_wakeup += 10ms;
      if (!target_queue.empty() && mode.load() == io::GimbalMode::AUTO_AIM) {
        auto target = target_queue.front();
        auto gs = gimbal.state();
        auto plan = planner.plan(
          target, gs.bullet_speed,
          auto_aim::PlannerFeedback{gs.yaw, gs.yaw_vel, gs.pitch, gs.pitch_vel});

        gimbal.send(
          plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
          plan.pitch_acc);
      }
      /* 始终100 Hz唤醒；模式切换不再存在最长200 ms的额外等待。 */
      std::this_thread::sleep_until(next_wakeup);
    }
  });

  auto perf_t0 = std::chrono::steady_clock::now();
  uint32_t perf_frames = 0;
  double perf_detect_ms = 0.0;
  double perf_track_ms = 0.0;

  while (!exiter.exit()) {
    mode = gimbal.mode();

    if (last_mode != mode.load()) {
      tools::logger()->info("Switch to {}", gimbal.str(mode.load()));
      last_mode = mode.load();
    }

    camera.read(img, t);
    auto q = gimbal.q(t);
    auto gs = gimbal.state();
    if (enable_recording) recorder.record(img, q, t);
    solver.set_R_gimbal2world(q);

    /// 自瞄
    if (mode.load() == io::GimbalMode::AUTO_AIM) {
      const auto detect_t0 = std::chrono::steady_clock::now();
      auto armors = yolo.detect(img);
      const auto detect_t1 = std::chrono::steady_clock::now();

      const Eigen::Vector3d chassis_velocity_gimbal(
        gs.chassis_forward * chassis_linear_speed_scale_mps,
        gs.chassis_left * chassis_linear_speed_scale_mps, 0.0);
      const Eigen::Vector3d chassis_velocity_world =
        solver.R_gimbal2world() * chassis_velocity_gimbal;
      const Eigen::Vector2d ego_velocity_world = chassis_velocity_world.head<2>();
      
      auto targets = tracker.track(armors, t, true, ego_velocity_world);
      const auto track_t1 = std::chrono::steady_clock::now();
      if (!targets.empty())
        target_queue.push(targets.front());
      else
        target_queue.push(std::nullopt);

      ++perf_frames;
      perf_detect_ms += tools::delta_time(detect_t1, detect_t0) * 1000.0;
      perf_track_ms += tools::delta_time(track_t1, detect_t1) * 1000.0;
      const double perf_elapsed = tools::delta_time(track_t1, perf_t0);
      if (perf_elapsed >= 1.0) {
        const double frame_age_ms = tools::delta_time(track_t1, t) * 1000.0;
        tools::logger()->info(
          "[Runtime] fps={:.1f} detect={:.2f}ms track={:.2f}ms frame_age={:.2f}ms record={}",
          perf_frames / perf_elapsed, perf_detect_ms / perf_frames, perf_track_ms / perf_frames,
          frame_age_ms, enable_recording);
        perf_t0 = track_t1;
        perf_frames = 0;
        perf_detect_ms = 0.0;
        perf_track_ms = 0.0;
      }
    }

#ifdef SP_ENABLE_AUTO_BUFF
    /// 打符
    else if (mode.load() == io::GimbalMode::SMALL_BUFF || mode.load() == io::GimbalMode::BIG_BUFF) {
      buff_solver.set_R_gimbal2world(q);

      auto power_runes = buff_detector.detect(img);

      buff_solver.solve(power_runes);

      auto_aim::Plan buff_plan;
      if (mode.load() == io::GimbalMode::SMALL_BUFF) {
        buff_small_target.get_target(power_runes, t);
        auto target_copy = buff_small_target;
        buff_plan = buff_aimer.mpc_aim(target_copy, t, gs, true);
      } else if (mode.load() == io::GimbalMode::BIG_BUFF) {
        buff_big_target.get_target(power_runes, t);
        auto target_copy = buff_big_target;
        buff_plan = buff_aimer.mpc_aim(target_copy, t, gs, true);
      }
      gimbal.send(
        buff_plan.control, buff_plan.fire, buff_plan.yaw, buff_plan.yaw_vel, buff_plan.yaw_acc,
        buff_plan.pitch, buff_plan.pitch_vel, buff_plan.pitch_acc);

    }
#endif

    else
      gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  return 0;
}
