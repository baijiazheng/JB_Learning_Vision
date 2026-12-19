#include <chrono>
#include <thread>

#include "io/gimbal/gimbal.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  std::string config_path = "configs/standard3.yaml";

  if (argc > 1) {
    config_path = argv[1];
  }

  tools::Exiter exiter;

  io::Gimbal gimbal(config_path);

  while (!exiter.exit()) {
    auto timestamp = std::chrono::steady_clock::now();

    // 从C板上传的 WXYZ 四元数获取当前姿态
    Eigen::Quaterniond q = gimbal.q(timestamp);

    // 转换为 ZYX，也就是 Yaw / Pitch / Roll
    Eigen::Vector3d eulers = tools::eulers(q, 2, 1, 0) * 57.295779513;

    // C板同时上传的云台状态
    auto state = gimbal.state();

    tools::logger()->info(
      "Q[wxyz] {:.5f} {:.5f} {:.5f} {:.5f} | "
      "Yaw {:.2f} Pitch {:.2f} Roll {:.2f} deg | "
      "raw_yaw {:.2f} raw_pitch {:.2f} deg | "
      "yaw_vel {:.3f} pitch_vel {:.3f} | "
      "bullet {:.2f}",
      q.w(),
      q.x(),
      q.y(),
      q.z(),
      eulers[0],
      eulers[1],
      eulers[2],
      state.yaw * 57.295779513,
      state.pitch * 57.295779513,
      state.yaw_vel,
      state.pitch_vel,
      state.bullet_speed);

    std::this_thread::sleep_for(20ms);
  }

  return 0;
}