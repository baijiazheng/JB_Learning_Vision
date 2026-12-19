#include <chrono>
#include <cstdio>
#include <opencv2/opencv.hpp>

#include "io/camera.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"

using Clock = std::chrono::steady_clock;

const std::string keys =
  "{help h usage ? | | show help }"
  "{@config-path | configs/standard3.yaml | yaml config path }";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  const auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;
  io::Camera camera(config_path);
  auto_aim::YOLO detector(config_path, true);

  cv::Mat img;
  Clock::time_point captured_at;
  auto window_begin = Clock::now();
  auto total_begin = window_begin;
  std::size_t window_frames = 0;
  std::size_t total_frames = 0;
  std::size_t total_armors = 0;

  while (!exiter.exit()) {
    camera.read(img, captured_at);
    const auto armors = detector.detect(img);
    const auto key = cv::waitKey(1);
    if (key == 'q' || key == 27) break;
    total_armors += armors.size();
    ++window_frames;
    ++total_frames;

    const auto now = Clock::now();
    const double window_s = std::chrono::duration<double>(now - window_begin).count();
    if (window_s >= 2.0) {
      const double total_s = std::chrono::duration<double>(now - total_begin).count();
      std::printf(
        "[TRT BENCH] window %.1f FPS | average %.1f FPS | frames %zu | armors %zu | image %dx%d\n",
        window_frames / window_s, total_frames / total_s, total_frames, total_armors, img.cols, img.rows);
      std::fflush(stdout);
      window_frames = 0;
      window_begin = now;
    }
  }
  return 0;
}
