#include "gimbal.hpp"

#include <cmath>

#include "tools/crc.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{
Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto com_port = tools::read<std::string>(yaml, "com_port");
  if (yaml["serial_pose_latency_ms"])
    serial_pose_latency_ms_ = yaml["serial_pose_latency_ms"].as<double>();

  try {
    serial_.setPort(com_port);

    // USB CDC does not really depend on the UART baud rate, but setting a
    // conventional line coding avoids relying on the serial library default.
    serial_.setBaudrate(115200);

    // The serial library default read timeout is 0 ms. With a 250 Hz USB CDC
    // stream that makes normal gaps between packets look like read failures.
    // Give fixed-length reads enough time to collect a complete frame.
    auto timeout = serial::Timeout::simpleTimeout(20);
    serial_.setTimeout(timeout);

    serial_.open();
    serial_ready_ = true;
  } catch (const std::exception & e) {
    tools::logger()->error("[Gimbal] Failed to open serial: {}", e.what());
    exit(1);
  }

  thread_ = std::thread(&Gimbal::read_thread, this);

  queue_.pop();
  tools::logger()->info("[Gimbal] First q received.");
}

Gimbal::~Gimbal()
{
  quit_ = true;
  if (thread_.joinable()) thread_.join();
  std::lock_guard<std::mutex> tx_lock(tx_mutex_);
  serial_ready_ = false;
  serial_.close();
}

GimbalMode Gimbal::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string Gimbal::str(GimbalMode mode) const
{
  switch (mode) {
    case GimbalMode::IDLE:
      return "IDLE";
    case GimbalMode::AUTO_AIM:
      return "AUTO_AIM";
    case GimbalMode::SMALL_BUFF:
      return "SMALL_BUFF";
    case GimbalMode::BIG_BUFF:
      return "BIG_BUFF";
    default:
      return "INVALID";
  }
}

Eigen::Quaterniond Gimbal::q(std::chrono::steady_clock::time_point t)
{
  while (true) {
    auto [q_a, t_a] = queue_.pop();
    auto [q_b, t_b] = queue_.front();
    auto t_ab = tools::delta_time(t_a, t_b);
    if (t_ab <= 1e-6) {
      if (t <= t_b) return q_b;
      continue;
    }
    auto t_ac = tools::delta_time(t_a, t);
    auto k = t_ac / t_ab;
    Eigen::Quaterniond q_c = q_a.slerp(k, q_b).normalized();
    if (t < t_a) return q_c;
    if (!(t_a < t && t <= t_b)) continue;

    return q_c;
  }
}

void Gimbal::send(io::VisionToGimbal VisionToGimbal)
{
  std::lock_guard<std::mutex> tx_lock(tx_mutex_);
  if (!serial_ready_) return;
  tx_data_.mode = VisionToGimbal.mode;
  tx_data_.yaw = VisionToGimbal.yaw;
  tx_data_.yaw_vel = VisionToGimbal.yaw_vel;
  tx_data_.yaw_acc = VisionToGimbal.yaw_acc;
  tx_data_.pitch = VisionToGimbal.pitch;
  tx_data_.pitch_vel = VisionToGimbal.pitch_vel;
  tx_data_.pitch_acc = VisionToGimbal.pitch_acc;
  tx_data_.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_) - sizeof(tx_data_.crc16));

  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_));
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
  }
}

void Gimbal::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc)
{
  std::lock_guard<std::mutex> tx_lock(tx_mutex_);
  if (!serial_ready_) return;
  tx_data_.mode = control ? (fire ? 2 : 1) : 0;
  tx_data_.yaw = yaw;
  tx_data_.yaw_vel = yaw_vel;
  tx_data_.yaw_acc = yaw_acc;
  tx_data_.pitch = pitch;
  tx_data_.pitch_vel = pitch_vel;
  tx_data_.pitch_acc = pitch_acc;
  tx_data_.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_) - sizeof(tx_data_.crc16));

  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_));
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
  }
}

bool Gimbal::read(uint8_t * buffer, size_t size)
{
  try {
    return serial_.read(buffer, size) == size;
  } catch (const std::exception & e) {
    // tools::logger()->warn("[Gimbal] Failed to read serial: {}", e.what());
    return false;
  }
}

void Gimbal::read_thread()
{
  tools::logger()->info("[Gimbal] read_thread started.");

  // Parse the serial stream byte-by-byte only for the two-byte header, then
  // read the rest of the fixed-size packet. This is robust to arbitrary USB
  // CDC packet boundaries and to a one-byte stream misalignment.
  bool saw_s = false;
  auto last_valid_frame = std::chrono::steady_clock::now();

  while (!quit_) {
    uint8_t byte = 0;

    if (!read(&byte, 1)) {
      // A timeout is normal between USB packets. Reconnect only when no valid
      // SP frame has arrived for a meaningful amount of time.
      const auto now = std::chrono::steady_clock::now();
      if (now - last_valid_frame > std::chrono::milliseconds(500)) {
        tools::logger()->warn("[Gimbal] No valid frame for 500 ms, reconnecting serial...");
        reconnect();
        last_valid_frame = std::chrono::steady_clock::now();
        saw_s = false;
      }
      continue;
    }

    if (!saw_s) {
      saw_s = (byte == static_cast<uint8_t>('S'));
      continue;
    }

    if (byte != static_cast<uint8_t>('P')) {
      // Preserve an overlapping 'S' so a sequence such as "SSP" can still
      // resynchronize correctly.
      saw_s = (byte == static_cast<uint8_t>('S'));
      continue;
    }

    saw_s = false;
    rx_data_.head[0] = 'S';
    rx_data_.head[1] = 'P';

    if (!read(
          reinterpret_cast<uint8_t *>(&rx_data_) + sizeof(rx_data_.head),
          sizeof(rx_data_) - sizeof(rx_data_.head))) {
      // A partial frame may already have been consumed. Do not treat this as
      // a disconnect; resume header scanning and resynchronize on the next SP.
      continue;
    }

    if (!tools::check_crc16(reinterpret_cast<uint8_t *>(&rx_data_), sizeof(rx_data_))) {
      tools::logger()->debug("[Gimbal] CRC16 check failed.");
      continue;
    }

    const auto receive_time = std::chrono::steady_clock::now();
    const auto sample_time = map_sample_time(rx_data_.sample_ms, receive_time);
    last_valid_frame = receive_time;

    Eigen::Quaterniond q(rx_data_.q[0], rx_data_.q[1], rx_data_.q[2], rx_data_.q[3]);
    const double q_norm = q.norm();
    if (!std::isfinite(q_norm) || q_norm < 1e-6) {
      tools::logger()->warn("[Gimbal] Invalid quaternion received.");
      continue;
    }
    q.normalize();
    queue_.push({q, sample_time});

    std::lock_guard<std::mutex> lock(mutex_);

    state_.yaw = rx_data_.yaw;
    state_.yaw_vel = rx_data_.yaw_vel;
    state_.pitch = rx_data_.pitch;
    state_.pitch_vel = rx_data_.pitch_vel;
    state_.bullet_speed = rx_data_.bullet_speed;
    state_.bullet_count = rx_data_.bullet_count;
    state_.sample_seq = rx_data_.sample_seq;
    state_.sample_ms = rx_data_.sample_ms;
    state_.chassis_forward = rx_data_.chassis_forward;
    state_.chassis_left = rx_data_.chassis_left;
    state_.chassis_wz = rx_data_.chassis_wz;
    state_.sample_time = sample_time;

    switch (rx_data_.mode) {
      case 0:
        mode_ = GimbalMode::IDLE;
        break;
      case 1:
        mode_ = GimbalMode::AUTO_AIM;
        break;
      case 2:
        mode_ = GimbalMode::SMALL_BUFF;
        break;
      case 3:
        mode_ = GimbalMode::BIG_BUFF;
        break;
      default:
        mode_ = GimbalMode::IDLE;
        tools::logger()->warn("[Gimbal] Invalid mode: {}", rx_data_.mode);
        break;
    }
  }

  tools::logger()->info("[Gimbal] read_thread stopped.");
}

std::chrono::steady_clock::time_point Gimbal::map_sample_time(
  uint32_t sample_ms, std::chrono::steady_clock::time_point receive_time)
{
  const auto receive_estimate = receive_time -
                                std::chrono::microseconds(
                                  static_cast<int64_t>(serial_pose_latency_ms_ * 1000.0));
  if (!sample_clock_synced_) {
    sample_clock_synced_ = true;
    last_sample_ms_ = sample_ms;
    mapped_sample_time_ = receive_estimate;
    return mapped_sample_time_;
  }

  const uint32_t delta_ms = sample_ms - last_sample_ms_;
  last_sample_ms_ = sample_ms;
  if (delta_ms > 100u) {
    mapped_sample_time_ = receive_estimate;
    return mapped_sample_time_;
  }

  mapped_sample_time_ += std::chrono::milliseconds(delta_ms);
  const auto error = receive_estimate - mapped_sample_time_;
  if (std::chrono::duration_cast<std::chrono::milliseconds>(error).count() > 20 ||
      std::chrono::duration_cast<std::chrono::milliseconds>(error).count() < -20) {
    mapped_sample_time_ = receive_estimate;
  } else {
    /* 慢速校正两块时钟的漂移，同时保留C板原始采样间隔，抑制USB成包抖动。 */
    mapped_sample_time_ += error / 50;
  }
  return mapped_sample_time_;
}

void Gimbal::reconnect()
{
  int max_retry_count = 10;
  for (int i = 0; i < max_retry_count && !quit_; ++i) {
    tools::logger()->warn("[Gimbal] Reconnecting serial, attempt {}/{}...", i + 1, max_retry_count);
    try {
      {
        std::lock_guard<std::mutex> tx_lock(tx_mutex_);
        serial_ready_ = false;
        serial_.close();
      }
      std::this_thread::sleep_for(std::chrono::seconds(1));
    } catch (...) {
    }

    try {
      {
        std::lock_guard<std::mutex> tx_lock(tx_mutex_);
        serial_.open();  // 尝试重新打开
        serial_ready_ = true;
      }
      queue_.clear();
      sample_clock_synced_ = false;
      tools::logger()->info("[Gimbal] Reconnected serial successfully.");
      break;
    } catch (const std::exception & e) {
      tools::logger()->warn("[Gimbal] Reconnect failed: {}", e.what());
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
}

}  // namespace io
