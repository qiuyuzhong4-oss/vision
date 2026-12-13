#include "gimbal.hpp"

#include "src/component/crc.hpp"
#include "src/component/logger.hpp"
#include "src/component/math_tools.hpp"
#include "src/component/yaml.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <vector>

namespace device
{
Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = component::load(config_path);
  auto com_port = component::read<std::string>(yaml, "com_port");
  auto baudrate = component::read<int>(yaml, "baudrate");

  try {
    serial_.setPort(com_port);
    serial_.setBaudrate(baudrate);
    serial_.setTimeout(serial::Timeout::max(), 100, 0, 100, 0);
    serial_.open();
    component::logger()->info("[Gimbal] Serial port {} opened at {} baud", com_port, baudrate);
  } catch (const std::exception & e) {
    component::logger()->error("[Gimbal] Failed to open serial: {}", e.what());
    exit(1);
  }

  thread_ = std::thread(&Gimbal::read_thread, this);

  queue_.pop();
  component::logger()->info("[Gimbal] First q received.");
}

Gimbal::~Gimbal()
{
  quit_ = true;
  if (thread_.joinable()) thread_.join();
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
    auto t_ab = component::delta_time(t_a, t_b);
    auto t_ac = component::delta_time(t_a, t);
    auto k = t_ac / t_ab;
    Eigen::Quaterniond q_c = q_a.slerp(k, q_b).normalized();
    if (t < t_a) return q_c;
    if (!(t_a < t && t <= t_b)) continue;

    return q_c;
  }
}

void Gimbal::send(device::VisionToGimbal VisionToGimbal)
{
  tx_data_.mode = VisionToGimbal.mode;
  tx_data_.yaw = VisionToGimbal.yaw;
  tx_data_.yaw_vel = VisionToGimbal.yaw_vel;
  tx_data_.yaw_acc = VisionToGimbal.yaw_acc;
  tx_data_.pitch = VisionToGimbal.pitch;
  tx_data_.pitch_vel = VisionToGimbal.pitch_vel;
  tx_data_.pitch_acc = VisionToGimbal.pitch_acc;
  tx_data_.crc16 = component::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_) - sizeof(tx_data_.crc16));

  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_));
  } catch (const std::exception & e) {
    component::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
  }
}

void Gimbal::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc)
{
  tx_data_.mode = control ? (fire ? 2 : 1) : 0;
  tx_data_.yaw = yaw;
  tx_data_.yaw_vel = yaw_vel;
  tx_data_.yaw_acc = yaw_acc;
  tx_data_.pitch = pitch;
  tx_data_.pitch_vel = pitch_vel;
  tx_data_.pitch_acc = pitch_acc;
  tx_data_.crc16 = component::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_) - sizeof(tx_data_.crc16));

  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_));
  } catch (const std::exception & e) {
    component::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
  }
}

bool Gimbal::read(uint8_t * buffer, size_t size)
{
  try {
    return serial_.read(buffer, size) == size;
  } catch (const std::exception & e) {
    // component::logger()->warn("[Gimbal] Failed to read serial: {}", e.what());
    return false;
  }
}

void Gimbal::read_thread()
{
  component::logger()->info("[Gimbal] read_thread started.");
  int error_count = 0;
  uint8_t byte = 0;
  int total_bytes_read = 0;
  int valid_packets = 0;
  std::vector<uint8_t> rx_buffer;
  constexpr uint8_t kMaxPayloadSize = 64;
  constexpr uint8_t kQuaternionCommand = 0x74;
  constexpr size_t kQuaternionPayloadSize = 1 + 4 * sizeof(float);
  constexpr std::array<uint8_t, 2> kHeader{'M', 'R'};

  while (!quit_) {
    if (error_count > 5000) {
      error_count = 0;
      component::logger()->warn("[Gimbal] Too many errors (read {} bytes, {} valid packets), attempting to reconnect...",
                                total_bytes_read, valid_packets);
      reconnect();
      continue;
    }

    if (!read(&byte, 1)) {
      error_count++;
      continue;
    }

    error_count = 0;
    total_bytes_read++;
    rx_buffer.push_back(byte);

    // mrlink frame: 'M' 'R' length command payload CRC16-le.
    while (true) {
      auto header = std::search(rx_buffer.begin(), rx_buffer.end(), kHeader.begin(), kHeader.end());
      if (header == rx_buffer.end()) {
        const bool keep_m = !rx_buffer.empty() && rx_buffer.back() == 'M';
        rx_buffer.clear();
        if (keep_m) rx_buffer.push_back('M');
        break;
      }
      if (header != rx_buffer.begin()) rx_buffer.erase(rx_buffer.begin(), header);
      if (rx_buffer.size() < 3) break;

      const uint8_t payload_size = rx_buffer[2];
      if (payload_size > kMaxPayloadSize) {
        rx_buffer.erase(rx_buffer.begin());
        continue;
      }
      const size_t frame_size = 2 + 1 + 1 + payload_size + 2;
      if (rx_buffer.size() < frame_size) break;

      const uint16_t calculated_crc = component::get_crc16(rx_buffer.data(), frame_size - 2);
      const uint16_t received_crc = static_cast<uint16_t>(rx_buffer[frame_size - 2]) |
                                    (static_cast<uint16_t>(rx_buffer[frame_size - 1]) << 8);
      if (calculated_crc != received_crc) {
        if (valid_packets < 5) {
          component::logger()->warn("[Gimbal] mrlink CRC mismatch, resynchronizing");
        }
        rx_buffer.erase(rx_buffer.begin());
        continue;
      }

      const uint8_t command = rx_buffer[3];
      if (command == kQuaternionCommand) {
        if (payload_size < kQuaternionPayloadSize) {
          component::logger()->warn("[Gimbal] mrlink command 0x74 payload too short: {} bytes", payload_size);
        } else {
          const uint8_t mode = rx_buffer[4];
          std::array<float, 4> q_values{};
          std::memcpy(q_values.data(), rx_buffer.data() + 5, sizeof(q_values));
          const float q_norm = q_values[0] * q_values[0] + q_values[1] * q_values[1] +
                               q_values[2] * q_values[2] + q_values[3] * q_values[3];

          if (mode > 3) {
            component::logger()->warn("[Gimbal] mrlink command 0x74 has invalid mode {}", mode);
          } else if (q_norm < 0.9f || q_norm > 1.1f) {
            if (valid_packets < 10) {
              component::logger()->warn("[Gimbal] Invalid quaternion norm {:.3f}, skipping packet", q_norm);
            }
          } else {
            const auto t = std::chrono::steady_clock::now();
            Eigen::Quaterniond q(q_values[0], q_values[1], q_values[2], q_values[3]);
            queue_.push({q.normalized(), t});
            valid_packets++;
            if (valid_packets <= 5) {
              component::logger()->info(
                "[Gimbal] mrlink 0x74 packet #{}: mode={}, q=[{:.3f},{:.3f},{:.3f},{:.3f}]",
                valid_packets, mode, q_values[0], q_values[1], q_values[2], q_values[3]);
            } else if (valid_packets % 100 == 0) {
              component::logger()->info("[Gimbal] Received {} valid quaternion packets", valid_packets);
            }

            std::lock_guard<std::mutex> lock(mutex_);
            mode_ = static_cast<GimbalMode>(mode);
          }
        }
      }

      rx_buffer.erase(rx_buffer.begin(), rx_buffer.begin() + frame_size);
    }

    if (rx_buffer.size() > 2 + 1 + 1 + kMaxPayloadSize + 2) {
      rx_buffer.erase(rx_buffer.begin(), rx_buffer.end() - (2 + 1 + 1 + kMaxPayloadSize + 2));
    }
  }

  component::logger()->info("[Gimbal] read_thread stopped.");
}

void Gimbal::reconnect()
{
  int max_retry_count = 10;
  for (int i = 0; i < max_retry_count && !quit_; ++i) {
    component::logger()->warn("[Gimbal] Reconnecting serial, attempt {}/{}...", i + 1, max_retry_count);
    try {
      serial_.close();
      std::this_thread::sleep_for(std::chrono::seconds(1));
    } catch (...) {
    }

    try {
      serial_.open();  // 尝试重新打开
      queue_.clear();
      component::logger()->info("[Gimbal] Reconnected serial successfully.");
      break;
    } catch (const std::exception & e) {
      component::logger()->warn("[Gimbal] Reconnect failed: {}", e.what());
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
}

}  // namespace device
