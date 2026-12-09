#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>

#include "serial/serial.h"
#include "tools/thread_safe_queue.hpp"

namespace io
{
// 数据包 ID（与电控 ai.h 保持一致）
constexpr uint8_t ID_MCU = 0xC4;  // MCU 数据包
constexpr uint8_t ID_REF = 0xA8;  // 裁判系统数据包
constexpr uint8_t ID_AI = 0xB5;   // AI 控制数据包

struct __attribute__((packed)) GimbalToVision
{
  uint8_t id = ID_MCU;
  uint8_t mode;  // 0: 空闲, 1: 自瞄, 2: 小符, 3: 大符
  float q[4];    // wxyz顺序
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;  // 子弹累计发送次数
  uint16_t crc16;
};

static_assert(sizeof(GimbalToVision) == 42);

struct __attribute__((packed)) RefereeToVision
{
  uint8_t id = ID_REF;
  uint16_t remain_hp;
  uint8_t game_progress;  // 低4位有效
  uint16_t stage_remain_time;
  uint16_t crc16;
};

static_assert(sizeof(RefereeToVision) == 8);

struct __attribute__((packed)) VisionToGimbal
{
  uint8_t id = ID_AI;
  uint8_t mode;  // 0: 不控制, 1: 控制云台但不开火，2: 控制云台且开火
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
  float vx = 0;  // X 方向速度
  float vy = 0;  // Y 方向速度
  float wz = 0;  // Z 方向角速度
  uint8_t reserved = 0;
  uint16_t crc16;
};

static_assert(sizeof(VisionToGimbal) == 41);

enum class GimbalMode
{
  IDLE,        // 空闲
  AUTO_AIM,    // 自瞄
  SMALL_BUFF,  // 小符
  BIG_BUFF     // 大符
};

struct GimbalState
{
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;
};

struct RefereeState
{
  uint16_t remain_hp = 0;
  uint8_t game_progress = 0;
  uint16_t stage_remain_time = 0;
};

class Gimbal
{
public:
  Gimbal(const std::string & config_path);

  ~Gimbal();

  GimbalMode mode() const;
  GimbalState state() const;
  RefereeState referee() const;
  std::string str(GimbalMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);

  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
    float pitch_acc);

  void send(io::VisionToGimbal VisionToGimbal);

private:
  serial::Serial serial_;

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  mutable std::mutex mutex_;

  GimbalToVision rx_data_;
  RefereeToVision rx_referee_;
  VisionToGimbal tx_data_;

  GimbalMode mode_ = GimbalMode::IDLE;
  GimbalState state_;
  RefereeState referee_state_;
  tools::ThreadSafeQueue<std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point>>
    queue_{1000};

  bool read(uint8_t * buffer, size_t size);
  void read_thread();
  void reconnect();
};

}  // namespace io

#endif  // IO__GIMBAL_HPP