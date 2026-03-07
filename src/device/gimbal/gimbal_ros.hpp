#ifndef DEVICE__GIMBAL_ROS_HPP
#define DEVICE__GIMBAL_ROS_HPP

#ifdef USE_ROS2

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rm_msgs/msg/data_aim.hpp"
#include "rm_msgs/msg/data_mcu.hpp"
#include "src/component/thread_safe_queue.hpp"
#include "src/device/gimbal/gimbal.hpp"

namespace device
{

class GimbalROS
{
public:
  GimbalROS(const std::string & config_path, std::shared_ptr<rclcpp::Node> node);

  ~GimbalROS();

  GimbalMode mode() const;
  GimbalState state() const;
  std::string str(GimbalMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);

  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
    float pitch_acc);

private:
  std::shared_ptr<rclcpp::Node> node_;

  rclcpp::Publisher<rm_msgs::msg::DataAim>::SharedPtr aim_pub_;
  rclcpp::Subscription<rm_msgs::msg::DataMCU>::SharedPtr mcu_sub_;

  mutable std::mutex mutex_;

  GimbalMode mode_ = GimbalMode::IDLE;
  GimbalState state_;
  component::ThreadSafeQueue<std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point>>
    queue_{1000};

  void mcu_callback(const rm_msgs::msg::DataMCU::SharedPtr msg);
};

}  // namespace device

#endif  // USE_ROS2

#endif  // DEVICE__GIMBAL_ROS_HPP
