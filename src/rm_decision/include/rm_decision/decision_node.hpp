#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rm_msgs/msg/data_mcu.hpp>
#include <rm_msgs/msg/data_ref.hpp>
#include <rm_msgs/msg/data_ai.hpp>
#include <rm_msgs/msg/data_aim.hpp>
#include <rm_msgs/msg/nav_goal.hpp>
#include <rm_msgs/msg/nav_status.hpp>
#include <rm_msgs/msg/chassis_mode.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <atomic>
#include <mutex>

namespace rm_decision
{

/**
 * @brief 决策节点 - 系统核心控制器
 *
 * 功能：
 * 1. 接收 MCU 状态和裁判系统数据
 * 2. 接收视觉自瞄控制指令
 * 3. 接收导航状态反馈
 * 4. 控制导航目标和底盘模式
 * 5. 综合所有信息生成最终控制指令发送给下位机
 */
class DecisionNode : public rclcpp::Node
{
public:
  explicit DecisionNode(const rclcpp::NodeOptions &options);
  ~DecisionNode() override;

private:
  // 回调函数
  void data_mcu_callback(const rm_msgs::msg::DataMCU::SharedPtr msg);
  void data_ref_callback(const rm_msgs::msg::DataRef::SharedPtr msg);
  void data_aim_callback(const rm_msgs::msg::DataAim::SharedPtr msg);
  void nav_status_callback(const rm_msgs::msg::NavStatus::SharedPtr msg);
  void current_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void cmd_vel_move_callback(const geometry_msgs::msg::Twist::SharedPtr msg);

  // 定时器回调
  void control_timer_callback();

  // 决策逻辑
  void make_decision();
  void send_control_command();

  // 订阅者
  rclcpp::Subscription<rm_msgs::msg::DataMCU>::SharedPtr data_mcu_sub_;
  rclcpp::Subscription<rm_msgs::msg::DataRef>::SharedPtr data_ref_sub_;
  rclcpp::Subscription<rm_msgs::msg::DataAim>::SharedPtr data_aim_sub_;
  rclcpp::Subscription<rm_msgs::msg::NavStatus>::SharedPtr nav_status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr current_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_move_sub_;

  // 发布者
  rclcpp::Publisher<rm_msgs::msg::DataAI>::SharedPtr data_ai_pub_;
  rclcpp::Publisher<rm_msgs::msg::NavGoal>::SharedPtr nav_goal_pub_;

  // 定时器
  rclcpp::TimerBase::SharedPtr control_timer_;

  // 状态数据
  std::mutex mutex_;
  rm_msgs::msg::DataMCU latest_mcu_data_;
  rm_msgs::msg::DataRef latest_ref_data_;
  rm_msgs::msg::DataAim latest_aim_data_;
  rm_msgs::msg::NavStatus latest_nav_status_;
  geometry_msgs::msg::PoseStamped current_pose_;
  geometry_msgs::msg::Twist latest_cmd_vel_;

  // 控制状态
  std::atomic<bool> has_mcu_data_{false};
  std::atomic<bool> has_aim_data_{false};
  std::atomic<bool> has_nav_data_{false};
  std::atomic<uint8_t> chassis_mode_{0};  // 底盘模式
  std::atomic<bool> enable_aim_{false};   // 是否启用自瞄
};

}  // namespace rm_decision
