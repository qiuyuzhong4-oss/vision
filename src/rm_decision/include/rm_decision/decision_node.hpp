#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rm_msgs/msg/data_mcu.hpp>
#include <rm_msgs/msg/data_ref.hpp>
#include <rm_msgs/msg/data_ai.hpp>
#include <rm_msgs/msg/data_aim.hpp>
#include <rm_msgs/msg/nav_goal.hpp>
#include <rm_msgs/msg/nav_status.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <atomic>
#include <mutex>
#include <random>
#include <chrono>

namespace rm_decision
{

// 决策状态机
enum class State : uint8_t
{
  IDLE,             // 等待比赛开始 (game_progress 0~3)
  GO_POINT1,        // 前往1号点
  GO_POINT2,        // 前往2号点
  GO_GAIN,          // 前往增益点
  HOLD_GAIN,        // 占领增益点 (陀螺 + search/自瞄)
  PATROL,           // 增益点附近巡逻 (无目标时随机移动)
  RETREAT_TO_2,     // 低血量撤退: 增益点 → 2号点
  RETREAT_TO_1,     // 低血量撤退: 2号点 → 1号点
  RETREAT_HOME,     // 低血量撤退: 1号点 → 家
  HEALING,          // 在家补血
  MATCH_END,        // 比赛结束
};

// 导航点坐标
struct Waypoint {
  float x, y, angle;
};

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
  void cmd_vel_move_callback(const geometry_msgs::msg::Twist::SharedPtr msg);
  // 定时器回调
  void control_timer_callback();

  // 决策逻辑
  void make_decision();
  void send_control_command();

  // 辅助函数
  void send_nav_goal(const Waypoint &wp, uint8_t mode, float max_speed, float tolerance);
  Waypoint random_patrol_point();

  // 订阅者
  rclcpp::Subscription<rm_msgs::msg::DataMCU>::SharedPtr data_mcu_sub_;
  rclcpp::Subscription<rm_msgs::msg::DataRef>::SharedPtr data_ref_sub_;
  rclcpp::Subscription<rm_msgs::msg::DataAim>::SharedPtr data_aim_sub_;
  rclcpp::Subscription<rm_msgs::msg::NavStatus>::SharedPtr nav_status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_move_sub_;

  // 发布者
  rclcpp::Publisher<rm_msgs::msg::DataAI>::SharedPtr data_ai_pub_;
  rclcpp::Publisher<rm_msgs::msg::NavGoal>::SharedPtr nav_goal_pub_;

  // 定时器
  rclcpp::TimerBase::SharedPtr control_timer_;

  // 状态数据 (mutex保护)
  std::mutex mutex_;
  rm_msgs::msg::DataMCU latest_mcu_data_;
  rm_msgs::msg::DataRef latest_ref_data_;
  rm_msgs::msg::DataAim latest_aim_data_;
  rm_msgs::msg::NavStatus latest_nav_status_;
  geometry_msgs::msg::Twist latest_cmd_vel_;

  // 原子状态标志
  std::atomic<bool> has_mcu_data_{false};
  std::atomic<bool> has_aim_data_{false};
  std::atomic<bool> has_nav_data_{false};

  // 决策状态机
  State state_{State::IDLE};
  bool nav_goal_sent_{false};          // 当前状态的导航目标是否已发送
  bool aim_target_found_{false};       // 自瞄是否发现目标
  bool enable_rotor_{false};           // 底盘小陀螺
  bool enable_search_{false};          // 云台搜索模式
  bool enable_aim_{false};             // 启用自瞄转发

  // 自瞄延时控制
  rclcpp::Time aim_lost_time_;         // 自瞄丢失目标的时间
  bool aim_transition_active_{false};  // 自瞄→search过渡中
  static constexpr double AIM_TRANSITION_DELAY = 1.0;  // 1秒过渡延时

  // 血量阈值
  static constexpr uint16_t HP_RETREAT_THRESHOLD = 200;
  static constexpr uint16_t HP_HEALED_THRESHOLD = 350;

  // 导航点
  Waypoint wp_home_;
  Waypoint wp_point1_;
  Waypoint wp_point2_;
  Waypoint wp_gain_;

  // 巡逻随机数
  std::mt19937 rng_;
  std::uniform_real_distribution<float> patrol_dist_{-0.5f, 0.5f};

  // 导航速度参数
  float nav_max_speed_{2.0f};
  float nav_tolerance_{0.5f};
};

}  // namespace rm_decision
