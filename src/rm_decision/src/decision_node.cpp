#include "rm_decision/decision_node.hpp"

namespace rm_decision
{

DecisionNode::DecisionNode(const rclcpp::NodeOptions &options)
  : Node("rm_decision", options)
{
  // 声明参数
  this->declare_parameter("control_frequency", 50.0);  // 控制频率 50Hz
  this->declare_parameter("enable_aim", true);         // 默认启用自瞄
  this->declare_parameter("chassis_mode", 0);          // 默认手动模式

  auto control_freq = this->get_parameter("control_frequency").as_double();
  enable_aim_ = this->get_parameter("enable_aim").as_bool();
  chassis_mode_ = this->get_parameter("chassis_mode").as_int();

  // 创建订阅者
  data_mcu_sub_ = this->create_subscription<rm_msgs::msg::DataMCU>(
    "/data_mcu", 10,
    std::bind(&DecisionNode::data_mcu_callback, this, std::placeholders::_1));

  data_ref_sub_ = this->create_subscription<rm_msgs::msg::DataRef>(
    "/data_ref", 10,
    std::bind(&DecisionNode::data_ref_callback, this, std::placeholders::_1));

  data_aim_sub_ = this->create_subscription<rm_msgs::msg::DataAim>(
    "/vision/aim", 10,
    std::bind(&DecisionNode::data_aim_callback, this, std::placeholders::_1));

  nav_status_sub_ = this->create_subscription<rm_msgs::msg::NavStatus>(
    "/nav_status", 10,
    std::bind(&DecisionNode::nav_status_callback, this, std::placeholders::_1));

  current_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/current_pose", 10,
    std::bind(&DecisionNode::current_pose_callback, this, std::placeholders::_1));

  cmd_vel_move_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel_move", 10,
    std::bind(&DecisionNode::cmd_vel_move_callback, this, std::placeholders::_1));

  // 创建发布者
  data_ai_pub_ = this->create_publisher<rm_msgs::msg::DataAI>("/data_ai", 10);
  nav_goal_pub_ = this->create_publisher<rm_msgs::msg::NavGoal>("/nav_goal", 10);

  // 创建控制定时器
  auto period = std::chrono::duration<double>(1.0 / control_freq);
  control_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(period),
    std::bind(&DecisionNode::control_timer_callback, this));

  RCLCPP_INFO(this->get_logger(), "========================================");
  RCLCPP_INFO(this->get_logger(), "Decision Node 启动");
  RCLCPP_INFO(this->get_logger(), "  控制频率: %.1f Hz", control_freq);
  RCLCPP_INFO(this->get_logger(), "  自瞄启用: %s", enable_aim_ ? "是" : "否");
  RCLCPP_INFO(this->get_logger(), "  底盘模式: %d", chassis_mode_.load());
  RCLCPP_INFO(this->get_logger(), "========================================");
  RCLCPP_INFO(this->get_logger(), "话题配置:");
  RCLCPP_INFO(this->get_logger(), "  订阅: /data_mcu (MCU状态)");
  RCLCPP_INFO(this->get_logger(), "  订阅: /data_ref (裁判系统)");
  RCLCPP_INFO(this->get_logger(), "  订阅: /vision/aim (视觉自瞄)");
  RCLCPP_INFO(this->get_logger(), "  订阅: /nav_status (导航状态)");
  RCLCPP_INFO(this->get_logger(), "  订阅: /current_pose (当前位置)");
  RCLCPP_INFO(this->get_logger(), "  订阅: /cmd_vel_move (底盘速度)");
  RCLCPP_INFO(this->get_logger(), "  发布: /data_ai (综合控制指令)");
  RCLCPP_INFO(this->get_logger(), "  发布: /nav_goal (导航目标)");
  RCLCPP_INFO(this->get_logger(), "========================================");
}

DecisionNode::~DecisionNode()
{
  RCLCPP_INFO(this->get_logger(), "Decision Node 关闭");
}

void DecisionNode::data_mcu_callback(const rm_msgs::msg::DataMCU::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_mcu_data_ = *msg;
  has_mcu_data_ = true;
}

void DecisionNode::data_ref_callback(const rm_msgs::msg::DataRef::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_ref_data_ = *msg;
}

void DecisionNode::data_aim_callback(const rm_msgs::msg::DataAim::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_aim_data_ = *msg;
  has_aim_data_ = true;
}

void DecisionNode::nav_status_callback(const rm_msgs::msg::NavStatus::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_nav_status_ = *msg;
  has_nav_data_ = true;
}

void DecisionNode::current_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  current_pose_ = *msg;
}

void DecisionNode::cmd_vel_move_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_cmd_vel_ = *msg;
}

void DecisionNode::control_timer_callback()
{
  // 检查是否有必要的数据
  if (!has_mcu_data_) {
    return;
  }

  // 执行决策逻辑
  make_decision();

  // 发送控制指令
  send_control_command();
}

void DecisionNode::make_decision()
{
  // 这里实现决策逻辑
  // 示例：根据裁判系统数据、导航状态等做决策

  // 示例决策逻辑：
  // 1. 如果导航到达目标，切换到自瞄模式
  // 2. 如果血量低，切换到防御模式
  // 3. 根据比赛阶段调整策略

  std::lock_guard<std::mutex> lock(mutex_);

  // 示例：根据导航状态决定是否启用自瞄
  if (has_nav_data_ && latest_nav_status_.status == 2) {  // 到达目标
    enable_aim_ = true;
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "导航到达目标，启用自瞄");
  }
}

void DecisionNode::send_control_command()
{
  std::lock_guard<std::mutex> lock(mutex_);

  auto data_ai_msg = rm_msgs::msg::DataAI();

  // 1. 云台控制：优先使用视觉自瞄数据
  if (enable_aim_ && has_aim_data_) {
    // 使用视觉自瞄控制
    data_ai_msg.mode = latest_aim_data_.mode;
    data_ai_msg.yaw = latest_aim_data_.yaw;
    data_ai_msg.yaw_vel = latest_aim_data_.yaw_vel;
    data_ai_msg.yaw_acc = latest_aim_data_.yaw_acc;
    data_ai_msg.pitch = latest_aim_data_.pitch;
    data_ai_msg.pitch_vel = latest_aim_data_.pitch_vel;
    data_ai_msg.pitch_acc = latest_aim_data_.pitch_acc;
  } else {
    // 不控制云台
    data_ai_msg.mode = 0;
    data_ai_msg.yaw = 0.0f;
    data_ai_msg.yaw_vel = 0.0f;
    data_ai_msg.yaw_acc = 0.0f;
    data_ai_msg.pitch = 0.0f;
    data_ai_msg.pitch_vel = 0.0f;
    data_ai_msg.pitch_acc = 0.0f;
  }

  // 2. 底盘控制：使用 rm_simple_move 输出的 /cmd_vel_move
  data_ai_msg.vx = static_cast<float>(latest_cmd_vel_.linear.x);
  data_ai_msg.vy = static_cast<float>(latest_cmd_vel_.linear.y);
  data_ai_msg.wz = static_cast<float>(latest_cmd_vel_.angular.z);

  // 3. 底盘模式：通过 reserved 字段传递
  data_ai_msg.reserved = chassis_mode_;

  // 发布综合控制指令
  data_ai_pub_->publish(data_ai_msg);
}

}  // namespace rm_decision

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(rm_decision::DecisionNode)
