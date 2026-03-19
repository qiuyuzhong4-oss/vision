#include "rm_decision/decision_node.hpp"

namespace rm_decision
{

DecisionNode::DecisionNode(const rclcpp::NodeOptions &options)
  : Node("rm_decision", options),
    rng_(std::chrono::steady_clock::now().time_since_epoch().count())
{
  // 声明参数
  this->declare_parameter("control_frequency", 50.0);
  this->declare_parameter("nav_max_speed", 2.0);
  this->declare_parameter("nav_tolerance", 0.15);

  // 导航点参数 (来自 README)
  this->declare_parameter("wp_home", std::vector<double>{-0.098266, 0.0092684, -0.074146});
  this->declare_parameter("wp_point1", std::vector<double>{0.76813, -4.5578, -0.23769});
  this->declare_parameter("wp_point2", std::vector<double>{4.9211, -4.5856, -0.27894});
  this->declare_parameter("wp_gain", std::vector<double>{5.0031, -2.3273, -0.20345});

  auto control_freq = this->get_parameter("control_frequency").as_double();
  nav_max_speed_ = this->get_parameter("nav_max_speed").as_double();
  nav_tolerance_ = this->get_parameter("nav_tolerance").as_double();

  // 加载导航点
  auto load_wp = [this](const std::string &name) -> Waypoint {
    auto v = this->get_parameter(name).as_double_array();
    return Waypoint{static_cast<float>(v[0]), static_cast<float>(v[1]), static_cast<float>(v[2])};
  };
  wp_home_   = load_wp("wp_home");
  wp_point1_ = load_wp("wp_point1");
  wp_point2_ = load_wp("wp_point2");
  wp_gain_   = load_wp("wp_gain");

  // 创建订阅者
  data_mcu_sub_ = this->create_subscription<rm_msgs::msg::DataMCU>(
    "/data_mcu", 10, std::bind(&DecisionNode::data_mcu_callback, this, std::placeholders::_1));
  data_ref_sub_ = this->create_subscription<rm_msgs::msg::DataRef>(
    "/data_ref", 10, std::bind(&DecisionNode::data_ref_callback, this, std::placeholders::_1));
  data_aim_sub_ = this->create_subscription<rm_msgs::msg::DataAim>(
    "/data_aim", 10, std::bind(&DecisionNode::data_aim_callback, this, std::placeholders::_1));
  nav_status_sub_ = this->create_subscription<rm_msgs::msg::NavStatus>(
    "/nav_status", 10, std::bind(&DecisionNode::nav_status_callback, this, std::placeholders::_1));
  cmd_vel_move_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel_move", 10, std::bind(&DecisionNode::cmd_vel_move_callback, this, std::placeholders::_1));

  // 创建发布者
  data_ai_pub_ = this->create_publisher<rm_msgs::msg::DataAI>("/data_ai", 10);
  nav_goal_pub_ = this->create_publisher<rm_msgs::msg::NavGoal>("/nav_goal", 10);

  // 创建控制定时器
  auto period = std::chrono::duration<double>(1.0 / control_freq);
  control_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(period),
    std::bind(&DecisionNode::control_timer_callback, this));

  aim_lost_time_ = this->now();

  RCLCPP_INFO(this->get_logger(), "Decision Node 启动 | 频率: %.0fHz", control_freq);
  RCLCPP_INFO(this->get_logger(), "  家: (%.3f, %.3f)", wp_home_.x, wp_home_.y);
  RCLCPP_INFO(this->get_logger(), "  1号: (%.3f, %.3f)", wp_point1_.x, wp_point1_.y);
  RCLCPP_INFO(this->get_logger(), "  2号: (%.3f, %.3f)", wp_point2_.x, wp_point2_.y);
  RCLCPP_INFO(this->get_logger(), "  增益: (%.3f, %.3f)", wp_gain_.x, wp_gain_.y);
}

DecisionNode::~DecisionNode()
{
  RCLCPP_INFO(this->get_logger(), "Decision Node 关闭");
}

// ==================== 回调函数 ====================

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

void DecisionNode::cmd_vel_move_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_cmd_vel_ = *msg;
}

// ==================== 辅助函数 ====================

void DecisionNode::send_nav_goal(const Waypoint &wp, uint8_t mode, float max_speed, float tolerance)
{
  auto msg = rm_msgs::msg::NavGoal();
  msg.control_mode = mode;
  msg.x = wp.x;
  msg.y = wp.y;
  msg.angle = wp.angle;
  msg.max_speed = max_speed;
  msg.tolerance = tolerance;
  nav_goal_pub_->publish(msg);
}

Waypoint DecisionNode::random_patrol_point()
{
  return Waypoint{
    wp_gain_.x + patrol_dist_(rng_),
    wp_gain_.y + patrol_dist_(rng_),
    wp_gain_.angle
  };
}

// ==================== 定时器 ====================

void DecisionNode::control_timer_callback()
{
  if (!has_mcu_data_) return;
  make_decision();
  send_control_command();
}

// ==================== 决策逻辑 ====================

void DecisionNode::make_decision()
{
  std::lock_guard<std::mutex> lock(mutex_);

  uint8_t game_progress = latest_ref_data_.game_progress;
  uint16_t hp = latest_ref_data_.remain_hp;
  uint8_t nav_status = has_nav_data_ ? latest_nav_status_.status : 0;

  // 自瞄目标检测: mode >= 1 表示发现目标
  bool aim_has_target = has_aim_data_ && (latest_aim_data_.mode >= 1);

  // 自瞄过渡延时逻辑: 丢失目标后延时1s再切回search
  if (aim_has_target) {
    aim_target_found_ = true;
    aim_transition_active_ = false;
  } else if (aim_target_found_ && !aim_transition_active_) {
    // 刚丢失目标，开始过渡计时
    aim_transition_active_ = true;
    aim_lost_time_ = this->now();
  } else if (aim_transition_active_) {
    double elapsed = (this->now() - aim_lost_time_).seconds();
    if (elapsed >= AIM_TRANSITION_DELAY) {
      aim_target_found_ = false;
      aim_transition_active_ = false;
    }
  }

  State prev_state = state_;

  // ===== 比赛结束 =====
  if (game_progress == 5) {
    state_ = State::MATCH_END;
    enable_rotor_ = false;
    enable_search_ = false;
    enable_aim_ = false;
    nav_goal_sent_ = false;
    return;
  }

  // ===== 比赛未开始 (0,1,2,3): PID待在家 =====
  if (game_progress < 4) {
    if (state_ != State::IDLE) {
      state_ = State::IDLE;
      nav_goal_sent_ = false;
    }
    enable_rotor_ = false;
    enable_search_ = false;
    enable_aim_ = false;
    if (!nav_goal_sent_) {
      send_nav_goal(wp_home_, 0, nav_max_speed_, nav_tolerance_);
      nav_goal_sent_ = true;
      RCLCPP_INFO(this->get_logger(), "[IDLE] PID待在家");
    }
    return;
  }

  // ===== 以下为 game_progress == 4 (比赛中) =====

  // --- 回血优先级最高 (优先于自瞄) ---
  // 在非撤退/补血状态下，血量低于阈值触发撤退
  bool in_retreat = (state_ == State::RETREAT_TO_2 || state_ == State::RETREAT_TO_1 ||
                     state_ == State::RETREAT_HOME || state_ == State::HEALING);

  if (!in_retreat && hp > 0 && hp < HP_RETREAT_THRESHOLD) {
    // 根据当前位置决定撤退起点
    if (state_ == State::HOLD_GAIN || state_ == State::PATROL) {
      state_ = State::RETREAT_TO_2;
    } else if (state_ == State::GO_GAIN) {
      state_ = State::RETREAT_TO_2;
    } else if (state_ == State::GO_POINT2) {
      state_ = State::RETREAT_TO_1;
    } else {
      state_ = State::RETREAT_HOME;
    }
    nav_goal_sent_ = false;
    RCLCPP_WARN(this->get_logger(), "[RETREAT] 血量 %u < %u, 开始撤退!", hp, HP_RETREAT_THRESHOLD);
  }

  // ===== 状态机执行 =====
  switch (state_) {
    case State::IDLE: {
      // 比赛刚开始(4)，从家出发
      state_ = State::GO_POINT1;
      nav_goal_sent_ = false;
      enable_rotor_ = false;  // 出家过程不开小陀螺
      enable_search_ = false;
      enable_aim_ = false;
      RCLCPP_INFO(this->get_logger(), "[GO_POINT1] 比赛开始，出发前往1号点");
      break;
    }

    case State::GO_POINT1: {
      enable_rotor_ = false;
      enable_search_ = false;
      enable_aim_ = false;
      if (!nav_goal_sent_) {
        send_nav_goal(wp_point1_, 0, nav_max_speed_, nav_tolerance_);
        nav_goal_sent_ = true;
      }
      if (nav_status == 2) {  // 到达1号点
        state_ = State::GO_POINT2;
        nav_goal_sent_ = false;
        RCLCPP_INFO(this->get_logger(), "[GO_POINT2] 到达1号点，前往2号点");
      }
      break;
    }

    case State::GO_POINT2: {
      enable_rotor_ = false;
      enable_search_ = false;
      enable_aim_ = false;
      if (!nav_goal_sent_) {
        send_nav_goal(wp_point2_, 0, nav_max_speed_, nav_tolerance_);
        nav_goal_sent_ = true;
      }
      if (nav_status == 2) {
        state_ = State::GO_GAIN;
        nav_goal_sent_ = false;
        RCLCPP_INFO(this->get_logger(), "[GO_GAIN] 到达2号点，前往增益点");
      }
      break;
    }

    case State::GO_GAIN: {
      enable_rotor_ = false;
      enable_search_ = false;
      enable_aim_ = false;
      if (!nav_goal_sent_) {
        send_nav_goal(wp_gain_, 0, nav_max_speed_, nav_tolerance_);
        nav_goal_sent_ = true;
      }
      if (nav_status == 2) {
        state_ = State::HOLD_GAIN;
        nav_goal_sent_ = false;
        enable_rotor_ = true;   // 到达增益点立刻开启小陀螺
        enable_search_ = true;  // 开启云台search
        RCLCPP_INFO(this->get_logger(), "[HOLD_GAIN] 到达增益点，开启陀螺+搜索");
      }
      break;
    }

    case State::HOLD_GAIN: {
      enable_rotor_ = true;
      if (aim_target_found_) {
        // 发现目标: 原地陀螺 + 自瞄开火
        enable_search_ = false;
        enable_aim_ = true;
        // 停止导航，原地不动
        if (nav_goal_sent_) {
          nav_goal_sent_ = false;
        }
      } else {
        // 没有目标: 进入巡逻模式
        enable_search_ = true;
        enable_aim_ = false;
        state_ = State::PATROL;
        nav_goal_sent_ = false;
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "[PATROL] 无目标，增益点附近巡逻");
      }
      break;
    }

    case State::PATROL: {
      enable_rotor_ = true;
      enable_search_ = true;
      if (aim_target_found_) {
        // 发现目标: 立刻停下，原地陀螺开火
        state_ = State::HOLD_GAIN;
        nav_goal_sent_ = false;
        enable_aim_ = true;
        enable_search_ = false;
        RCLCPP_INFO(this->get_logger(), "[HOLD_GAIN] 巡逻中发现目标，原地开火");
      } else {
        // 随机巡逻
        if (!nav_goal_sent_ || nav_status == 2) {
          auto patrol_wp = random_patrol_point();
          send_nav_goal(patrol_wp, 0, 1.0f, 0.2f);
          nav_goal_sent_ = true;
        }
      }
      break;
    }

    case State::RETREAT_TO_2: {
      enable_rotor_ = true;  // 撤退过程开着小陀螺
      enable_search_ = false;
      enable_aim_ = false;
      if (!nav_goal_sent_) {
        send_nav_goal(wp_point2_, 0, nav_max_speed_, nav_tolerance_);
        nav_goal_sent_ = true;
        RCLCPP_INFO(this->get_logger(), "[RETREAT] 撤退到2号点");
      }
      if (nav_status == 2) {
        state_ = State::RETREAT_TO_1;
        nav_goal_sent_ = false;
      }
      break;
    }

    case State::RETREAT_TO_1: {
      enable_rotor_ = true;
      enable_search_ = false;
      enable_aim_ = false;
      if (!nav_goal_sent_) {
        send_nav_goal(wp_point1_, 0, nav_max_speed_, nav_tolerance_);
        nav_goal_sent_ = true;
        RCLCPP_INFO(this->get_logger(), "[RETREAT] 撤退到1号点");
      }
      if (nav_status == 2) {
        state_ = State::RETREAT_HOME;
        nav_goal_sent_ = false;
      }
      break;
    }

    case State::RETREAT_HOME: {
      enable_rotor_ = true;
      enable_search_ = false;
      enable_aim_ = false;
      if (!nav_goal_sent_) {
        send_nav_goal(wp_home_, 0, nav_max_speed_, nav_tolerance_);
        nav_goal_sent_ = true;
        RCLCPP_INFO(this->get_logger(), "[RETREAT] 撤退回家");
      }
      if (nav_status == 2) {
        state_ = State::HEALING;
        nav_goal_sent_ = false;
        RCLCPP_INFO(this->get_logger(), "[HEALING] 到家，开始补血");
      }
      break;
    }

    case State::HEALING: {
      enable_rotor_ = false;
      enable_search_ = false;
      enable_aim_ = false;
      // 待在家等血量恢复
      if (!nav_goal_sent_) {
        send_nav_goal(wp_home_, 0, nav_max_speed_, nav_tolerance_);
        nav_goal_sent_ = true;
      }
      if (hp >= HP_HEALED_THRESHOLD) {
        // 血量恢复，重新出发
        state_ = State::GO_POINT1;
        nav_goal_sent_ = false;
        RCLCPP_INFO(this->get_logger(), "[GO_POINT1] 血量恢复到 %u，重新出发!", hp);
      }
      break;
    }

    case State::MATCH_END: {
      enable_rotor_ = false;
      enable_search_ = false;
      enable_aim_ = false;
      break;
    }
  }

  if (state_ != prev_state) {
    RCLCPP_INFO(this->get_logger(), "状态切换: %d -> %d",
                static_cast<int>(prev_state), static_cast<int>(state_));
  }
}

// ==================== 发送控制指令 ====================

void DecisionNode::send_control_command()
{
  std::lock_guard<std::mutex> lock(mutex_);

  auto msg = rm_msgs::msg::DataAI();

  // 云台控制
  if (enable_aim_ && aim_target_found_ && has_aim_data_) {
    // 自瞄模式: 转发视觉数据
    msg.mode = latest_aim_data_.mode;
    msg.yaw = latest_aim_data_.yaw;
    msg.yaw_vel = latest_aim_data_.yaw_vel;
    msg.yaw_acc = latest_aim_data_.yaw_acc;
    msg.pitch = latest_aim_data_.pitch;
    msg.pitch_vel = latest_aim_data_.pitch_vel;
    msg.pitch_acc = latest_aim_data_.pitch_acc;
  } else {
    msg.mode = 0;
  }

  // 底盘速度: 来自 simple_move
  // 在 HOLD_GAIN 且发现目标时停止移动(原地陀螺)
  if (state_ == State::HOLD_GAIN && aim_target_found_) {
    msg.vx = 0.0f;
    msg.vy = 0.0f;
    msg.wz = 0.0f;
  } else if (state_ == State::MATCH_END) {
    msg.vx = 0.0f;
    msg.vy = 0.0f;
    msg.wz = 0.0f;
  } else {
    msg.vx = static_cast<float>(latest_cmd_vel_.linear.x);
    msg.vy = static_cast<float>(latest_cmd_vel_.linear.y);
    msg.wz = static_cast<float>(latest_cmd_vel_.angular.z);
  }

  // reserved 标志位
  uint8_t flags = 0;
  if (enable_rotor_) flags |= 0x01;  // bit0: 底盘小陀螺
  if (enable_search_) flags |= 0x02; // bit1: 云台搜索
  msg.reserved = flags;

  data_ai_pub_->publish(msg);
}

}  // namespace rm_decision

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(rm_decision::DecisionNode)
