#include "rm_simpal_move/simple_move.hpp"

namespace rm_simpal_move
{

    /**
     * @brief PID 控制器计算
     */
    float PIDController::compute(float error, float dt)
    {
        if (dt <= 0.0f) return 0.0f;

        integral += error * dt;

        // 抗积分饱和：限制积分项幅值
        float integral_limit = max_output / (ki > 1e-6f ? ki : 1.0f);
        if (integral > integral_limit) integral = integral_limit;
        if (integral < -integral_limit) integral = -integral_limit;

        float derivative = (error - prev_error) / dt;
        prev_error = error;

        float output = kp * error + ki * integral + kd * derivative;

        // 限幅
        if (output > max_output) output = max_output;
        if (output < -max_output) output = -max_output;

        return output;
    }

    void PIDController::reset()
    {
        integral = 0.0f;
        prev_error = 0.0f;
    }

    /**
     * @brief 获取欧拉角
     */
    int8_t RMSimpleMove::AHRS_GetEulr(AHRS_Eulr_t *eulr, const geometry_msgs::msg::Quaternion &quat)
    {
        if (!eulr)
            return -1;

        const float sinr_cosp = 2.0f * (quat.w * quat.x + quat.y * quat.z);
        const float cosr_cosp = 1.0f - 2.0f * (quat.x * quat.x + quat.y * quat.y);
        eulr->pit = atan2f(sinr_cosp, cosr_cosp);

        const float sinp = 2.0f * (quat.w * quat.y - quat.z * quat.x);
        eulr->rol = fabsf(sinp) >= 1.0f ? copysignf(M_PI / 2.0f, sinp) : asinf(sinp);

        const float siny_cosp = 2.0f * (quat.w * quat.z + quat.x * quat.y);
        const float cosy_cosp = 1.0f - 2.0f * (quat.y * quat.y + quat.z * quat.z);
        eulr->yaw = atan2f(siny_cosp, cosy_cosp);

        return 0;
    }

    /**
     * @brief 构造函数
     */
    RMSimpleMove::RMSimpleMove(const rclcpp::NodeOptions &options)
        : Node("rm_simple_move", options),
          tf_buffer_(this->get_clock()),
          tf_listener_(tf_buffer_),
          control_mode_(0),
          running_(true),
          goal_reached_(false),
          has_goal_(false),
          nav_goal_sent_(false)
    {
        // ========== 声明所有参数（默认值与 yaml 一致） ==========
        // 通用
        this->declare_parameter("control_frequency", 10.0);

        // 话题
        this->declare_parameter("nav_goal_topic", std::string("/nav_goal"));
        this->declare_parameter("cmd_vel_input_topic", std::string("/cmd_vel"));
        this->declare_parameter("cmd_vel_output_topic", std::string("/cmd_vel_move"));
        this->declare_parameter("nav_status_topic", std::string("/nav_status"));

        // PID 线速度 X
        this->declare_parameter("pid_linear_x.kp", 0.8);
        this->declare_parameter("pid_linear_x.ki", 0.0);
        this->declare_parameter("pid_linear_x.kd", 0.1);
        this->declare_parameter("pid_linear_x.max_output", 3.0);

        // PID 线速度 Y
        this->declare_parameter("pid_linear_y.kp", 0.8);
        this->declare_parameter("pid_linear_y.ki", 0.0);
        this->declare_parameter("pid_linear_y.kd", 0.1);
        this->declare_parameter("pid_linear_y.max_output", 3.0);

        // PID 角速度
        this->declare_parameter("pid_angular.kp", 0.0005);
        this->declare_parameter("pid_angular.ki", 0.0);
        this->declare_parameter("pid_angular.kd", 0.0001);
        this->declare_parameter("pid_angular.max_output", 0.05);

        // 最大角速度
        this->declare_parameter("max_angular_speed", 0.05);

        // ========== 读取参数 ==========
        double control_freq = this->get_parameter("control_frequency").as_double();

        std::string nav_goal_topic = this->get_parameter("nav_goal_topic").as_string();
        std::string cmd_vel_input_topic = this->get_parameter("cmd_vel_input_topic").as_string();
        std::string cmd_vel_output_topic = this->get_parameter("cmd_vel_output_topic").as_string();
        std::string nav_status_topic = this->get_parameter("nav_status_topic").as_string();

        pid_linear_x_ = PIDController(
            this->get_parameter("pid_linear_x.kp").as_double(),
            this->get_parameter("pid_linear_x.ki").as_double(),
            this->get_parameter("pid_linear_x.kd").as_double(),
            this->get_parameter("pid_linear_x.max_output").as_double()
        );
        pid_linear_y_ = PIDController(
            this->get_parameter("pid_linear_y.kp").as_double(),
            this->get_parameter("pid_linear_y.ki").as_double(),
            this->get_parameter("pid_linear_y.kd").as_double(),
            this->get_parameter("pid_linear_y.max_output").as_double()
        );
        pid_angular_ = PIDController(
            this->get_parameter("pid_angular.kp").as_double(),
            this->get_parameter("pid_angular.ki").as_double(),
            this->get_parameter("pid_angular.kd").as_double(),
            this->get_parameter("pid_angular.max_output").as_double()
        );
        max_angular_speed_ = this->get_parameter("max_angular_speed").as_double();

        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        // 定时器
        int period_ms = static_cast<int>(1000.0 / control_freq);
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(period_ms),
            std::bind(&RMSimpleMove::timer_callback, this)
        );

        // 订阅者
        nav_goal_sub_ = this->create_subscription<rm_msgs::msg::NavGoal>(
            nav_goal_topic, 10,
            std::bind(&RMSimpleMove::nav_goal_callback, this, std::placeholders::_1)
        );

        cmd_vel_nav_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            cmd_vel_input_topic, 10,
            std::bind(&RMSimpleMove::cmd_vel_nav_callback, this, std::placeholders::_1)
        );

        // 发布者
        cmd_vel_move_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_output_topic, 10);
        nav_status_pub_ = this->create_publisher<rm_msgs::msg::NavStatus>(nav_status_topic, 10);

        // Action Client
        nav_action_client_ = rclcpp_action::create_client<NavigateToPose>(this, "/navigate_to_pose");

        RCLCPP_INFO(this->get_logger(), "话题配置:");
        RCLCPP_INFO(this->get_logger(), "  输入: %s", nav_goal_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "  输出: %s (统一输出)", cmd_vel_output_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "  PID模式: 直接计算发布到 %s", cmd_vel_output_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "  NAV模式: Action /navigate_to_pose → 导航 → %s → 转发到 %s",
                    cmd_vel_input_topic.c_str(), cmd_vel_output_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "  状态: %s", nav_status_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "  控制频率: %.1f Hz", control_freq);

        last_time_ = this->get_clock()->now();

        RCLCPP_INFO(this->get_logger(), "RMSimpleMove 启动");
    }

    /**
     * @brief 析构函数
     */
    RMSimpleMove::~RMSimpleMove()
    {
        running_.store(false);
    }

    /**
     * @brief 定时器回调
     */
    void RMSimpleMove::timer_callback()
    {
        try
        {
            // 获取当前位置（始终发布，不管有没有目标）
            auto trans = tf_buffer_.lookupTransform("map", "base_link", tf2::TimePointZero, tf2::durationFromSec(0.5));
            AHRS_GetEulr(&current_eulr_, trans.transform.rotation);
            const float current_x = trans.transform.translation.x;
            const float current_y = trans.transform.translation.y;
            const float current_angle = current_eulr_.yaw;

            // 如果没有目标，仅发布当前位置状态，不执行控制
            if (!has_goal_) {
                publish_status(current_x, current_y, current_angle);
                return;
            }

            // 发布目标点 TF
            geometry_msgs::msg::TransformStamped goal_transform;
            goal_transform.header.stamp = this->get_clock()->now();
            goal_transform.header.frame_id = "map";
            goal_transform.child_frame_id = "goal_pose";
            goal_transform.transform.translation.x = goal_pose_.x;
            goal_transform.transform.translation.y = goal_pose_.y;
            goal_transform.transform.translation.z = 0.0;

            tf2::Quaternion q;
            q.setRPY(0, 0, goal_pose_.angle);
            goal_transform.transform.rotation.x = q.x();
            goal_transform.transform.rotation.y = q.y();
            goal_transform.transform.rotation.z = q.z();
            goal_transform.transform.rotation.w = q.w();

            tf_broadcaster_->sendTransform(goal_transform);

            // 计算目标点在 base_link 坐标系下的位置
            geometry_msgs::msg::TransformStamped goal_in_base_link;
            goal_in_base_link = tf_buffer_.lookupTransform("base_link", "goal_pose", tf2::TimePointZero, tf2::durationFromSec(0.5));

            float goal_x_in_base_link = goal_in_base_link.transform.translation.x;
            float goal_y_in_base_link = goal_in_base_link.transform.translation.y;

            // 判断是否到达
            bool reached = is_goal_reached(goal_x_in_base_link, goal_y_in_base_link, goal_pose_.tolerance);

            if (reached && !goal_reached_) {
                goal_reached_ = true;
                RCLCPP_INFO(this->get_logger(), "目标点已到达!");
            } else if (!reached) {
                goal_reached_ = false;
            }

            // 根据控制模式执行不同的控制策略
            if (control_mode_ == 0) {
                // PID 模式
                publish_pid_control();
            } else {
                // NAV 模式：只在第一次发送目标
                if (!nav_goal_sent_) {
                    publish_nav_goal();
                    nav_goal_sent_ = true;
                }
            }

            // 发布状态
            publish_status(current_x, current_y, current_angle);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "TF 变换失败: %s", ex.what());
        }
    }

    /**
     * @brief 发布 PID 控制指令
     */
    void RMSimpleMove::publish_pid_control()
    {
        try {
            auto goal_in_base_link = tf_buffer_.lookupTransform("base_link", "goal_pose", tf2::TimePointZero);

            float goal_x = goal_in_base_link.transform.translation.x;
            float goal_y = goal_in_base_link.transform.translation.y;

            // 计算时间差
            rclcpp::Time current_time = this->get_clock()->now();
            float dt = (current_time - last_time_).seconds();
            last_time_ = current_time;

            if (dt <= 0.0f || dt > 1.0f) {
                dt = 0.1f;  // 防止异常值
            }

            // 从 base_link→goal_pose 的 TF 变换中直接提取角度误差
            // 这比分别用 map 坐标系下的绝对角度相减更准确
            AHRS_Eulr_t goal_eulr;
            AHRS_GetEulr(&goal_eulr, goal_in_base_link.transform.rotation);
            float angle_error = goal_eulr.yaw;
            // angle_error 已经是 base_link 到 goal_pose 的相对角度，天然在 [-π, π] 范围内

            // PID 控制
            float vx = pid_linear_x_.compute(goal_x, dt);
            float vy = pid_linear_y_.compute(goal_y, dt);
            float wz = pid_angular_.compute(angle_error, dt);

            // 限速
            float speed = std::sqrt(vx * vx + vy * vy);
            if (speed > goal_pose_.max_speed) {
                float scale = goal_pose_.max_speed / speed;
                vx *= scale;
                vy *= scale;
            }

            // 角速度限幅（独立于线速度限幅）
            if (wz > max_angular_speed_) wz = max_angular_speed_;
            if (wz < -max_angular_speed_) wz = -max_angular_speed_;

            // 发布标准 cmd_vel_move
            auto cmd_vel_msg = geometry_msgs::msg::Twist();
            cmd_vel_msg.linear.x = vx;
            cmd_vel_msg.linear.y = vy;
            cmd_vel_msg.linear.z = 0.0;
            cmd_vel_msg.angular.x = 0.0;
            cmd_vel_msg.angular.y = 0.0;
            cmd_vel_msg.angular.z = wz;
            cmd_vel_move_pub_->publish(cmd_vel_msg);

        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN(this->get_logger(), "PID 控制 TF 失败: %s", ex.what());
        }
    }

    /**
     * @brief 发布导航目标 (使用 Action)
     */
    void RMSimpleMove::publish_nav_goal()
    {
        // 检查 Action Server 是否可用
        if (!nav_action_client_->wait_for_action_server(std::chrono::seconds(1))) {
            RCLCPP_WARN(this->get_logger(), "导航 Action Server 不可用");
            return;
        }

        // 创建 Action Goal
        auto goal_msg = NavigateToPose::Goal();
        goal_msg.pose.header.stamp = this->get_clock()->now();
        goal_msg.pose.header.frame_id = "map";
        goal_msg.pose.pose.position.x = goal_pose_.x;
        goal_msg.pose.pose.position.y = goal_pose_.y;
        goal_msg.pose.pose.position.z = 0.0;

        tf2::Quaternion q;
        q.setRPY(0, 0, goal_pose_.angle);
        goal_msg.pose.pose.orientation.x = q.x();
        goal_msg.pose.pose.orientation.y = q.y();
        goal_msg.pose.pose.orientation.z = q.z();
        goal_msg.pose.pose.orientation.w = q.w();

        // 发送 Action Goal
        auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();

        send_goal_options.goal_response_callback =
            [this](GoalHandleNavigateToPose::SharedPtr goal_handle) {
                if (!goal_handle) {
                    RCLCPP_ERROR(this->get_logger(), "导航目标被拒绝");
                } else {
                    RCLCPP_INFO(this->get_logger(), "导航目标已接受");
                }
            };

        send_goal_options.result_callback =
            [this](const GoalHandleNavigateToPose::WrappedResult & result) {
                switch (result.code) {
                    case rclcpp_action::ResultCode::SUCCEEDED:
                        RCLCPP_INFO(this->get_logger(), "导航成功完成");
                        break;
                    case rclcpp_action::ResultCode::ABORTED:
                        RCLCPP_ERROR(this->get_logger(), "导航被中止");
                        break;
                    case rclcpp_action::ResultCode::CANCELED:
                        RCLCPP_WARN(this->get_logger(), "导航被取消");
                        break;
                    default:
                        RCLCPP_ERROR(this->get_logger(), "导航未知结果");
                        break;
                }
            };

        nav_action_client_->async_send_goal(goal_msg, send_goal_options);
        RCLCPP_INFO(this->get_logger(), "发送导航目标: x=%.2f, y=%.2f, angle=%.2f",
                    goal_pose_.x, goal_pose_.y, goal_pose_.angle);
    }

    /**
     * @brief 发布状态信息
     */
    void RMSimpleMove::publish_status(float current_x, float current_y, float current_angle)
    {
        auto status_msg = rm_msgs::msg::NavStatus();
        status_msg.current_x = current_x;
        status_msg.current_y = current_y;
        status_msg.current_angle = current_angle;

        if (!has_goal_) {
            status_msg.status = 0;  // 空闲
            status_msg.distance = 0.0f;
            nav_status_pub_->publish(status_msg);
            return;
        }

        try {
            auto goal_in_base_link = tf_buffer_.lookupTransform("base_link", "goal_pose", tf2::TimePointZero);
            float dx = goal_in_base_link.transform.translation.x;
            float dy = goal_in_base_link.transform.translation.y;
            float distance = std::sqrt(dx * dx + dy * dy);

            status_msg.distance = distance;

            if (goal_reached_) {
                status_msg.status = 2;  // 到达目标
            } else {
                status_msg.status = 1;  // 运行中
            }

            nav_status_pub_->publish(status_msg);

        } catch (const tf2::TransformException &ex) {
            status_msg.status = 3;  // 失败
            status_msg.distance = -1.0f;
            nav_status_pub_->publish(status_msg);
        }
    }

    /**
     * @brief 导航目标回调
     */
    void RMSimpleMove::nav_goal_callback(const rm_msgs::msg::NavGoal::SharedPtr msg)
    {
        // 更新控制模式
        uint8_t old_mode = control_mode_;
        control_mode_ = msg->control_mode;

        if (old_mode != control_mode_) {
            // 重置 PID
            pid_linear_x_.reset();
            pid_linear_y_.reset();
            pid_angular_.reset();

            RCLCPP_INFO(this->get_logger(), "控制模式切换: %s -> %s",
                        old_mode == 0 ? "PID" : "NAV",
                        control_mode_ == 0 ? "PID" : "NAV");
        }

        // 更新目标点
        goal_pose_.x = msg->x;
        goal_pose_.y = msg->y;
        goal_pose_.angle = msg->angle;
        goal_pose_.max_speed = msg->max_speed;
        goal_pose_.tolerance = msg->tolerance;

        has_goal_ = true;
        goal_reached_ = false;
        nav_goal_sent_ = false;  // 重置 NAV 目标发送标志

        // 重置 PID
        pid_linear_x_.reset();
        pid_linear_y_.reset();
        pid_angular_.reset();

        RCLCPP_INFO(this->get_logger(), "收到新目标: mode=%s, x=%.2f, y=%.2f, angle=%.2f",
                    control_mode_ == 0 ? "PID" : "NAV",
                    msg->x, msg->y, msg->angle);

        // 如果是 NAV 模式，立即发送导航目标
        if (control_mode_ == 1) {
            publish_nav_goal();
            nav_goal_sent_ = true;
        }
    }

    /**
     * @brief 导航 cmd_vel 回调 (NAV 模式下转发)
     */
    void RMSimpleMove::cmd_vel_nav_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        // 只在 NAV 模式下转发
        if (control_mode_ == 1) {
            cmd_vel_move_pub_->publish(*msg);
        }
    }

    /**
     * @brief 判断是否到达目标
     */
    bool RMSimpleMove::is_goal_reached(float x, float y, float tolerance)
    {
        return std::sqrt(x * x + y * y) < tolerance;
    }

} // namespace rm_simpal_move
