#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rm_msgs/msg/nav_goal.hpp>
#include <rm_msgs/msg/nav_status.hpp>
#include <atomic>
#include <thread>
#include <cmath>
#include <rclcpp_components/register_node_macro.hpp>

namespace rm_simpal_move {

struct AHRS_Eulr_t {
    float yaw;
    float rol;
    float pit;
};

struct Goal_t {
    float x;
    float y;
    float angle;
    float max_speed;
    float tolerance;
};

struct PIDController {
    float kp;
    float ki;
    float kd;
    float integral;
    float prev_error;
    float max_output;

    PIDController(float p = 0.5f, float i = 0.0f, float d = 0.0f, float max_out = 1.0f)
        : kp(p), ki(i), kd(d), integral(0.0f), prev_error(0.0f), max_output(max_out) {}

    float compute(float error, float dt);
    void reset();
};

class RMSimpleMove : public rclcpp::Node {
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    RMSimpleMove(const rclcpp::NodeOptions &options);
    ~RMSimpleMove() override;

private:
    void timer_callback();
    void nav_goal_callback(const rm_msgs::msg::NavGoal::SharedPtr msg);
    void cmd_vel_nav_callback(const geometry_msgs::msg::Twist::SharedPtr msg);

    int8_t AHRS_GetEulr(AHRS_Eulr_t *eulr, const geometry_msgs::msg::Quaternion &quat);
    bool is_goal_reached(float x, float y, float tolerance);

    void publish_nav_goal();
    void publish_pid_control();
    void publish_status();

    // TF
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // Timer
    rclcpp::TimerBase::SharedPtr timer_;

    // Subscribers
    rclcpp::Subscription<rm_msgs::msg::NavGoal>::SharedPtr nav_goal_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_nav_sub_;

    // Publishers
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_move_pub_;
    rclcpp::Publisher<rm_msgs::msg::NavStatus>::SharedPtr nav_status_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr current_pose_pub_;

    // Action Client
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_action_client_;

    // State
    std::atomic<uint8_t> control_mode_;  // 0: PID, 1: NAV
    std::atomic<bool> running_;
    std::atomic<bool> goal_reached_;
    std::atomic<bool> has_goal_;
    std::atomic<bool> nav_goal_sent_;  // NAV 模式下目标是否已发送

    AHRS_Eulr_t current_eulr_;
    Goal_t goal_pose_;

    // PID Controllers
    PIDController pid_linear_x_;
    PIDController pid_linear_y_;
    PIDController pid_angular_;

    rclcpp::Time last_time_;
};

} // namespace rm_simpal_move

RCLCPP_COMPONENTS_REGISTER_NODE(rm_simpal_move::RMSimpleMove)
