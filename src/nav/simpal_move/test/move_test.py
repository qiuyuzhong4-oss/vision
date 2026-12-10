#!/usr/bin/env python3
"""Publish one NavGoal to test the simple_move ROS topic interface."""

import rclpy
from rclpy.node import Node
from move_msg.msg import NavGoal


class NavGoalPublisher(Node):
    def __init__(self):
        super().__init__('nav_goal_publisher')
        self.publisher_ = self.create_publisher(NavGoal, '/nav_goal', 10)

    def publish_goal(self, x, y, angle=0.0, control_mode=NavGoal.MODE_PID):
        goal = NavGoal()
        goal.control_mode = control_mode
        goal.x = x
        goal.y = y
        goal.angle = angle
        goal.max_speed = 1.0
        goal.tolerance = 0.1
        self.publisher_.publish(goal)
        self.get_logger().info(f'Published NavGoal: {goal}')


def main(args=None):
    rclpy.init(args=args)
    node = NavGoalPublisher()
    try:
        x = float(input('Target x: '))
        y = float(input('Target y: '))
        angle = float(input('Target angle: '))
        node.publish_goal(x, y, angle)
        rclpy.spin_once(node, timeout_sec=0.5)
    except (KeyboardInterrupt, ValueError):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
