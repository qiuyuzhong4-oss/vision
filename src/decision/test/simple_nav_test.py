#!/usr/bin/env python3
"""
简单的导航测试脚本
直接在代码中定义目标点，通过 /nav_goal 话题发送给 simple_move
"""

import rclpy
from rclpy.node import Node
from move_msg.msg import NavGoal, NavStatus
import time
import math


class SimpleNavTest(Node):
    def __init__(self):
        super().__init__('simple_nav_test')

        # 发布者和订阅者
        self.nav_goal_pub = self.create_publisher(NavGoal, '/nav_goal', 10)
        self.nav_status_sub = self.create_subscription(
            NavStatus, '/nav_status', self.nav_status_callback, 10)

        # 状态
        self.current_status = None
        self.current_distance = 0.0
        self.navigation_started = False  # 标记导航是否真正开始

        # 定义目标点列表 [x, y, angle, max_speed, tolerance, name]
        self.waypoints = [
            [0.0, 0.0, 0.0, 0.8, 1.0, "起点"],
            [0.12, -6.75, 0.0, 0.8, 1.0, "1"],
            [1.65, -6.76, 0.0, 0.8, 1.0, "2"],
            [1.15, 0.5, 0.0, 0.8, 1.0, "3"],
            [2.70, 0.7, 0.0, 0.8, 1.0, "4"],
            [2.10, -6.72, 0.0, 0.8, 1.0, "5"],
            [3.56, -6.82, 0.0, 0.8, 1.0, "6"],
            [3.2, 0.9, 0.0, 0.8, 1.0, "7"],
            [5.0, 0.56, 0.0, 0.8, 1.0, "8"],
            [4.96, -5.96, 0.0, 0.8, 1.0, "9"],
            # [0.0, 0.0, 0.0, 1.0, 0.25, "回到起点"],
        ]

        self.current_index = 0
        self.goal_sent = False
        self.goal_timeout = 120.0  # 超时时间（秒）
        self.goal_start_time = None

        self.get_logger().info('========================================')
        self.get_logger().info('简单导航测试脚本启动')
        self.get_logger().info(f'目标点数量: {len(self.waypoints)}')
        self.get_logger().info('========================================')

        # 显示所有目标点
        for i, wp in enumerate(self.waypoints):
            self.get_logger().info(
                f'  [{i}] {wp[5]}: ({wp[0]:.2f}, {wp[1]:.2f}, {wp[2]*180/math.pi:.0f}°) '
                f'speed={wp[3]:.1f} tol={wp[4]:.2f}')

        self.get_logger().info('========================================')

        # 等待2秒后开始
        time.sleep(2.0)
        self.send_next_goal()

        # 创建定时器检查状态
        self.timer = self.create_timer(0.5, self.check_status)

    def nav_status_callback(self, msg):
        """接收导航状态"""
        self.current_status = msg.status
        self.current_distance = msg.distance

    def send_next_goal(self):
        """发送下一个目标点"""
        if self.current_index >= len(self.waypoints):
            self.get_logger().info('✅ 所有目标点完成！')
            rclpy.shutdown()
            return

        wp = self.waypoints[self.current_index]

        # 创建导航目标消息
        goal_msg = NavGoal()
        goal_msg.control_mode = 0  # 0: PID模式
        goal_msg.x = float(wp[0])
        goal_msg.y = float(wp[1])
        goal_msg.angle = float(wp[2])
        goal_msg.max_speed = float(wp[3])
        goal_msg.tolerance = float(wp[4])

        # 重置状态标志
        self.navigation_started = False

        # 发布目标
        self.nav_goal_pub.publish(goal_msg)
        self.goal_sent = True
        self.goal_start_time = time.time()

        self.get_logger().info(
            f'📍 发送目标点 [{self.current_index + 1}/{len(self.waypoints)}] {wp[5]}: '
            f'({wp[0]:.2f}, {wp[1]:.2f}, {wp[2]*180/math.pi:.0f}°) speed={wp[3]:.1f}')

    def check_status(self):
        """检查导航状态"""
        if not self.goal_sent:
            return

        if self.current_status is None:
            return

        wp = self.waypoints[self.current_index]
        elapsed = time.time() - self.goal_start_time

        # 标记导航已开始（状态为1表示正在导航）
        if self.current_status == 1:
            self.navigation_started = True

        # 检查是否到达 (status == 2)，但必须先经过导航中状态
        if self.current_status == 2:
            # 如果导航还没开始就到达，说明是误判，等待真正开始
            if not self.navigation_started and elapsed < 2.0:
                return

            self.get_logger().info(
                f'✓ 到达目标点 [{self.current_index + 1}/{len(self.waypoints)}] {wp[5]} '
                f'(用时 {elapsed:.1f}秒)')
            self.current_index += 1
            self.goal_sent = False
            # time.sleep(0.1)  # 短暂延迟，避免消息丢失
            self.send_next_goal()
            return

        # 检查是否失败 (status == 3)
        if self.current_status == 3:
            self.get_logger().warn(
                f'✗ 目标点 [{self.current_index + 1}/{len(self.waypoints)}] {wp[5]} 导航失败')
            self.current_index += 1
            self.goal_sent = False
            # time.sleep(0.1)
            self.send_next_goal()
            return

        # 检查超时
        if elapsed > self.goal_timeout:
            self.get_logger().warn(
                f'⏱ 目标点 [{self.current_index + 1}/{len(self.waypoints)}] {wp[5]} '
                f'超时 ({elapsed:.1f}秒)，跳过')
            self.current_index += 1
            self.goal_sent = False
            # time.sleep(0.1)
            self.send_next_goal()
            return

        # 每5秒显示一次进度
        if int(elapsed) % 5 == 0 and int(elapsed * 2) % 2 == 0:
            self.get_logger().info(
                f'🚗 导航中 [{self.current_index + 1}/{len(self.waypoints)}] {wp[5]}: '
                f'距离={self.current_distance:.2f}m 状态={self.current_status} ({elapsed:.0f}s)')


def main(args=None):
    rclpy.init(args=args)

    try:
        node = SimpleNavTest()
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('\n用户中断')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
