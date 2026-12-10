#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    """启动 RM Serial Driver 节点"""

    # 获取配置文件路径
    pkg_share = get_package_share_directory('serial_driver')
    config_file = os.path.join(pkg_share, 'config', 'serial_config.yaml')

    # 创建节点
    serial_driver_node = Node(
        package='serial_driver',
        executable='serial_driver',
        name='serial_driver',
        output='screen',
        emulate_tty=True,
        parameters=[config_file]
    )

    return LaunchDescription([
        serial_driver_node
    ])
