import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

def generate_launch_description():
    return LaunchDescription([
        ComposableNodeContainer(
            name='simple_move_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='rm_simpal_move',
                    plugin='rm_simpal_move::RMSimpleMove',
                    name='rm_simple_move',
                    parameters=[
                        {'use_sim_time': False},
                        {'pid_linear_kp': 0.8},
                        {'pid_linear_ki': 0.0},
                        {'pid_linear_kd': 0.1},
                        {'pid_angular_kp': 1.5},
                        {'pid_angular_ki': 0.0},
                        {'pid_angular_kd': 0.2}
                    ]
                ),
            ],
            output='screen',
        ),
    ])