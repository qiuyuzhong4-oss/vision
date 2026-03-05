from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rm_decision',
            executable='decision_node_exe',
            name='rm_decision',
            output='screen',
            parameters=[{
                'control_frequency': 50.0,
                'enable_aim': True,
                'chassis_mode': 0,
            }]
        )
    ])
