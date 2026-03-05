from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_prefix


def generate_launch_description():
    # 声明参数
    config_arg = DeclareLaunchArgument(
        'config',
        default_value='standard4.yaml',
        description='Vision config file name (in rm_vision/configs/)'
    )

    vision_type_arg = DeclareLaunchArgument(
        'vision_type',
        default_value='standard_mpc',
        description='Vision executable type: standard_mpc, balance_infantry_mpc, auto_aim_debug_mpc, auto_buff_debug_mpc'
    )

    # 获取参数值
    config = LaunchConfiguration('config')
    vision_type = LaunchConfiguration('vision_type')

    # 构建配置文件路径
    config_path = PathJoinSubstitution([
        FindPackageShare('mr_vision'),
        'configs',
        config
    ])

    # 构建可执行文件路径（在 lib/mr_vision/bin/ 目录下）
    pkg_prefix = get_package_prefix('mr_vision')
    vision_exe = PathJoinSubstitution([
        pkg_prefix,
        'lib',
        'mr_vision',
        'bin',
        vision_type
    ])

    # 启动视觉节点
    vision_node = ExecuteProcess(
        cmd=[vision_exe, config_path],
        output='screen',
        name='rm_vision'
    )

    return LaunchDescription([
        config_arg,
        vision_type_arg,
        vision_node
    ])
