from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_prefix
from launch.actions import ExecuteProcess


def generate_launch_description():
    # 声明参数
    calibration_type_arg = DeclareLaunchArgument(
        'calibration_type',
        default_value='capture',
        description='Calibration type: capture, calibrate_camera, calibrate_handeye, calibrate_robotworld_handeye, split_video'
    )

    config_arg = DeclareLaunchArgument(
        'config',
        default_value='calibration.yaml',
        description='Calibration config file name'
    )

    output_folder_arg = DeclareLaunchArgument(
        'output_folder',
        default_value='assets/img_with_q',
        description='Output folder for captured images (only for capture)'
    )

    # 获取参数值
    calibration_type = LaunchConfiguration('calibration_type')
    config = LaunchConfiguration('config')
    output_folder = LaunchConfiguration('output_folder')

    # 构建配置文件路径
    config_path = PathJoinSubstitution([
        FindPackageShare('mr_vision'),
        'configs',
        config
    ])

    # 构建可执行文件路径
    pkg_prefix = get_package_prefix('mr_vision')
    calibration_exe = PathJoinSubstitution([
        pkg_prefix,
        'lib',
        'mr_vision',
        'bin',
        calibration_type
    ])

    # 启动标定程序
    # capture 需要额外的 output_folder 参数
    calibration_node = ExecuteProcess(
        cmd=[calibration_exe, config_path, '-o', output_folder],
        output='screen',
        name='rm_calibration'
    )

    return LaunchDescription([
        calibration_type_arg,
        config_arg,
        output_folder_arg,
        calibration_node
    ])
