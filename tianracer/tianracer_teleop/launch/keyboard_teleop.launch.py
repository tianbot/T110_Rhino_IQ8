import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, EnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    robot_name = LaunchConfiguration('robot_name')
    use_converter = LaunchConfiguration('use_converter')

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_name',
            default_value=[EnvironmentVariable('TIANRACER_NAME', default_value='tianracer')],
            description='robot name'
        ),

        # 2026-11-25 新增：用 mapping.launch.py 建图时，那边已经起了
        # cmd_vel_to_ackermann_safe.py（带 0.3s 看门狗），这里必须关掉，
        # 否则两个转换器同时往 ackermann_cmd 发，指令会打架。
        # 建图时：ros2 launch tianracer_teleop keyboard_teleop.launch.py use_converter:=false
        # 单独测底盘（不起 mapping）时保持默认 true。
        DeclareLaunchArgument(
            'use_converter', default_value='true',
            description='是否起 cmd_vel->ackermann 转换。'
                        '与 mapping.launch.py 同时用时必须设 false'
        ),

        Node(
            package='tianracer_navigation',
            executable='cmd_vel_to_ackermann_drive.py',
            name='cmd_vel_to_ackermann_drive',
            namespace=robot_name,
            output='screen',
            condition=IfCondition(use_converter)
        ),

        Node(
            package='tianracer_teleop',
            executable='teleop_twist_keyboard.py',
            name='teleop_twist_keyboard',
            namespace=robot_name,
            output='screen',
            emulate_tty=True
        )
    ])
