"""T110 底盘驱动 launch。

与 RDK 原版相比的改动：
1. serial_baudrate 用 ParameterValue(..., value_type=int) 包装。
   原版直接传 LaunchConfiguration，在 Jazzy 下是字符串，会与
   core.cpp 里的 declare_parameter<int> 类型冲突，导致节点启动即抛异常。
2. 参数合并为单个 dict 传入，便于统一管理。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='底盘串口设备，T110 默认 /dev/ttyUSB0'),
        DeclareLaunchArgument(
            'serial_baudrate', default_value='115200',
            description='底盘串口波特率，T110 为 115200'),
        DeclareLaunchArgument(
            'robot_namespace', default_value='tianracer'),

        Node(
            package='tianbot_core',
            executable='tianbot_core',
            output='screen',
            namespace=LaunchConfiguration('robot_namespace'),
            parameters=[{
                'serial_port': LaunchConfiguration('serial_port'),
                'serial_baudrate': ParameterValue(
                    LaunchConfiguration('serial_baudrate'), value_type=int),
                'type': 'ackermann',
                'type_verify': False,
                'publish_tf': True,
                'base_frame': 'base_link',
                'odom_frame': 'odom',
                'imu_frame': 'imu_link',
            }],
        ),
    ])
