import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 默认命名空间取环境变量，与 tianracer_core / lidar / slam_toolbox / nav2 一致
default_namespace = os.environ.get("TIANBOT_NAME", "")
if default_namespace == '/':
    default_namespace = ''

# 建图专用总启动。一条命令起：底盘 + EKF + 静态 TF + 雷达 + cmd_vel 转换
# + slam_toolbox + rviz2。
# 键盘遥控**不在其中**（默认 use_teleop=false，ros2 launch 读不到键盘），
# 需另开终端 ros2 run，详见 use_teleop 参数说明。
#
# 为什么不用 tianracer_bringup.launch.py：
#   那个是「全功能」启动，会额外拉起 webrtc_ros_bridge（相机推流）。
#   实测（2026-11-25）bridge_node 常驻 42.6% CPU，而建图完全用不到图像；
#   更糟的是它把 CPU 抢走后 /tianracer/odom 掉到 76.5 Hz（基线 100 Hz），
#   SLAM 的里程计输入质量直接受牵连。建图期间应当关掉。
#
# 为什么转换节点用 cmd_vel_to_ackermann_safe.py 而不是 bringup 里那个
# cmd_vel_to_ackermann_drive.py：
#   后者没有看门狗，定时器每 20 ms 重发最后一条速度指令，松开按键车会一直走。
#   safe 版有 watchdog_s=0.3：遥控停下来 0.3 s 后自动发零速。
#   这是建图时「松手就能停」的关键，也顺手把之前记录的安全隐患消掉了。


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    use_rviz = LaunchConfiguration('use_rviz')
    use_teleop = LaunchConfiguration('use_teleop')
    use_converter = LaunchConfiguration('use_converter')
    lidar_log_level = LaunchConfiguration('lidar_log_level')
    rviz_config = LaunchConfiguration('rviz_config')
    slam_params_file = LaunchConfiguration('slam_params_file')
    ekf_params_file = LaunchConfiguration('ekf_params_file')

    bringup_share = get_package_share_directory('tianracer_bringup')
    core_share = get_package_share_directory('tianracer_core')
    slam_share = get_package_share_directory('tianracer_slam')

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace', default_value=default_namespace,
        description='机器人命名空间，默认取 TIANBOT_NAME（ros2env.sh 里是 tianracer）')

    declare_use_rviz_cmd = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='是否启动 rviz2。纯 SSH 无图形时可设 false')

    declare_use_teleop_cmd = DeclareLaunchArgument(
        'use_teleop', default_value='false',
        description='是否在这里起键盘遥控。**默认 false，因为 ros2 launch '
                    '会把 stdin 重定向，teleop 拿不到按键**（实测会打 '
                    'stdin is not a TTY）。遥控请另开终端跑：'
                    'ros2 run tianracer_teleop teleop_twist_keyboard.py '
                    '--ros-args -r __ns:=/tianracer')

    declare_use_converter_cmd = DeclareLaunchArgument(
        'use_converter', default_value='true',
        description='是否起 cmd_vel->ackermann 转换（带 0.3s 看门狗）。'
                    '用 keyboard_teleop.launch.py 遥控时必须保持 true，'
                    '并把那侧的 use_converter 设 false，否则两个转换器打架')

    declare_lidar_log_level_cmd = DeclareLaunchArgument(
        'lidar_log_level', default_value='info',
        description='雷达日志级别。debug 会每帧打印，排查卡顿时用')

    declare_rviz_config_cmd = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(bringup_share, 'rviz_cfg', 'mapping.rviz'),
        description='rviz 配置。默认已设 Fixed Frame=tianracer/map、'
                    'Map=tianracer/map、LaserScan=tianracer/scan、帧率 10')

    declare_slam_params_cmd = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(slam_share, 'param',
                                   'mapper_params_online_async.yaml'),
        description='slam_toolbox 参数文件')

    # 2026-11-25 新增：EKF 参数可覆盖。
    # 用途：将来做 1 米标定时改 process_noise_covariance，
    # 或调 imu0/odom0 的融合配置。
    #
    # 注：不要指望用这个参数消除 "Failed to meet update rate"。
    # 实测把 odom0_queue_size 10->2、imu0_queue_size 5->2 并没减少报错
    # （default 0 次 vs 小队列 1 次，属随机波动），根因不是消息积压。
    # 那条报错是 EKF 单次运算耗时超 1/frequency，不影响 20 Hz 输出 ——
    # 实测 1165 帧最大间隔 51.6 ms。详见 MEMORY 44.8。
    declare_ekf_params_cmd = DeclareLaunchArgument(
        'ekf_params_file',
        default_value=os.path.join(core_share, 'param', 'tianbot_ekf_params.yaml'),
        description='EKF 参数文件。默认用 tianracer_core 包内那份')

    # 1) 底盘 + EKF + 4 条静态 TF
    chassis = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            core_share, 'launch', 'tianracer_core.launch.py')),
        launch_arguments=[('namespace', namespace),
                          ('params_file', ekf_params_file)],
    )

    # 2) 雷达
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            bringup_share, 'launch', 'lidar.launch.py')),
        launch_arguments=[('namespace', namespace),
                          ('log_level', lidar_log_level)],
    )

    # 3) cmd_vel -> ackermann（带看门狗）
    converter = Node(
        package='tianracer_navigation',
        executable='cmd_vel_to_ackermann_safe.py',
        name='cmd_vel_to_ackermann_safe',
        namespace=namespace,
        output='screen',
        condition=IfCondition(use_converter),
        parameters=[{
            'twist_cmd_topic': 'cmd_vel',
            'ackermann_cmd_topic': 'ackermann_cmd',
            'wheelbase': 0.261,
            'max_speed': 0.30,
            'v_floor': 0.05,
            'max_steer': 0.45,
            'watchdog_s': 0.3,
            'rate_hz': 50.0,
            'use_sim_time': False,
        }],
    )

    # 4) SLAM（复用已修好的 launch：use_sim_time=false、
    #    param/ 目录、LifecycleNode + 自动 configure/activate）
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            slam_share, 'launch', 'slam_toolbox.launch.py')),
        launch_arguments=[('namespace', namespace),
                          ('slam_params_file', slam_params_file)],
    )

    # 5) rviz2
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': False}],
    )

    # 6) 键盘遥控。默认 false。
    # 实测：ros2 launch 会重定向 stdin，即使 emulate_tty=True，teleop 仍
    # 拿不到按键（脚本自己检测 sys.stdin.isatty() 并打警告）。
    # 所以遥控必须另开终端 ros2 run。这个参数只给「用管道/自动化喂指令」
    # 的场景留一个入口。
    teleop = Node(
        package='tianracer_teleop',
        executable='teleop_twist_keyboard.py',
        name='teleop_twist_keyboard',
        namespace=namespace,
        condition=IfCondition(use_teleop),
        emulate_tty=True,
        output='screen',
    )

    return LaunchDescription([
        declare_namespace_cmd,
        declare_use_rviz_cmd,
        declare_use_teleop_cmd,
        declare_use_converter_cmd,
        declare_lidar_log_level_cmd,
        declare_rviz_config_cmd,
        declare_slam_params_cmd,
        declare_ekf_params_cmd,
        chassis,
        lidar,
        converter,
        slam,
        rviz,
        teleop,
    ])
