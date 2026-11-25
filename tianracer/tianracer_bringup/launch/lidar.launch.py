import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# 2026-11-25 修正：namespace 默认值改为读环境变量 TIANBOT_NAME，
# 与其他 launch（tianracer_core / tianracer_bringup / slam_toolbox /
# tianracer_navigation2）保持一致。
#
# 原来这里写死 default=''，导致单独起雷达时必须手写
#   ros2 launch tianracer_bringup lidar.launch.py namespace:=tianracer
# 漏写就会出现「节点名无 tianracer. 前缀、frame_id 变 /laser、
# 话题发到 /scan 而非 /tianracer/scan」——nav2/amcl 永远收不到激光。
# 这个坑在 MEMORY 31.3 / SELF_TEST 第 2 节里记了两次，都是人肉记住的。
#
# 现在 ros2env.sh 已经 export TIANBOT_NAME=tianracer，默认就对了。
#
# 需要**无命名空间**时不能写 `namespace:=`（ros2 launch 会报
#   malformed launch argument 'namespace:=', expected format '<name>:=<value>'），
# 正确做法是临时清空环境变量：
#   TIANBOT_NAME= ros2 launch tianracer_bringup lidar.launch.py
# 实测：节点名 /richbeam_lidar_node0、话题 /scan、frame_id laser（无前导斜杠）
default_namespace = os.environ.get("TIANBOT_NAME", "")
# 与 tianracer_core.launch.py 一致：空串和 "/" 都视为「无命名空间」
if default_namespace == '/':
    default_namespace = ''


def launch_setup(context, *args, **kwargs):
    """在 context 里解析出 namespace 后，再拼 frame_id。

    为什么用 OpaqueFunction 而不是直接把 [namespace, "/laser"] 传给子 launch：
      [namespace, "/laser"] 在 namespace 为空时会拼成 "/laser"（带前导斜杠），
      是非法帧名。而且显式传 namespace:=foo 时，frame_id 也不会跟着变 foo/laser。
      在运行时解析才能保证两者始终一致。
    """
    lidar = os.environ.get("TIANRACER_LIDAR", "oradar_lidar")
    model = os.environ.get("TIANRACER_LIDAR_MODEL", "ms200")
    serial_port = os.environ.get("TIANRACER_LIDAR_PORT", "/dev/tianbot_lidar")

    ns = LaunchConfiguration('namespace').perform(context)
    log_level = LaunchConfiguration('log_level').perform(context)

    # frame_id：显式传了就用显式的，否则按 namespace 推导
    explicit_fid = LaunchConfiguration('frame_id').perform(context)
    if explicit_fid:
        frame_id = explicit_fid
    else:
        frame_id = 'laser' if ns == '' else f'{ns}/laser'

    actions = []

    # 2D Lidar
    if "rplidar" in lidar:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("tianracer_bringup"),
                'launch', 'includes', 'lidar', 'rplidar.launch.py')),
            launch_arguments={'model': model,
                              'frame_id': frame_id
                              }.items(),
        ))
    elif "richbeam" in lidar:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("tianracer_bringup"),
                'launch', 'includes', 'lidar', 'richbeam_lidar.launch.py')),
            launch_arguments={'namespace': ns,
                              'frame_id': frame_id,
                              'log_level': log_level
                              }.items(),
        ))
    elif "oradar_lidar" in lidar:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("tianracer_bringup"),
                'launch', 'includes', 'lidar', 'oradar.launch.py')),
            launch_arguments={'namespace': ns,
                              'serial_port': serial_port
                              }.items(),
        ))
    elif "osight" in lidar:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("tianracer_bringup"),
                'launch', 'includes', 'lidar', 'osight_iexxx.launch.py')),
            launch_arguments={'namespace': ns}.items(),
        ))

    # 3D lidar
    elif "velodyne" in lidar:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("tianracer_bringup"),
                'launch', 'includes', 'lidar', 'velodyne.launch.py')),
            launch_arguments={'namespace': ns}.items(),
        ))

    elif "rslidar" in lidar:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("tianracer_bringup"),
                'launch', 'includes', 'lidar', 'rslidar.launch.py')),
            launch_arguments={'namespace': ns}.items(),
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        # 显式声明，这样 `ros2 launch ... --show-args` 能看到这三个参数
        DeclareLaunchArgument(
            'namespace',
            default_value=default_namespace,
            description='机器人命名空间。默认取环境变量 TIANBOT_NAME'
                        '（ros2env.sh 里是 tianracer）。要无命名空间请用 '
                        'TIANBOT_NAME= ros2 launch ...（不能传空值，会报 malformed）'),
        DeclareLaunchArgument(
            'frame_id',
            default_value='',
            description='激光帧名。留空则按 namespace 自动推导：'
                        '有命名空间时 <ns>/laser，无命名空间时 laser'),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='雷达节点日志级别（info / debug）。'
                        'debug 会每帧打印，排查卡顿时用'),
        OpaqueFunction(function=launch_setup),
    ])
