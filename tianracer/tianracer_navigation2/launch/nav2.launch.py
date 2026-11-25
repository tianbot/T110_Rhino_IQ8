import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node

default_namespace = os.environ.get("TIANBOT_NAME", "")
default_namespace = f"" if default_namespace == '' or default_namespace =='/' else default_namespace
default_frame_id = f"map" if default_namespace == '' else f"{default_namespace}/map"

def generate_launch_description():
    
    nav2_dir = os.path.join(get_package_share_directory('tianracer_navigation2'))
    map_share_dir = os.path.join(get_package_share_directory('tianracer_navigation2'), 'maps')
    path = Path(map_share_dir)
    map_src_dir =  Path(path.parents[4], "src/tianracer", *path.parts[-2:])
    nav2_launch_file_dir = os.path.join(get_package_share_directory('tianracer_navigation2'),'launch')
    rviz_config_file = os.path.join(get_package_share_directory('tianracer_rviz'),'rviz_cfg','nav2_namespaced_view.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    use_rviz = LaunchConfiguration('use_rviz', default='true')
    use_namespace = LaunchConfiguration('use_namespace', default='true')
    use_map = LaunchConfiguration('use_map', default='tianbotoffice_602')
    use_planner = LaunchConfiguration('use_planner', default='navfn_dwb')
    # 2026-11-23 新增：cmd_vel -> ackermann_cmd 转换。默认开启。
    # 没有它，Nav2 输出的 cmd_vel 没有任何订阅者，车轮不会动（B12）。
    use_ackermann_convert = LaunchConfiguration('use_ackermann_convert', default='true')
    # 轴距：URDF 前转向铰链 x=0.261 m（baseline 实测标定 0.255，差 2.3%）
    wheelbase = LaunchConfiguration('wheelbase', default='0.261')
    # 速度上限：与 desired_linear_vel 互为兜底。T110 首跑 0.10~0.15
    max_speed = LaunchConfiguration('max_speed', default='0.3')

    # https://answers.ros.org/question/358655/ros2-concatenate-string-to-launchargument/
    namespace = LaunchConfiguration(
        'namespace',
        default = f'{default_namespace}'
    )

    map_dir = LaunchConfiguration(
        'map',
        default = [map_src_dir, '/', use_map, '.yaml']
    )
    
    param_dir = LaunchConfiguration(
        'params_file',
        default = [nav2_dir, '/params/', use_planner, '_nav2_params.yaml']
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time',default_value=use_sim_time,description='Use simulation (Gazebo) clock if true'),
            DeclareLaunchArgument('use_rviz', default_value='True', description='Whether to start RVIZ'),
            DeclareLaunchArgument('map',default_value = map_dir,description = 'Full path to map file to load'),
            DeclareLaunchArgument('params_file',default_value = param_dir,description = 'Full path to param file to load'),
            DeclareLaunchArgument('use_ackermann_convert', default_value='true',
                                  description='Start cmd_vel -> ackermann_cmd converter ' +
                                              '(required for ackermann base, see B12)'),
            DeclareLaunchArgument('wheelbase', default_value='0.261',
                                  description='Wheelbase in meters (URDF: 0.261)'),
            DeclareLaunchArgument('max_speed', default_value='0.3',
                                  description='Hard speed cap for the converter (m/s)'),
            
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([nav2_launch_file_dir,'/bringup_launch.py']),
                launch_arguments = {
                    'namespace': namespace,
                    'use_namespace': use_namespace,
                    'use_composition': "False",
                    'map':map_dir,
                    'use_sim_time':use_sim_time,
                    'params_file':param_dir
                }.items(),
            ),

            # cmd_vel -> ackermann_cmd
            # 为什么需要：controller_server/velocity_smoother 发 Twist，
            # 底盘吃 AckermannDrive。原工程里 nav2.launch.py 没有这个转换，
            # 导致 /tianracer/cmd_vel 有 5 个 publisher、0 个 subscriber。
            # 不用现成的两个转换节点，它们会放大速度（0.15 -> 0.5/0.8）
            # 且 wheelbase 默认 1.0（实际 0.261），详见脚本头部注释。
            Node(
                package='tianracer_navigation',
                executable='cmd_vel_to_ackermann_safe.py',
                name='cmd_vel_to_ackermann_safe',
                namespace=namespace,
                output='screen',
                condition=IfCondition(use_ackermann_convert),
                parameters=[{
                    'twist_cmd_topic': 'cmd_vel',
                    'ackermann_cmd_topic': 'ackermann_cmd',
                    'wheelbase': wheelbase,
                    'max_speed': max_speed,
                    'v_floor': 0.05,
                    'max_steer': 0.45,
                    'watchdog_s': 0.3,
                    'rate_hz': 50.0,
                    'use_sim_time': use_sim_time,
                }],
            ),
            
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav2_launch_file_dir, 'rviz_launch.py')),
                condition=IfCondition(use_rviz),
                launch_arguments={
                    'namespace': namespace,
                    'use_sim_time': use_sim_time,
                    'rviz_config': rviz_config_file,
                }.items(),
            )
        ])
