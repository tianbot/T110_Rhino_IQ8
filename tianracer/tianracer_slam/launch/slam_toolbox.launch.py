import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import (AndSubstitution, LaunchConfiguration,
                                  NotSubstitution)
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from ament_index_python.packages import get_package_share_directory
from lifecycle_msgs.msg import Transition

default_namespace = os.environ.get("TIANBOT_NAME", "")
default_namespace = f"" if default_namespace == '' or default_namespace =='/' else default_namespace
default_base_frame = f"base_footprint" if default_namespace == '' else f"{default_namespace}/base_footprint"
default_map_frame = f"map" if default_namespace == '' else f"{default_namespace}/map"
default_odom_frame = f"odom" if default_namespace == '' else f"{default_namespace}/odom"


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    namespace = LaunchConfiguration('namespace')
    slam_params_file = LaunchConfiguration('slam_params_file')
    autostart = LaunchConfiguration('autostart')
    use_lifecycle_manager = LaunchConfiguration('use_lifecycle_manager')

    declare_use_sim_time_argument = DeclareLaunchArgument(
        'use_sim_time',
        # 2026-11-23 修正：原来默认 'true'。实车没有 /clock 发布者，
        # use_sim_time=true 会让节点时间戳停在 0，slam_toolbox 收不到有效
        # scan（TF 查询全部超时），表现为"起来了但一张图都不建"。
        default_value='false',
        description='Use simulation/Gazebo clock')

    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace", default_value=default_namespace, description="Top-level namespace"
    )

    declare_slam_params_file_cmd = DeclareLaunchArgument(
        'slam_params_file',
        # 2026-11-23 修正：原来指向 'config'，但 CMakeLists 安装的是 'param'，
        # 该目录在 install 里不存在 → 直接 FileNotFoundError 起不来。
        default_value=os.path.join(get_package_share_directory("tianracer_slam"),
                                   'param', 'mapper_params_online_async.yaml'),
        description='Full path to the ROS2 parameters file to use for the slam_toolbox node')

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically startup the slamtoolbox. '
                    'Ignored when use_lifecycle_manager is true.')

    declare_use_lifecycle_manager = DeclareLaunchArgument(
        'use_lifecycle_manager', default_value='false',
        description='Enable bond connection during node activation')

    # 2026-11-23 修正：slam_toolbox 的 async_slam_toolbox_node 是 **lifecycle 节点**。
    # 原来用普通 Node 启动，进程虽然活着，但一直停在 unconfigured：
    #   - 不订阅 scan
    #   - 不发布 /map
    #   - 不发布 map->odom TF
    # 实测 ros2 node info 只有 parameter_events，看起来"起来了"其实是死的。
    # 改用 LifecycleNode + 自动 configure/activate（照官方 online_async_launch.py）。
    start_async_slam_toolbox_node = LifecycleNode(
        parameters=[
          slam_params_file,
          {'use_sim_time': use_sim_time,
           'odom_frame': default_odom_frame,
           'map_frame': default_map_frame,
           'base_frame': default_base_frame,
           'map_name': f"map",
           # 相对名，在 namespace 下解析为 /<ns>/scan，
           # 与 amcl / costmap 的 scan_topic 保持一致
           'scan_topic': f"scan",
           'use_lifecycle_manager': use_lifecycle_manager,
          },
        ],
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace=namespace,
        output='screen')

    configure_event = EmitEvent(
        event=ChangeState(
          lifecycle_node_matcher=matches_action(start_async_slam_toolbox_node),
          transition_id=Transition.TRANSITION_CONFIGURE
        ),
        condition=IfCondition(AndSubstitution(autostart,
                                              NotSubstitution(use_lifecycle_manager)))
    )

    activate_event = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=start_async_slam_toolbox_node,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                LogInfo(msg="[LifecycleLaunch] Slamtoolbox node is activating."),
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(start_async_slam_toolbox_node),
                    transition_id=Transition.TRANSITION_ACTIVATE
                ))
            ]
        ),
        condition=IfCondition(AndSubstitution(autostart,
                                              NotSubstitution(use_lifecycle_manager)))
    )

    ld = LaunchDescription()

    ld.add_action(declare_use_sim_time_argument)
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_slam_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_lifecycle_manager)
    ld.add_action(start_async_slam_toolbox_node)
    ld.add_action(configure_event)
    ld.add_action(activate_event)

    return ld
