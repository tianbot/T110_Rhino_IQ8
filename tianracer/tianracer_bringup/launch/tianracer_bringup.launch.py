import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

default_namespace = os.environ.get("TIANBOT_NAME", "")

def generate_launch_description():

    namespace = LaunchConfiguration(
        'namespace',
        default = f'{default_namespace}',
    )

    # 2026-11-24 修正：原来没有 DeclareLaunchArgument。
    # 后果：`ros2 launch ... --show-args` 看不到这个参数，容易被误认为
    # “不能覆盖”（LaunchConfiguration 实际仍会读命令行值，只是不透明）。
    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value=f'{default_namespace}',
        description='机器人命名空间，默认取环境变量 TIANBOT_NAME（ros2env.sh 里是 tianracer）',
    )

    # 2026-11-24 新增：雷达日志级别，单独一个参数。
    # 为什么叫 lidar_log_level 而不是 log_level：
    #   tianracer_core.launch.py 自己也有 log_level（同时作用于 tianbot_core
    #   和 ekf）。如果共用一个名字，一旦设 debug，底盘和 EKF 会输出海量
    #   DEBUG，反而更难看清。雷达排查和底盘排查不是同一件事。
    # 用法：ros2 launch ... lidar_log_level:=debug
    lidar_log_level = LaunchConfiguration('lidar_log_level')
    declare_lidar_log_level_cmd = DeclareLaunchArgument(
        'lidar_log_level',
        default_value='info',
        description='雷达节点日志级别。info=每帧不打印；debug=打印每帧帧号/周期',
    )

    return LaunchDescription([
        declare_namespace_cmd,
        declare_lidar_log_level_cmd,

        # chassis driver
        # 注意：base_footprint->base_link / base_link->imu|laser|camera
        # 这 4 条静态 TF 已由 tianracer_core.launch.py 手写发布，
        # 数值逐字取自 tianracer_description/urdf/tianracer_compact.urdf.xacro。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("tianracer_core"),
                'launch', 'tianracer_core.launch.py')),
            launch_arguments=[
                ('namespace', namespace)
            ]
        ),

        # TF boardcaster
        # 2026-11-24 修正：这里原本 include tianracer_tf.launch.py，
        # 它会再拉起 robot_state_publisher，把 URDF 里同一批 fixed joint
        # （base_footprint_to_base_link / base_link_to_imu /
        #  base_link_to_laser / base_link_to_camera）再发一遍。
        # 实测两套数值逐位相同，不会抖动，但 /tf_static 上同一变换有两
        # publisher，构成双真相源：以后只改 URDF 或只改手写 TF 任一处，
        # 就会出现静默偏差。全量启动只保留 core 那一套。
        # 需要 rviz 看模型或需要轮子 TF 时，单独执行：
        #   ros2 launch tianracer_description tianracer_tf.launch.py
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(os.path.join(
        #         get_package_share_directory("tianracer_description"),
        #         'launch', 'tianracer_tf.launch.py')),
        #     launch_arguments=[
        #         ('namespace', namespace)
        #     ]
        # ),

        # lidar driver (2D/3D)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("tianracer_bringup"),
                'launch', 'lidar.launch.py')),
            launch_arguments=[
                ('namespace', namespace),
                ('log_level', lidar_log_level),
            ]
        ),
        
        # RGBD Camera Driver
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(os.path.join(
        #         get_package_share_directory("tianracer_bringup"),
        #         'launch', 'rgbd_camera.launch.py')),
        #     launch_arguments=[
        #         ('namespace', namespace)
        #     ]
        # ),
        
        # # USB Driver
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(os.path.join(
        #         get_package_share_directory("tianracer_bringup"),
        #         'launch', 'usb_cam.launch.py')),
        #     launch_arguments=[
        #         ('namespace', namespace)
        #     ]
        # ),
        
        # webrtc Driver
        # 2026-11-24 修正：不再向这个 include 传 namespace。
        # bridge_node 的话题写在 config/stream_config.yaml 里，是绝对路径
        # （/tianracer/camera/image_raw 等），不随 namespace 变；
        # 传 namespace 只会让人误以为它会跟着变。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("webrtc_ros_bridge"),
                'launch', 'webrtc.launch.py')),
        ),

        # GPS driver
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(os.path.join(
        #         get_package_share_directory("tianracer_bringup"),
        #         'launch', 'gps.launch.py')),
        #     launch_arguments=[
        #         ('namespace', namespace)
        #     ]
        # ),

        # ROS Bridge
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(os.path.join(
        #         get_package_share_directory("tianracer_bringup"),
        #         'launch', 'bridge.launch.py')),
        #     launch_arguments=[
        #         ('namespace', namespace)
        #     ]
        # ),

        # Ackermann Mux
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(os.path.join(
        #         get_package_share_directory("tianracer_bringup"),
        #         'launch', 'ackermann_mux.launch.py')),
        #     launch_arguments=[
        #         ('namespace', namespace)
        #     ]
        # ),

        # Twist to Ackermann
        # Node(
        #     package='twist_to_ackermann',
        #     executable='twist_to_ackermann_node',
        #     name='twist_to_ackermann',
        #     namespace=namespace,
        #     output='screen',
        #     parameters=[
        #         {'cmd_vel_topic': 'cmd_vel'},
        #         {'drive_topic': 'ackermann_cmd'}
        #     ]
        # )

        Node(
            package='tianracer_navigation',
            executable='cmd_vel_to_ackermann_drive.py',
            name='twist_to_ackermann',
            namespace=namespace,
            output='screen',
        )

    ])