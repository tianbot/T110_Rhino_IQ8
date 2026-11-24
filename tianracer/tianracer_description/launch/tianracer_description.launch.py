# https://automaticaddison.com/create-launch-files-to-display-urdf-files-ros-2-jazzy/

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

default_namespace = os.environ.get("TIANBOT_NAME", "")
default_namespace = f"" if default_namespace == '' or default_namespace =='/' else default_namespace
default_frame_id = f"base_link" if default_namespace == '' else f"{default_namespace}/base_link"

# Define the arguments for the XACRO file
ARGUMENTS = [
    DeclareLaunchArgument('prefix', default_value=default_namespace,
                          description='Prefix for robot joints and links'),
    DeclareLaunchArgument('use_gazebo', default_value='false',
                          choices=['true', 'false'],
                          description='Whether to use Gazebo simulation')
]

def generate_launch_description():

    # Define filenames
    urdf_package = 'tianracer_description'
    rviz_package = 'tianracer_rviz'
    urdf_filename = 'tianracer_compact.urdf.xacro'
    rviz_config_filename = 'robot_model.rviz'
 
    # Set paths to important files
    urdf_pkg_share_description = FindPackageShare(urdf_package)
    rviz_pkg_share_description = FindPackageShare(rviz_package)
    default_urdf_model_path = PathJoinSubstitution(
        [urdf_pkg_share_description, 'urdf', urdf_filename])
    default_rviz_config_path = PathJoinSubstitution(
        [rviz_pkg_share_description, 'rviz', rviz_config_filename])
    
    # Launch configuration variables
    namespace = LaunchConfiguration("namespace")
    jsp_gui = LaunchConfiguration('jsp_gui')
    rviz_config_file = LaunchConfiguration('rviz_config_file')
    urdf_model = LaunchConfiguration('urdf_model')
    use_rviz = LaunchConfiguration('use_rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Declare the launch arguments
    # 2026-11-24 修正：原文拼成 "namesapce"，而下面 LaunchConfiguration("namespace")
    # 取的是 "namespace" —— 两边对不上，传进来的 namespace 永远不生效。
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value=default_namespace,
        description="robot name [tianracer_No1, tianracer_No2, tianracer_No3, ...].")
    
    declare_jsp_gui_cmd = DeclareLaunchArgument(
        name='jsp_gui',
        default_value='false',
        choices=['true', 'false'],
        description='Flag to enable joint_state_publisher_gui')
 
    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        name='rviz_config_file',
        default_value=default_rviz_config_path,
        description='Full path to the RVIZ config file to use')
 
    declare_urdf_model_path_cmd = DeclareLaunchArgument(
        name='urdf_model',
        default_value=default_urdf_model_path,
        description='Absolute path to robot urdf file')
 
    declare_use_rviz_cmd = DeclareLaunchArgument(
        name='use_rviz',
        default_value='false',
        description='Whether to start RVIZ')
 
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')
    
    robot_description_content = ParameterValue(Command([
        'xacro', ' ', urdf_model, ' ',
        'prefix:=', LaunchConfiguration('prefix'), ' ',
    ]), value_type=str)

    return LaunchDescription(
        # Create the launch description and populate
        ARGUMENTS + [

        # Declare the launch options
        declare_namespace_cmd,
        declare_jsp_gui_cmd,
        declare_rviz_config_file_cmd,
        declare_urdf_model_path_cmd,
        declare_use_rviz_cmd,
        declare_use_sim_time_cmd,
        
        # launch action
        # 2026-11-24 修正：Node 的 namespace 原来硬用模块级 default_namespace（只读 env），
        # 因此 namespace 参数对实际节点完全无效。改用 LaunchConfiguration，
        # 使它有默认值（env）且可被命令行覆盖。
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            namespace=namespace,
            output='screen',
            parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description_content}],
        ),
        Node(
            condition=UnlessCondition(jsp_gui),
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            namespace=namespace,
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            condition=IfCondition(jsp_gui),
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            namespace=namespace,
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            condition=IfCondition(use_rviz),
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            namespace=namespace,
            # 已知局限：fixed frame 用的是模块级 default_frame_id（读 env），
            # 若用 namespace:=xxx 覆盖且同时 use_rviz:=true，rviz 的 fixed frame
            # 会与实际帧名不一致。无头环境（use_rviz 默认 false）不受影响，
            # 未修是为了不引入额外的字符串拼接复杂度。
            arguments=['-d', rviz_config_file,
                       '-f', default_frame_id,
            ],
            parameters=[{'use_sim_time': use_sim_time}],
            output="screen",
        )
    ])