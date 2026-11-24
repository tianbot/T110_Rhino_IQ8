# REF: https://github.com/danzimmerman/dz_launch_examples/blob/rolling/launch/opaque_multi_nodes.launch.py

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction

default_namespace = os.environ.get("TIANBOT_NAME", "")
# 2026-11-24 修正：原来空值被替换成 "/"，会把这个值当 prefix 传给 xacro，
# 渲染出 "//base_link" 这类帧名。与 tianracer_description.launch.py 保持一致，
# 空就是空（无前缀），不要补斜杠。
default_base = os.environ.get("TIANRACER_BASE", "standard")
default_lidar = os.environ.get("TIANRACER_LIDAR", "richbeam")
# 启动时打印实际生效的参数，便于排查（原来直接 print 到 stdout，改成只在这里一次）
print("namespace: {}, base: {}, lidar: {}".format(default_namespace, default_base, default_lidar))

def launch_setup(context, *args, **kwargs):
    namespace = LaunchConfiguration("namespace", \
        default=default_namespace).perform(context)
    base = LaunchConfiguration("base", \
        default=default_base).perform(context)
    lidar = LaunchConfiguration("lidar", \
        default=default_lidar).perform(context)
    return_node = []

    if base == "compact":
        return_node.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory("tianracer_description"),\
                        'launch', 'tianracer_description.launch.py')
                ),
                launch_arguments=[
                    # 2026-11-24 修正：原来传的是模块级 default_namespace，
                    # 导致命令行传进来的 namespace 根本不生效（传了也用不到）。
                    ('namespace', namespace),
                    ('prefix', namespace)
                ]
            )
        )
    elif base == "standard":
        if 'osight' in lidar:
            return_node.append('')
        elif 'rplidar' in lidar:
            return_node.append('')
        elif 'richbeam' in lidar:
            return_node.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory("tianracer_description"),\
                        'launch', 'includes', 'standard_richbeam_tf.launch.py')
                ),
                launch_arguments=[
                    ('namespace', namespace)
                ]
            ))
        elif 'velodyne' in lidar:
            return_node.append('')
        elif 'rslidar' in lidar:
            return_node.append('')
    elif base == "fullsize":
        return_node.append('')
            
    return return_node


def generate_launch_description():
    
    declared_args = []

    declared_args.append(
        DeclareLaunchArgument(
            # 2026-11-24 修正：原文拼成 "namesapce"，拼错的参数名永远收不到
            # 命令行传进来的 namespace:=xxx。
            "namespace",
            default_value=default_namespace,
            description="robot name [tianracer_No1, tianracer_No2, tianracer_No3, ...]."
        )
    )

    declared_args.append(
        DeclareLaunchArgument(
            "base",
            default_value=default_base,
            description="compact, standard, fullsize, customized."
        )
    )

    declared_args.append(
        DeclareLaunchArgument(
            "lidar",
            default_value=default_lidar,
            description="osight, rplidar, velodyne, rslidar, richbeam."
        )
    )

    # print("namespace: {}, base: {}, lidar: {}".format(default_namespace, default_base, default_lidar))
    return LaunchDescription(
        declared_args + [OpaqueFunction(function=launch_setup)],
    )