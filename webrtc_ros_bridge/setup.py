from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'webrtc_ros_bridge'

setup(
    name=package_name,
    version='1.0.0',
    # 2026-11-24 修正：原来写死 packages=[package_name]，只装顶层包。
    # 这导致 core/ ros1/ ros2/ utils/ 四个子包全部没进安装目录，
    # 于是 entry_point `webrtc_ros_bridge.ros2.ros2_publisher:main` 必然
    # ModuleNotFoundError，bridge_node 一起就 exit 1。
    #
    # 注意：此前 HANDOFF/MEMORY 记成「本包缺 ros2/ 目录、从未完成 ROS 2 移植」，
    # 那是错的 —— src/webrtc_ros_bridge/ros2/ros2_publisher.py 一直存在，
    # 只是 setuptools 没打包。用 find_packages 一次性覆盖所有子包。
    packages=find_packages(where='src'),
    package_dir={'': 'src'},
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.py')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your-email@example.com',
    description='Bridge for streaming media from WebRTC servers to ROS2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bridge_node = webrtc_ros_bridge.ros2.ros2_publisher:main',
        ],
    },
)
