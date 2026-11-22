# T110 ROS 2 环境（Jazzy）
# 用法：source ~/ros2env.sh

source /opt/ros/jazzy/setup.bash

if [ -f ~/tianracer_ws/install/setup.bash ]; then
  source ~/tianracer_ws/install/setup.bash
fi

export ROS_DOMAIN_ID=42
export TIANBOT_NAME=tianracer
export TIANRACER_NAME=tianracer
export TIANRACER_BASE_PORT=/dev/ttyUSB0
export TIANRACER_BASE_BAUDRATE=115200
export TIANRACER_BASE=compact
export TIANRACER_LIDAR=richbeam_lidar

# 图形程序（rviz2 / rqt）需要指向 X 会话
export DISPLAY=:0
# XAUTHORITY 按实际图形会话填写，例如 /run/user/1000/gdm/Xauthority

echo "[ROS2] distro=$ROS_DISTRO  domain=$ROS_DOMAIN_ID  display=$DISPLAY"
