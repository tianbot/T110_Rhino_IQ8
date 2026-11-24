#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import math
from geometry_msgs.msg import Twist
from ackermann_msgs.msg import AckermannDrive

# 2026-11-24：RCLError 只存在于私有模块，且是 RuntimeError 子类。
# 降级到 RuntimeError 是为了 rclpy 小版本差异不会让节点起不来；
# 代价是降级后捕获面变宽（比崩溃退出好）。
try:
    from rclpy._rclpy_pybind11 import RCLError  # noqa: F401
except ImportError:  # pragma: no cover
    RCLError = RuntimeError

class CmdVelToAckermann(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_ackermann_drive')
        
        # Declare parameters
        self.declare_parameter('twist_cmd_topic', 'cmd_vel')
        self.declare_parameter('ackermann_cmd_topic', 'ackermann_cmd')
        # 2026-11-24 修正：原来默认 1.0 m，而 T110 实际轴距 0.261 m
        # （URDF left_steering_hinge x=0.261，后轮 x=0）。
        # 用 1.0 会让 steering 放大 1.0/0.261 = 3.83 倍：
        #   指令 omega=0.2、v=0.15 时，正确转角 0.335 rad，用 1.0 算出 0.927 后被夹到 0.7
        # 实车会急剧转向。本节点被 tianracer_bringup.launch.py 引用，
        # 而那个 launch 没有 DeclareLaunchArgument 可覆盖，只能改默认值。
        self.declare_parameter('wheelbase', 0.261)
        
        # Get parameters
        twist_cmd_topic = self.get_parameter('twist_cmd_topic').get_parameter_value().string_value
        ackermann_cmd_topic = self.get_parameter('ackermann_cmd_topic').get_parameter_value().string_value
        self.wheelbase = self.get_parameter('wheelbase').get_parameter_value().double_value
        
        # Internal state
        self.current_v = 0.0
        self.current_steering = 0.0
        self.has_received_data = False
        
        # Publisher and Subscriber
        self.pub = self.create_publisher(AckermannDrive, ackermann_cmd_topic, 10)
        self.sub = self.create_subscription(Twist, twist_cmd_topic, self.cmd_callback, 10)
        
        # Timer (50Hz)
        self.timer = self.create_timer(1.0/50.0, self.timer_callback)
        
        self.get_logger().info(f"Node started at 50Hz. Wheelbase: {self.wheelbase}")

    def convert_trans_rot_vel_to_steering_angle(self, v, omega, wheelbase):
        if omega == 0:
            return 0.0
        
        if v == 0:
            v_eff = 0.1
        else:
            v_eff = v
            
        steering = math.atan(wheelbase * omega / v_eff)
        return steering

    def cmd_callback(self, msg):
        self.has_received_data = True
        v = msg.linear.x
        omega = msg.angular.z
        
        # Calculate steering angle
        self.current_steering = self.convert_trans_rot_vel_to_steering_angle(v, omega, self.wheelbase)
        
        # Velocity threshold clamping logic
        # 2026-11-24 修正：原来 threshold=0.5，把 0~0.5 m/s 的任何速度
        # 抬到 0.5 m/s（3.3 倍）。nav2 首跑用的是 0.10~0.15，会被放大到 0.5。
        # 低速是合法工况，不应该被抬到高速；这里改为只做上限保护。
        max_v = 0.30
        if v > max_v:
            v = max_v
        elif v < -max_v:
            v = -max_v
        self.current_v = v

    def timer_callback(self):
        if self.has_received_data:
            msg = AckermannDrive()
            msg.speed = self.current_v
            msg.steering_angle = self.current_steering
            self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToAckermann()
    try:
        # 2026-11-24 修正：spin 前判 ok()。
        # 与雷达 C++ 节点（lakibeam1_scan.cpp）的修法一致：
        # SIGINT 时 rclpy 的 signal handler 可能先把 context shutdown 掉，
        # 之后再调 spin 就会在 WaitSet 初始化时抛 RCLError：
        #   failed to initialize wait set: the given context is not valid
        # 该异常不是 KeyboardInterrupt，原来会直接逸出，进程以 exit code 1 死，
        # launch 日志里就是一条假 ERROR（“process has died”）。
        if rclpy.ok():
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        # context 已失效，属正常退出路径（同上）
        pass
    finally:
        # 2026-11-24 修正：Ctrl-C 时 SIGINT 常常延迟到 destroy_node() 内部
        # 才被 Python 抛成 KeyboardInterrupt，退出码变成 -2，
        # launch 日志里留下一条假 ERROR（“process has died”），
        # 会和真正的崩溃混在一起，掩盖问题。这里吞掉这个退出期异常。
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        except Exception:
            # 进程即将退出，destroy 失败无实际影响；不打印以免打断日志。
            pass
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
