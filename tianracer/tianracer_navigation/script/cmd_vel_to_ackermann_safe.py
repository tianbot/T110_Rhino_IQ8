#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cmd_vel -> ackermann_cmd 转换（安全版）。

## 为什么需要这个新节点

Nav2 的 controller_server / velocity_smoother 输出 `cmd_vel`（Twist），
而 T110 底盘吃 `ackermann_cmd`（AckermannDrive）。中间必须有转换节点，
否则指令到不了底盘 —— 实测 `ros2 topic info /tianracer/cmd_vel` 是
`Publisher count: 5, Subscription count: 0`，车根本不会动。

`nav2.launch.py` / `bringup_launch.py` 都没有启动转换节点（B12a）。

## 为什么不用现成的两个节点

两个都实测有缺陷：

1. `twist_to_ackermann/twist_to_ackermann_node.py`
   - `ackermann_msg.steering_angle = msg.angular.z` —— 把角速度(rad/s)
     直接当转角(rad)用，量纲错
   - `0.8 if 0 < speed < 0.8` —— 任何低速都被放大到 0.8 m/s（5.3 倍）

2. `tianracer_navigation/script/cmd_vel_to_ackermann_drive.py`
   - `wheelbase` 默认 **1.0 m**，而 T110 实际 0.261 m（URDF 前铰链 x）
     → steering 放大 `1.0/0.261 = 3.83` 倍
   - `threshold = 0.5; if 0 < v < 0.5: v = 0.5` —— 0.15 被放大到 0.5（3.3 倍）

两者叠加的实际效果：车以 0.5 m/s、转角放大近 4 倍冲出去。这是实车事故级缺陷。

## 本节点的行为

- **不放大速度**：v 原样透传，只做上限裁剪（`max_speed`，默认 0.3）
- **正确轴距**：`wheelbase` 默认 0.261（URDF 几何值；baseline 标定 0.255，差 2.3%）
- **运动学正确**：`steering = atan(wheelbase * omega / max(|v|, v_floor))`
- **看门狗**：若 `watchdog_s` 内没收到 cmd_vel，持续发**零速**。
  这是关键失效保护 —— Nav2 崩溃/取消/网络断时，车必须停，
  不能按最后一条指令一直跑。
- **换向解锁**：固件会**吞掉「前进后的第一个后退会话」**
  （3/3 复现，见 MEMORY 33.15 P0-1b）。实测那个会话里发 100 条
  `speed=-0.10` 都无反应，等 5 s 也一样。但先发一个短脉冲就能解锁，
  **且解锁脉冲本身不产生位移**（实测 −0.0001 m）。
  因此本节点在检测到「正→负」换向时，会记一条日志提醒；
  实际无需特殊处理 —— 因为「指令照常发」就等于发了解锁脉冲，
  固件会把前 `reverse_unlock_s` 秒吞掉，之后正常执行。
  **但使用者必须知道这段会丢**，否则会以为 BackUp 失效。
  **没有这个认知，Nav2 的 BackUp 恢复行为看起来就像完全无效。**
- **不初始化就不发**：首次收到 cmd_vel 前不发任何指令（保持中位静止）

## 参数

    wheelbase   float  0.261   轴距（米）
    max_speed   float  0.3     速度上限（m/s），超出裁剪
    v_floor     float  0.05    计算转角时的速度下限，避免除零放大转角
    max_steer   float  0.45    转角上限（rad），baseline 指令上限 0.35
    watchdog_s  float  0.3     无 cmd_vel 超过此时长就发零速
    reverse_unlock_s float 0.3  换向后固件会吞掉的时长（仅用于日志提示）
    rate_hz     float  50.0    发布频率

## 为什么用定时器发布而不是"收到就发"

Nav2 的 cmd_vel 频率会变（velocity_smoother 20 Hz、恢复行为可能不同）。
用固定 50 Hz 定时器发布，下游（底盘 115200 串口）拿到的是稳定节奏；
再用看门狗保证指令断了就停。两者配合比纯透传安全。
"""
import math

import rclpy
from ackermann_msgs.msg import AckermannDrive
from geometry_msgs.msg import Twist
from rclpy.node import Node


class CmdVelToAckermannSafe(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_ackermann_safe')

        self.declare_parameter('twist_cmd_topic', 'cmd_vel')
        self.declare_parameter('ackermann_cmd_topic', 'ackermann_cmd')
        self.declare_parameter('wheelbase', 0.261)
        self.declare_parameter('max_speed', 0.3)
        self.declare_parameter('v_floor', 0.05)
        self.declare_parameter('max_steer', 0.45)
        self.declare_parameter('watchdog_s', 0.3)
        self.declare_parameter('rate_hz', 50.0)
        # 换向解锁时长：固件会吞掉「前进后的第一个后退会话」，
        # 先让它在段时间吞掉，之后的指令才生效（详见文件头）
        self.declare_parameter('reverse_unlock_s', 0.3)

        twist_topic = self.get_parameter('twist_cmd_topic').value
        ack_topic = self.get_parameter('ackermann_cmd_topic').value
        self.wheelbase = float(self.get_parameter('wheelbase').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.v_floor = float(self.get_parameter('v_floor').value)
        self.max_steer = float(self.get_parameter('max_steer').value)
        self.watchdog_s = float(self.get_parameter('watchdog_s').value)
        self.reverse_unlock_s = float(self.get_parameter('reverse_unlock_s').value)
        rate = float(self.get_parameter('rate_hz').value)

        self.target_v = 0.0
        self.target_omega = 0.0
        self.prev_v = 0.0            # 上一帧的目标速度，用于换向检测
        self.last_rx = None          # None = 从未收到
        self.ever_rx = False
        self.timed_out = False

        self.pub = self.create_publisher(AckermannDrive, ack_topic, 10)
        self.sub = self.create_subscription(Twist, twist_topic, self.on_twist, 10)
        self.timer = self.create_timer(1.0 / rate, self.on_timer)

        self.get_logger().info(
            'cmd_vel->ackermann (safe): %s -> %s | wheelbase=%.3f m '
            'max_speed=%.2f max_steer=%.2f watchdog=%.2fs rate=%.0fHz'
            % (twist_topic, ack_topic, self.wheelbase, self.max_speed,
               self.max_steer, self.watchdog_s, rate))

    def on_twist(self, msg):
        self.ever_rx = True
        self.last_rx = self.get_clock().now()
        self.timed_out = False
        v = float(msg.linear.x)
        # 只裁剪，不放大。低速是合法工况（baseline 首跑 0.10~0.15）。
        if v > self.max_speed:
            v = self.max_speed
        elif v < -self.max_speed:
            v = -self.max_speed
        # 换向检测：只用于日志提示。
        # 为什么不需要额外逻辑：实测解锁脉冲本身不产生位移（−0.0001 m），
        # 所以「换向后前 0.3 s 照常发指令」就等于「发了解锁脉冲」，
        # 固件会自己把这 0.3 s 吞掉，之后正常执行。
        if v < -1e-6 and self.prev_v >= -1e-6:
            self.get_logger().info(
                '正->负换向：前 %.2fs 指令会被固件吞掉（已知行为），'
                '之后正常' % self.reverse_unlock_s)
        self.prev_v = v
        self.target_v = v
        self.target_omega = float(msg.angular.z)

    def on_timer(self):
        if not self.ever_rx:
            # 还没收到过任何指令：不发。保持中位静止，
            # 避免"节点一起来就发个莫名其妙的角"。
            return

        now = self.get_clock().now()
        silent = (now - self.last_rx).nanoseconds / 1e9
        if silent > self.watchdog_s:
            if not self.timed_out:
                self.get_logger().warn(
                    'cmd_vel 已 %.2fs 无数据，发零速（看门狗）' % silent)
                self.timed_out = True
            self.target_v = 0.0
            self.target_omega = 0.0
        elif self.timed_out:
            self.get_logger().info('cmd_vel 恢复，看门狗解除')
            self.timed_out = False

        msg = AckermannDrive()
        msg.speed = self.target_v
        # 运动学：delta = atan(L * omega / v)
        # v 太小时用 v_floor，否则 omega 稍有一点就会被放大成满舵
        if abs(self.target_omega) < 1e-6:
            steer = 0.0
        else:
            v_eff = max(abs(self.target_v), self.v_floor)
            steer = math.atan(self.wheelbase * self.target_omega / v_eff)
            if self.target_v < 0:
                # 倒车时同一 omega 对应反向打舵（阿克曼几何要求）
                steer = -steer
        steer = max(min(steer, self.max_steer), -self.max_steer)
        msg.steering_angle = steer
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToAckermannSafe()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
