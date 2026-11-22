# T110 Rhino IQ8

Tianbot T110 阿克曼小车的 ROS 2 源码，从 RDK X5（Ubuntu 22.04 + ROS 2 Humble）迁移到
犀牛派 RhinoPi IQ8（Ubuntu 24.04 + ROS 2 Jazzy）。

本仓库包含**车辆 ROS 2 软件**、**移植验收标准**与**车端部署配置**。
不含场地地图、实车数据采集、任何凭据。

## 包结构

| 包 | 作用 |
| --- | --- |
| `tianbot_core` | 底盘驱动。串口/UDP 通信、0xAA55 二进制协议解析、运动学模型（ackermann / differential / omni / rover） |
| `tianracer/tianracer_core` | T110 专用底盘节点（`tianboard`），发布 `odom` / `imu`，配套 EKF 参数 |
| `tianracer/tianracer_description` | 车型 URDF 与 mesh，提供 `base_footprint → base_link → imu_link/laser/camera_link` |
| `tianracer/tianracer_bringup` | 顶层 bringup、雷达/相机/摇杆 launch、env-hooks |
| `tianracer/tianracer_navigation2` | Nav2 参数与 launch |
| `tianracer/tianracer_slam` | SLAM Toolbox / gmapping launch |
| `Lakibeam_ROS2_Driver` | LakiBeam1 网口激光雷达驱动 |
| `vector_pursuit_controller` | 导航控制器插件 |
| `twist_to_ackermann` | `cmd_vel` → Ackermann 指令转换 |
| `webrtc_ros_bridge` | WebRTC 视频/遥测桥接 |
| `tf2_web_republisher_py` | TF 转 WebSocket，供前端使用 |

其他目录：

| 路径 | 内容 |
| --- | --- |
| `docs/porting-baseline.md` | T110 的能力包络：38 份实车报告、9 台车、3827 条测量统计出的参数区间与物理硬边界。用它判断移植结果是否合理。 |
| `docs/porting-acceptance.md` | 移植验收清单：P0 平台基础 / P1 传感器 / P2 运动能力 / P3 诊断能力 / P4 系统服务，逐项含判据与失败含义。 |
| `deploy/udev/` | 底盘串口按 CP2102 序列号绑定为 `/dev/tianbot_base`，并屏蔽 ModemManager 探测。 |
| `deploy/systemd/` | FPV 视频：`live777` WebRTC SFU + `ffmpeg-whip` 推流。 |
| `deploy/ros2env.sh` | 车辆环境变量（ROS_DOMAIN_ID、串口号、车型、雷达型号）。 |

## 相对上游的移植改动

以下改动针对 Jazzy + 新硬件的实际行为，逐条都有对应的故障现象。

### 1. 串口必须配成完整 raw 模式

`tianbot_core/src/serial.cpp`、`tianracer/tianracer_core/src/serial.cpp`

原代码只有：

```c
options.c_lflag |= ~(ICANON | ECHOE | ECHO | ISIG);   // 写成置位，等于几乎全开
```

这会启用行缓冲、回显和信号字符处理，`0x03`（= `PACK_TYPE_IMU_REPONSE` 中的字节）
会被内核当 Ctrl-C 吞掉，导致帧错位、持续 BCC error。
同时 `c_iflag` 的 `IXON/IXOFF` 未清，`0x11`/`0x13` 会被当软件流控字符丢弃。

正确写法（也是当前实现）：

```c
options.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL |
                     IXON | IXOFF | IXANY);
options.c_lflag &= ~(ICANON | ECHO | ECHOE | ECHONL | ISIG | IEXTEN);
```

另修正 `flow_ctrl == 2` 分支：`IXON/IXOFF/IXANY` 属于 `c_iflag`，原代码误写在
`c_cflag` 上（会误开 HUPCL/PARENB/CLOCAL）。

**这是静默故障**：bcc 错时 odom 仍能到 100 Hz，ROS 层看不出异常。
验收判据是原始字节的 bcc 错误恒为 0。

### 2. Jazzy 参数类型与未初始化参数

- `serial_baudrate` 在 launch 里是字符串，节点声明为 `int`。Jazzy 的类型校验比
  Humble 严格，会抛类型异常。用 `ParameterValue(..., value_type=int)` 修正。
- 对未初始化参数调用 `get_parameter` 在 Jazzy 下**抛异常**而非返回 false。
  `client_ip` 改为默认空串 + 判空。

### 3. 静态 TF 必须带命名空间前缀

`TIANBOT_NAME=tianracer` 时 launch 的 namespace 是 `tianracer`，底盘发布的
`odom` 是 `tianracer/odom → tianracer/base_link`，EKF 的 `base_link_frame` 是
`tianracer/base_footprint`。因此静态 TF 的 frame 必须同样带前缀，
否则 `robot_localization` 找不到变换会**静默丢弃输入**——话题存在但永不发布。

当前由 `tianracer_core.launch.py` 发布 4 条 TF，参数取自
`tianracer_description/urdf/tianracer_compact.urdf`：

| parent → child | xyz | rpy |
| --- | --- | --- |
| `base_footprint → base_link` | 0, 0, 0.0315 | 0 |
| `base_link → imu_link` | 0.22, 0, 0.1 | 0 |
| `base_link → laser` | 0.22409, -0.0018403, 0.1004 | 0 |
| `base_link → camera_link` | 0.27903, -0.00038675, 0.074128 | 0 |

### 4. 串口设备名用 udev 符号链接

CP2102（`10c4:ea60`，序列号 `1001`）按序列号绑定为 `/dev/tianbot_base`，
避免插拔顺序变化导致 `ttyUSB*` 漂移。同时设 `ID_MM_DEVICE_IGNORE=1`，
阻止 ModemManager 周期性探测串口、覆盖 termios。

## 构建

```bash
mkdir -p ~/tianracer_ws/src
# 将本仓库内容放到 ~/tianracer_ws/src
cd ~/tianracer_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

依赖（Jazzy）：`ackermann_msgs`、`robot_localization`、`nav2_common`、
`tf2_ros`、`tf2_geometry_msgs`、`cv_bridge`、`usb_cam`、`python3-aiortc`。

`tianracer_rdk`（地平线 DNN 专用）与 `tianracer_jetson`（Jetson 训练笔记）
不在本仓库的构建路径内。

## 运行

```bash
ros2 launch tianracer_core tianracer_core.launch.py \
  serial_port:=/dev/tianbot_base serial_baudrate:=115200

ros2 launch lakibeam1 lakibeam1_scan.launch.py
```

`TIANBOT_NAME`、`TIANRACER_BASE_PORT`、`TIANRACER_BASE_BAUDRATE`、
`TIANRACER_BASE`、`TIANRACER_LIDAR` 由 env-hooks 或 shell 环境提供。

## 已知限制

1. **`tianracer_core` 不处理电压回传帧**。`tianboard.cpp` 的 `case` 分支缺
   `PACK_TYPE_Voltage_RESPONSE`，`/voltage` 话题存在但永不发布。
   `tianbot_core` 版本有该分支。两条电压通道（主动查询 + 被动上报）目前只有一条可用。
2. **`tianbot_core` 的 `publish_tf` 默认值是 `true`**。直接 `ros2 run` 会与 EKF
   重复发布 `odom → base_link`。必须用 launch（其中显式设为 `false`），或改默认值。
3. **相机与 FPV 互斥**。ffmpeg 推流服务独占 UVC 设备，ROS 相机节点无法同时打开。
4. **`laser` 的 yaw 存在上游配置分歧**。URDF 与 `standard_richbeam_tf.launch.py`
   都是 `rpy=0`，而 ROS 1 遗留的 `compact_tf.launch.xml` 与 `standard_rplidar_tf`
   是 `yaw=π`。本仓库按 URDF/richbeam 取 0，**需在实车上用「前方放障碍物、
   观察 `/scan` 回波角度」确认**。若确为倒装，应同时修正 URDF。
5. **未完成实车落地验收**。速度跟踪、转向标定、整圈打滑率等需要在 ≥4×4 m
   平整场地实测，不属于本仓库能保证的范围。`docs/porting-acceptance.md` 中
   P2-2（转向标定）、P2-3（转圈互校）、P3（诊断能力）引用的辅助工具
   （`steer_calib.py`、`space_probe.py`、`expected_slip()`、`baseline.yaml`、
   `tb-verify`）目前未随仓库提供，这几项暂无法按原样执行。

## 许可

各包保留原有许可证（BSD 3-Clause / Apache-2.0，见各包 `LICENSE`）。
