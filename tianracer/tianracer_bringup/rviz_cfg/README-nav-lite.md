# 导航 rviz 配置（lite 版）

从 `tianracer_rviz/rviz_cfg/nav2_namespaced_view.rviz` 派生，做了三处改动。

## 为什么需要 lite 版

`nav2.launch.py` 自带的 `nav2_namespaced_view.rviz` 在 IQ8 上跑 30 fps 全图层时，
rviz2 单进程吃 **287% CPU**（8 核的 2.9 核），导致 message filter 队列溢出：

```
[rviz2]: Message Filter dropping message: frame 'tianracer/odom'
         for reason 'discarding message because the queue is full'
```

连 TF 消息都被丢弃后，Map 图层永远等不到 transform，**地图完全不显示**
（日志里没有 `Trying to create a map of size`）。

降到 10 fps + 关掉 4 个重图层后：
- `queue is full` 从持续刷 → **0 次**
- 出现 `Trying to create a map of size 271 x 591 using 1 swatches`
- 地图正常显示

## 改了什么

| 项 | 原值 | lite 值 | 原因 |
|---|---|---|---|
| `Frame Rate` | 30 | **10** | 软件渲染（llvmpipe）下 30 fps 吃满 2.9 核 |
| `TF` 图层 | — | **关** | 帧数多，每帧画坐标轴，CPU 开销大 |
| `RobotModel` | — | **关** | 需要 `robot_description`，本工程没起 `robot_state_publisher` |
| `ParticleCloud` | — | **关** | 几千个粒子箭头，只在调 amcl 时有用 |
| `Path`（两条） | — | **关** | 规划路径在验证时再开 |
| `<robot_namespace>` | 占位符 | **`/tianracer/`** | 本文件用于手动起 rviz，不经 launch 的 ReplaceString |
| `Fixed Frame` | `map` | **`tianracer/map`** | 真实帧名带前缀；手动起 rviz 不会传 `-f` 覆盖 |

保留：`Grid` / `LaserScan` / `Map` / `global_costmap` / `local_costmap` /
`Navigation 2` 面板 / `Nav2 Goal` 工具。

## 怎么用

```bash
# 方式 1：不起 nav2 自带的 rviz，手动起这一份
ros2 launch tianracer_navigation2 nav2.launch.py use_rviz:=False
ros2 run rviz2 rviz2 -d ~/tianracer_ws/install/tianracer_bringup/share/tianracer_bringup/rviz_cfg/nav_lite.rviz \
  --ros-args -r __ns:=/tianracer
```

> `--ros-args -r __ns:=/tianracer` **不能省**。少了它会报
> `rviz2: Unknown option 'r'`（`-r` 被 rviz 自己解析了）。
> 而且 Navigation 2 面板用相对 action 名，不在 `/tianracer` 下会找不到
> `follow_waypoints`。

## 想恢复某些图层

在 rviz 的 Displays 面板里勾上即可，或改本文件的 `Enabled:` 值。
调 amcl 时开 `ParticleCloud`，看规划时开 `Path`。

## 生成方式

`_ref/make_nav_lite_rviz.sh` 从原配置自动派生，改原配置后可重新生成。
