"""
ROS2发布节点
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import cv2
from sensor_msgs.msg import Image, CompressedImage, CameraInfo
from cv_bridge import CvBridge
import numpy as np
import threading
import asyncio
import time
from ..core.stream_manager import StreamManager
from ..utils.config_loader import ConfigLoader


class ROS2PublisherNode(Node):
    """
    ROS2发布节点
    低耦合: 仅负责ROS2相关功能
    """

    def __init__(self):
        super().__init__('webrtc_ros_bridge')

        # 声明参数
        # 默认尝试从 install 目录获取
        default_config = 'config/stream_config.yaml'
        self.declare_parameter('config_path', default_config)
        config_path = self.get_parameter('config_path').value

        # 增强鲁棒性：如果路径不存在且是相对路径，尝试在包 share 目录查找
        import os
        if not os.path.exists(config_path) and not os.path.isabs(config_path):
            try:
                from ament_index_python.packages import get_package_share_directory
                share_dir = get_package_share_directory('webrtc_ros_bridge')
                possible_path = os.path.join(share_dir, config_path)
                if os.path.exists(possible_path):
                    self.get_logger().info(f"Resolved relative config path to: {possible_path}")
                    config_path = possible_path
                else:
                    # 尝试只用文件名
                    filename = os.path.basename(config_path)
                    possible_path_2 = os.path.join(share_dir, 'config', filename)
                    if os.path.exists(possible_path_2):
                        self.get_logger().info(f"Resolved config by filename to: {possible_path_2}")
                        config_path = possible_path_2
            except ImportError:
                pass
            except Exception as e:
                self.get_logger().warn(f"Failed to resolve config path: {e}")

        # 加载配置
        self.config = ConfigLoader.load(config_path)

        # CV Bridge
        self.bridge = CvBridge()

        # 2026-11-24 新增：frame_id 从配置读取，不再硬编码 "camera"。
        # 原代码写死 "camera"，而 TF 树里只有 tianracer/camera_link，
        # 下游拿 Image 做变换会报 "frame does not exist"，静默丢数据。
        self.frame_id = self.config['ros'].get('frame_id', 'camera_link')

        # 创建发布者
        # 2026-11-24 结论（实测）：三个 publisher 保持 reliable。
        # 曾把图像改成 best_effort 想换帧率，实测无改善（8.3 Hz，与 reliable 相同），
        # 却会让所有 reliable 订阅者报 QoS 不兼容、完全收不到数据。
        # 既然无收益，就不引入这个兼容性代价。
        #
        # 真正的瓶颈是大消息在 DDS 层的吞吐上限：
        #   Image 0.92 MB（640x480x3）：实测封顶 ~8 MB/s ≈ 8.7 Hz
        #   CompressedImage 22 KB：稳定 30 Hz
        #   CameraInfo（小）：30 Hz
        # 尝试过 FASTDDS_BUILTIN_TRANSPORTS=SHM / LARGE_DATA，均无改善，
        # 说明是 Gunyah 虚拟机里的 UDP 分片发送能力限制，不是配置问题。
        #
        # 因此对 raw 图像做频率节流（media.video.raw_max_hz），
        # 用低帧率换“不丢帧”—— reliable 下超过吞吐上限就会丢样。
        qos = int(self.config['performance']['queue_size'])
        raw_cfg = self.config['media']['video']
        self.raw_max_hz = float(raw_cfg.get('raw_max_hz', 5.0))
        self._raw_period = (1.0 / self.raw_max_hz) if self.raw_max_hz > 0 else 0.0
        self._last_raw_t = 0.0
        self._raw_skipped = 0

        self.image_pub = self.create_publisher(
            Image,
            self.config['ros']['image_topic'],
            qos
        )

        self. compressed_pub = self.create_publisher(
            CompressedImage,
            self.config['ros']['compressed_topic'],
            qos
        )

        self.camera_info_pub = self.create_publisher(
            CameraInfo,
            self. config['ros']['camera_info_topic'],
            qos
        )

        # 2026-11-24 新增：camera_info 的静态字段预先算好，每帧只改 stamp/尺寸。
        # 原代码建了 camera_info_pub 但从未 publish过，
        # 结果 /tianracer/camera/camera_info 话题存在但永远无数据，
        # 任何做去畸变/投影的下游都无法工作。
        self._ci_template = self._build_camera_info_template()
        self._ci_warned = False

        # 2026-11-24 新增：退出闸门。
        # 实测问题：SIGINT 后异步线程仍在回调 _publish_video，
        # 而主线程已开始 destroy_node()，于是 publish() 报
        #   [ERROR] Publish error: cannot use Destroyable because destruction was requested
        # 这是一条假 ERROR（实际已经退了），但会污染日志、干扰「ERROR=0」判据。
        # 在 destroy 里先置位，回调看到就立即返回。
        self._shutting_down = False

        # 流管理器
        self.stream_manager = StreamManager(self. config)
        self.stream_manager.set_video_publisher(self._publish_video)

        # 2026-11-24 新增：建流握手期降噪。
        #
        # WHEP 拉流是「半途接入」：bridge 连上时 live777 已在推 P 帧，
        # 而 SPS/PPS 只在 IDR 前发过一次。于是收到第一个 IDR 之前，
        # 每收到一个 slice 就打两行：
        #   [h264 @ ...] non-existing PPS 0 referenced
        #   [h264 @ ...] decode_slice_header error
        #
        # 实测：一次运行的 45 条 h264 错误全部集中在 bridge 启动后的头几秒
        # （日志第 51~95 行），之后彻底消失，图像正常（抽帧 3/3 成功）。
        # 所以这不是故障，是握手的必然产物。
        #
        # 做法：握手期把 FFmpeg 日志压到 FATAL，收到第一帧后恢复 ERROR。
        self._stream_ready = False
        self._stream_manager_decoder = getattr(self.stream_manager, 'decoder', None)
        if self._stream_manager_decoder is not None and hasattr(
                self._stream_manager_decoder, 'suppress_handshake_noise'):
            self._stream_manager_decoder.suppress_handshake_noise()

        # 异步事件循环
        self.loop = asyncio.new_event_loop()
        self.thread = None

        # 启动异步任务
        self._start_async_tasks()

    def _build_camera_info_template(self):
        """构造 CameraInfo 静态部分（K/D/畸变模型）。

        width/height 不在这里填 —— 每帧用真实图像尺寸覆盖。原因是：
        config 里写的 1280x720 与实际拉到的 640x480 不一致，
        若把 1280 当作图像宽度发出去，下游按它反投影会全体偏移。
        """
        ci = self.config.get('camera_info', {})
        msg = CameraInfo()
        msg.distortion_model = ci.get('distortion_model', 'plumb_bob')
        msg.d = [float(v) for v in ci.get('D', [])]
        k = ci.get('K')
        # K 必须是 9 个数（3x3 行优先），数量不对就当"未标定"处理
        if k and len(k) == 9:
            msg.k = [float(v) for v in k]
        else:
            msg.k = [0.0] * 9
        # 未标定则 r/p 也留零，避免下游误以为有标定
        msg.r = [1.0, 0.0, 0.0,
                 0.0, 1.0, 0.0,
                 0.0, 0.0, 1.0]
        msg.p = [msg.k[0], 0.0, msg.k[2], 0.0,
                 0.0, msg.k[4], msg.k[5], 0.0,
                 0.0, 0.0, 1.0, 0.0]
        return msg

    def _publish_video(self, img: np.ndarray, frame):
        """发布视频到ROS2（原始图 + 压缩图 + camera_info）"""
        # 退出期直接丢弃。
        #
        # 2026-11-24 第二轮修正：除了自己置的 _shutting_down，还必须看
        # rclpy.ok()。原因（实测）：SIGINT 时 rclpy 的 signal handler 会先
        # rclpy.shutdown()，而主线程的 spin 还要过一会儿才返回、才进
        # destroy_node()。这段空白期里异步线程继续 publish，每条都会报：
        #   [ERROR] Publish error: Failed to publish:
        #           publisher's context is invalid, at ./src/rcl/publisher.c:423
        # 实测 30 秒运行后 Ctrl-C，刷了 175 条这种 ERROR（双倍，因为
        # 日志本身也想发 rosout，也跟着失败），把退出过程完全淹没。
        if self._shutting_down or not rclpy.ok():
            return
        try:
            if not self.config['media']['video']['enabled']:
                return

            stamp = self.get_clock().now().to_msg()

            # 2026-11-24 新增：第一帧成功解出 -> 握手完成，恢复 ERROR 级别，
            # 让后续真解码故障可见。只做一次。
            if not self._stream_ready:
                self._stream_ready = True
                if self._stream_manager_decoder is not None and hasattr(
                        self._stream_manager_decoder, 'mark_stream_ready'):
                    self._stream_manager_decoder.mark_stream_ready()
                self.get_logger().info(
                    f'首帧解码成功 ({img.shape[1]}x{img.shape[0]})，'
                    f'已恢复 FFmpeg 错误日志（握手期降噪结束）')

            # 1) 原始图像（按 raw_max_hz 节流）
            now = time.monotonic()
            if self._raw_period <= 0.0 or (now - self._last_raw_t) >= self._raw_period:
                self._last_raw_t = now
                ros_image = self.bridge.cv2_to_imgmsg(img, encoding="bgr8")
                ros_image.header.stamp = stamp
                ros_image.header.frame_id = self.frame_id
                self.image_pub.publish(ros_image)
            else:
                self._raw_skipped += 1
                ros_image = None

            # 2) 压缩图像
            # 配置里 publish_compressed: true 原本完全没生效 ——
            # 建了 publisher 但从不发，话题永远是空的。
            if self.config['media']['video'].get('publish_compressed', False):
                quality = int(self.config['media']['video'].get('jpeg_quality', 80))
                ok, buf = cv2.imencode(
                    '.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
                if ok:
                    ci_msg = CompressedImage()
                    ci_msg.header.stamp = stamp
                    ci_msg.header.frame_id = self.frame_id
                    ci_msg.format = 'jpeg'
                    ci_msg.data = buf.tobytes()
                    self.compressed_pub.publish(ci_msg)

            # 3) camera_info
            # 尺寸优先用刚发布的 raw 图像；被节流时用当前帧的 shape（同源同尺寸）。
            info = CameraInfo()
            info.header.stamp = stamp
            info.header.frame_id = self.frame_id
            if ros_image is not None:
                info.height = int(ros_image.height)
                info.width = int(ros_image.width)
            else:
                info.height, info.width = int(img.shape[0]), int(img.shape[1])
            info.distortion_model = self._ci_template.distortion_model
            info.d = list(self._ci_template.d)
            info.k = list(self._ci_template.k)
            info.r = list(self._ci_template.r)
            info.p = list(self._ci_template.p)
            self.camera_info_pub.publish(info)

            # 只提醒一次：config 的 K 明显是按 1280x720 写的，
            # 与实际 640x480 不对应，属于未标定状态。
            if not self._ci_warned and self._ci_template.k[2] not in (0.0, info.width / 2.0):
                self._ci_warned = True
                self.get_logger().warn(
                    f"camera_info.K 的 cx={self._ci_template.k[2]:.1f} 与当前图像宽度 "
                    f"{info.width} 不匹配（K 来自 config，未按本机相机标定）。"
                    f"做测距/反投影前必须先标定，否则数值不可信。")

        except Exception as e:  # noqa: BLE001
            # context 失效后不要再打日志：logger 自己也要发 rosout，
            # 会再失败一次，变成双倍刷屏（实测）。
            if rclpy.ok() and not self._shutting_down:
                self.get_logger().error(f"Publish error: {e}")

    def _run_async_loop(self):
        """在独立线程中运行异步事件循环"""
        asyncio.set_event_loop(self.loop)

        # 启动流管理器
        for stream_config in self.config['streams']:
            self.loop.run_until_complete(
                self.stream_manager.start(stream_config)
            )

        # 保持循环运行
        self.loop.run_forever()

    def _start_async_tasks(self):
        """启动异步任务"""
        self.get_logger().info("Starting WebRTC ROS2 Bridge...")
        self.thread = threading.Thread(
            target=self._run_async_loop, daemon=True) # 已经是 daemon=True 了，这很好
        self.thread.start()

    def destroy_node(self):
        """清理资源"""
        # 先关闸门：让异步线程正在进行的回调立即返回，
        # 否则会报 cannot use Destroyable because destruction was requested
        self._shutting_down = True

        try:
            self.loop.call_soon_threadsafe(self.loop.stop)
        except RuntimeError:
            # loop 已关闭（连接阶段抛异常时会出现），无需再停
            pass
        # 2026-11-24 修正：原来是无超时 join()。若连接线程卡在
        # connect() / recv() 里，ros2 launch 发 SIGINT 后 bridge_node
        # 会永久挂住，整个 launch 无法退出（必须 -9）。
        # 线程是 daemon，超时就放弃，由进程退出回收。
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=3.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ROS2PublisherNode()

    try:
        # 2026-11-24 修正：spin 前判 ok()，并捕 RCLError。
        # 与 cmd_vel_to_ackermann_drive / lakibeam1_scan 同一类退出时序问题。
        if rclpy.ok():
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:  # noqa: BLE001
        # SIGINT 时 context 可能已失效，spin 内部会抛 RCLError
        # （failed to initialize wait set ... context is not valid）。
        # 这里不区分具体类型，因为退出期的任何异常都不应该影响退出码 ——
        # 但要把非退出期的情况区分出来，所以判 ok()。
        if rclpy.ok():
            node.get_logger().error(f"bridge spin failed: {exc}")
    finally:
        # 确保在销毁节点前停止异步线程
        node.destroy_node()
        
        # 避免多次调用 shutdown
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
