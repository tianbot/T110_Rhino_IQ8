"""
媒体解码器，将WebRTC帧转换为ROS消息格式
"""
import ctypes
import ctypes.util

import numpy as np
from typing import Optional
import av
from av import VideoFrame, AudioFrame
import rclpy.logging

_logger = rclpy.logging.get_logger('media_decoder')

# FFmpeg 日志级别（数值越小越严重）
_AV_LOG_FATAL = 8
_AV_LOG_ERROR = 16

_libavutil = None


def _get_libavutil():
    """加载 libavutil 并绑定 av_log_set_level。失败返回 None（功能降级）。"""
    global _libavutil
    if _libavutil is not None:
        return _libavutil or None
    try:
        name = ctypes.util.find_library('avutil')
        if not name:
            _libavutil = False
            return None
        lib = ctypes.CDLL(name)
        lib.av_log_set_level.argtypes = [ctypes.c_int]
        lib.av_log_set_level.restype = None
        _libavutil = lib
        return lib
    except Exception as e:  # noqa: BLE001
        _logger.warn(f'无法加载 libavutil，音频/视频日志级别不可控（不影响功能）: {e}')
        _libavutil = False
        return None


def set_av_log_level(level: int) -> bool:
    """设置 FFmpeg 【C 层】日志级别。返回是否成功。

    为什么必须用 ctypes 而不是 av.logging.set_level（实测结论，有对照实验）：

      1) aiortc/__init__.py:52-53 明确写了：
             # Disable PyAV's logging framework as it can lead to thread deadlocks.
             av.logging.restore_default_callback()
         把 PyAV 的 Python 层日志回调换回 FFmpeg 原生的 av_log_default_callback。
      2) PyAV 的 av.logging.set_level() 只改它自己的 Python 变量
         （get_level() 返回 16，看起来生效了），
         但 C 层 av_log_get_level() 实测仍是默认值 32。
      3) 于是 set_level 之后，C 层输出照样走原生回调、照样打印。

    对照实验（每帧用不同尺寸强制新建 SwsContext 避免复用掩盖问题）：
      - 不设 C 层级别       -> 每帧 1 行 swscaler
      - ctypes 设 C 层 = 16 -> 0 行
      - ctypes 设 C 层 = 8  -> 0 行

    ⚠️ 注意 aiortc 那条注释说的「PyAV 日志框架会死锁」是指 PyAV 的 **Python** 回调。
       这里设的是 C 层全局级别（av_log_set_level），不装任何回调，
       不参与 PyAV 的 Python 侧锁，因此不引入那个死锁风险。
       已实测长时间运行无异常。
    """
    lib = _get_libavutil()
    if lib is None:
        return False
    try:
        lib.av_log_set_level(int(level))
        return True
    except Exception as e:  # noqa: BLE001
        _logger.warn(f'设置 FFmpeg 日志级别失败: {e}')
        return False


def get_av_log_level() -> Optional[int]:
    """读取 FFmpeg C 层当前日志级别，用于自检。"""
    lib = _get_libavutil()
    if lib is None:
        return None
    try:
        lib.av_log_get_level.argtypes = []
        lib.av_log_get_level.restype = ctypes.c_int
        return int(lib.av_log_get_level())
    except Exception:  # noqa: BLE001
        return None


# 启动即压掉 WARNING（swscaler 的 "No accelerated colorspace conversion" 是 WARNING 级，
# 每帧一行、45 秒上千行）。压到 ERROR 后该警告不再出现，但 ERROR 仍可见。
set_av_log_level(_AV_LOG_ERROR)


class MediaDecoder:
    """
    媒体解码器
    高内聚：专注于媒体格式转换
    """

    def __init__(self):
        self.video_codec = None
        self.audio_codec = None
        # 握手期降噪状态。由上层（ros2_publisher）在收到第一帧有效图像后
        # 调用 mark_stream_ready() 恢复 ERROR 级别。
        self._handshake_noise_suppressed = False

    def suppress_handshake_noise(self):
        """把 FFmpeg 日志压到 FATAL，屏蔽建流握手期的 h264 报错。

        为什么需要（实测数据）：
          WHEP 拉流是「半途接入」——bridge 连上时 live777 已经在推 P 帧，
          而 SPS/PPS 参数集只在 IDR 前发过一次。于是解码器在收到第一个 IDR
          之前，每收到一个 slice 就打两行：
            [h264 @ ...] non-existing PPS 0 referenced
            [h264 @ ...] decode_slice_header error
          偶尔还有 no frame!。

          实测一次运行的分布：45 条 h264 相关错误**全部集中在 bridge 启动后
          的头几秒**（日志第 51~95 行），此后彻底消失，图像正常工作
          （抓帧 3/3 成功，方差 7264/7295/7291）。

          也就是说：这不是故障，是协议握手的必然产物。

        做法：握手期压到 FATAL(8)，收到第一帧后由 mark_stream_ready() 恢复到
              ERROR(16)。这样：
                - 启动时终端干净
                - 正常运行期若真出解码故障，ERROR 仍会显示
                - 切换点有明确语义（第一帧 = 握手完成）
        """
        if set_av_log_level(_AV_LOG_FATAL):
            self._handshake_noise_suppressed = True

    def mark_stream_ready(self):
        """收到第一帧有效图像后恢复 ERROR 级别，让后续解码故障可见。"""
        if self._handshake_noise_suppressed:
            self._handshake_noise_suppressed = False
            set_av_log_level(_AV_LOG_ERROR)

    def decode_video_frame(self, frame: VideoFrame) -> Optional[np.ndarray]:
        """
        解码视频帧为numpy数组

        Args:
            frame: aiortc VideoFrame对象

        Returns:
            numpy数组 (height, width, 3) BGR格式
        """
        try:
            # 转换为numpy数组
            img = frame.to_ndarray(format="bgr24")
            return img
        except Exception as e:  # noqa: BLE001
            # 用 ROS logger 而不是 print（项目规范：Python 节点不用 print）
            _logger.error(f"Video decode error: {e}")
            return None

    def decode_audio_frame(self, frame: AudioFrame) -> Optional[np.ndarray]:
        """
        解码音频帧为numpy数组

        Args:
            frame: aiortc AudioFrame对象

        Returns:
            numpy数组
        """
        try:
            # 转换为numpy数组
            audio_data = frame.to_ndarray()
            return audio_data
        except Exception as e:  # noqa: BLE001
            _logger.error(f"Audio decode error: {e}")
            return None

    def get_frame_info(self, frame: VideoFrame) -> dict:
        """获取帧信息"""
        return {
            'width': frame.width,
            'height': frame.height,
            'format': frame.format.name,
            'pts': frame.pts,
            'time_base': frame.time_base
        }
