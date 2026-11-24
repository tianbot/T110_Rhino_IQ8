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


def _suppress_swscale_noise():
    """把 FFmpeg 【C 层】 日志级别压到 ERROR，消掉 swscaler 每帧刷屏。

    为什么必须用 ctypes 而不是 av.logging.set_level（实测结论，有对照实验）：

      1) aiortc/__init__.py:53 调用了 av.logging.restore_default_callback()，
         把 PyAV 的 Python 层日志回调换回 FFmpeg 原生的 av_log_default_callback。
      2) PyAV 的 av.logging.set_level() 只改它自己的 Python 变量
         （get_level() 会返回 16，看起来生效了），
         但 C 层的 av_log_get_level() 实测仍是默认值 32。
      3) 于是 set_level 之后，C 层 swscaler 的 WARNING 照样输出。

    对照实验（每帧用不同尺寸强制新建 SwsContext）：
      - 不设 C 层级别          -> 每帧 1 行 swscaler
      - ctypes 设 C 层 = 16    -> 0 行
      - ctypes 设 C 层 = 8     -> 0 行

    级别说明（数值越小越严重）：PANIC 0 / FATAL 8 / ERROR 16 / WARNING 24 / INFO 32。
    取 16 而不是 8，是为了**保留 h264 的 non-existing PPS（ERROR 级）**，
    那是排查解码问题的有用信息；只压掉 WARNING。

    失败时静默返回 False，不影响 bridge 启动（最坏情况是继续刷屏）。
    """
    try:
        name = ctypes.util.find_library('avutil')
        if not name:
            return False
        lib = ctypes.CDLL(name)
        lib.av_log_set_level.argtypes = [ctypes.c_int]
        lib.av_log_set_level(16)  # AV_LOG_ERROR
        return True
    except Exception as e:  # noqa: BLE001
        rclpy.logging.get_logger('media_decoder').warn(
            f'无法压制 FFmpeg swscaler 警告（不影响功能）: {e}')
        return False


_suppress_swscale_noise()

_logger = rclpy.logging.get_logger('media_decoder')


class MediaDecoder:
    """
    媒体解码器
    高内聚：专注于媒体格式转换
    """

    def __init__(self):
        self.video_codec = None
        self.audio_codec = None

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
