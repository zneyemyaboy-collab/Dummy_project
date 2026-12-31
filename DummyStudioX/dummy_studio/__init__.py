"""Dummy Studio X。导入 SDK 不会连接设备、开启窗口或启动 ROS 2。"""
from .sdk import Dummy, StudioError
__all__ = ["Dummy","StudioError"]
__version__ = "1.2.0"
