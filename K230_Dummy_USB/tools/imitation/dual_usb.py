"""双路独立 USB CDC 640×480 硬件 JPEG 只读采集管理器。

仅供 Windows ROS 只读双视角采集替代 DualCameraHub：
- 俯视相机（cam_top）与腕部相机（cam_wrist）各自走独立 USB OTG CDC 串口；
- 两路均强制 sync_clock=True、legacy_jpeg=True、preview_only=True；
- 通过 tools.imitation.usb_roles 按 machine.chipid 绑定并在开串口后复核身份；
- 不走 Wi-Fi、不调用旧单 OTG 检测或控制口复位、不启用任何机械臂控制功能；
- 仅用于专用相机镜像，预检或身份失败时绝不发送 Q、Ctrl-C 或复位。
"""

from __future__ import annotations

import time
from typing import Callable, Optional

from tools.imitation import pairing
from tools.imitation.cameras import CamTopClient, CameraFrame
from tools.imitation.config import (
    DEFAULT_IMG_HEIGHT,
    DEFAULT_IMG_WIDTH,
    DEFAULT_WRIST_IMG_HEIGHT,
    DEFAULT_WRIST_IMG_WIDTH,
    DUAL_WRIST_SKIP,
)


_VALID_CLIENT_STARTUP_STAGES: frozenset[str] = frozenset(
    (
        "idle",
        "open",
        "identity",
        "preflight",
        "soft_refresh",
        "reverify",
        "sync",
        "raw_repl",
        "upload",
        "waiting_ready",
        "sensor_create",
        "sensor_reset",
        "media_init",
        "encoder_start",
        "sensor_run",
        "warmup",
        "first_frame",
        "streaming",
    )
)


def _safe_client_startup_stage(client: object) -> str:
    if client is None:
        return "unknown"
    try:
        stage = getattr(client, "startup_stage", None)
    except Exception:
        return "unknown"
    if type(stage) is str and stage in _VALID_CLIENT_STARTUP_STAGES:
        return stage
    return "unknown"


def detect_dual_ports():
    """延迟导入 tools.imitation.usb_roles.detect_dual_ports，便于测试打桩与部署解耦。"""
    from tools.imitation.usb_roles import detect_dual_ports as _detect_dual_ports
    return _detect_dual_ports()


class DualUsbHub:
    """双路独立 USB CDC 640×480 硬件 JPEG 只读双视角管理器。"""

    def __init__(
        self,
        wrist_skip: int = DUAL_WRIST_SKIP,
        log: Callable[[str], None] = print,
        *,
        skip: int = 1,
        top_data_port: Optional[str] = None,
        wrist_data_port: Optional[str] = None,
        stale_timeout_s: float = 3.5,
    ) -> None:
        self.skip = max(1, int(skip))
        self.wrist_skip = max(1, int(wrist_skip))
        self.log = log
        self.stale_timeout_s = max(0.2, float(stale_timeout_s))
        self._explicit_top_port = top_data_port
        self._explicit_wrist_port = wrist_data_port
        self.top_data_port: Optional[str] = top_data_port
        self.wrist_data_port: Optional[str] = wrist_data_port
        self.enable_top = True
        self.enable_wrist = True

        self.top_client: Optional[CamTopClient] = None
        self.wrist_client: Optional[CamTopClient] = None
        self.startup_failure: Optional[dict[str, str]] = None

    def _resolve_ports(self) -> tuple[str, str]:
        ports = None
        if not self._explicit_top_port or not self._explicit_wrist_port:
            ports = detect_dual_ports()
        top_port = self._explicit_top_port or getattr(ports, "cam_top_otg", None)
        wrist_port = self._explicit_wrist_port or getattr(ports, "cam_wrist_otg", None)
        if not isinstance(top_port, str) or not top_port.strip():
            raise RuntimeError("未检测到 cam_top USB OTG 端口（detect_dual_ports.cam_top_otg 为空）")
        if not isinstance(wrist_port, str) or not wrist_port.strip():
            raise RuntimeError("未检测到 cam_wrist USB OTG 端口（detect_dual_ports.cam_wrist_otg 为空）")
        top_port = top_port.strip()
        wrist_port = wrist_port.strip()
        if top_port == wrist_port:
            raise RuntimeError(f"双 USB 端口冲突：cam_top 与 cam_wrist 指向同一端口 ({top_port})")
        return top_port, wrist_port

    def start(self) -> dict[str, str]:
        self.startup_failure = None
        if self.top_client is not None or self.wrist_client is not None:
            raise RuntimeError("DualUsbHub 已在运行，请先调用 stop()")
        try:
            top_port, wrist_port = self._resolve_ports()
        except BaseException:
            self.startup_failure = {"camera": "dual", "stage": "resolve_ports"}
            raise
        self.top_data_port = top_port
        self.wrist_data_port = wrist_port

        top_client = CamTopClient(
            top_port,
            None,
            width=DEFAULT_IMG_WIDTH,
            height=DEFAULT_IMG_HEIGHT,
            skip=self.skip,
            stale_timeout_s=self.stale_timeout_s,
            preview_only=True,
            legacy_jpeg=True,
            sync_clock=True,
            usb_role="top",
            log=self.log,
        )
        wrist_client = CamTopClient(
            wrist_port,
            None,
            width=DEFAULT_WRIST_IMG_WIDTH,
            height=DEFAULT_WRIST_IMG_HEIGHT,
            skip=self.wrist_skip,
            stale_timeout_s=self.stale_timeout_s,
            preview_only=True,
            legacy_jpeg=True,
            sync_clock=True,
            usb_role="wrist",
            log=self.log,
        )

        active_camera = "cam_top"
        active_client: Optional[CamTopClient] = top_client
        try:
            self.top_client = top_client
            top_client.start()
            active_camera = "cam_wrist"
            active_client = wrist_client
            self.wrist_client = wrist_client
            wrist_client.start()
        except BaseException:
            self.startup_failure = {
                "camera": active_camera,
                "stage": _safe_client_startup_stage(active_client),
            }
            self.stop(stop_wrist_board=True)
            raise

        return {"cam_top": top_port, "cam_wrist": wrist_port}

    def snapshot_pair(self) -> tuple[Optional[CameraFrame], Optional[CameraFrame]]:
        top, wrist = self.top_client, self.wrist_client
        if top is None or wrist is None:
            return None, None
        return pairing.pair_latest(top.history(), wrist.latest(), clocked=True)

    def fresh_pair(
        self,
        previous: Optional[tuple[int, int]] = None,
        timeout_ms: float = 20,
    ) -> tuple[Optional[CameraFrame], Optional[CameraFrame]]:
        """采集端只取新帧。previous 为上次成功的两路序号，超时不重复填图。"""
        deadline = time.perf_counter() + max(0.0, min(50.0, float(timeout_ms))) / 1000.0
        while True:
            top, wrist = self.snapshot_pair()
            if top and wrist and (previous is None or (top.seq > previous[0] and wrist.seq > previous[1])):
                return top, wrist
            left = deadline - time.perf_counter()
            if left <= 0:
                return None, None
            time.sleep(min(0.001, left))

    def status(self) -> dict:
        top, wrist = self.snapshot_pair()
        return {
            "pair": {
                "basis": "board_send",
                "skew_ms": pairing.pair_skew_ms(top, wrist),
                "wrist_expired": 0,
                "wrist_coalesced": self.wrist_client.coalesced if self.wrist_client else 0,
                "top_coalesced": self.top_client.coalesced if self.top_client else 0,
            },
            "cam_top": {
                "enabled": self.enable_top,
                "port": self.top_data_port,
                "fps": round(self.top_client.fps, 1) if self.top_client else 0.0,
                "seq": top.seq if top else 0,
                "age_ms": round(pairing.age_ms(top), 1) if top else -1.0,
                "bytes": len(top.jpeg) if top else 0,
                "reconnects": self.top_client.reconnects if self.top_client else 0,
                "error": self.top_client.error if self.top_client else None,
            },
            "cam_wrist": {
                "enabled": self.enable_wrist,
                "port": self.wrist_data_port,
                "fps": round(self.wrist_client.fps, 1) if self.wrist_client else 0.0,
                "seq": wrist.seq if wrist else 0,
                "age_ms": round(pairing.age_ms(wrist), 1) if wrist else -1.0,
                "bytes": len(wrist.jpeg) if wrist else 0,
                "ip": None,
                "reconnects": self.wrist_client.reconnects if self.wrist_client else 0,
                "error": self.wrist_client.error if self.wrist_client else None,
            },
        }

    def stop(self, stop_wrist_board: bool = True) -> None:
        _ = stop_wrist_board  # 保持与 DualCameraHub 同签名；双 USB 采集脚本均由本端释放
        top, self.top_client = self.top_client, None
        wrist, self.wrist_client = self.wrist_client, None
        if top is not None:
            try:
                top.stop()
            except Exception as exc:
                self.log(f"[cam_top] 停止异常：{exc}")
        if wrist is not None:
            try:
                wrist.stop()
            except Exception as exc:
                self.log(f"[cam_wrist] 停止异常：{exc}")
