"""硬件端口自动绑定（按芯片序列号，避免 COM 号变动）与本地 Wi-Fi 配置管理。"""

from __future__ import annotations

import json
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

ROOT = Path(__file__).resolve().parents[2]
LOCAL_WIFI_PATH = ROOT / "calibration_data" / "imitation" / "local_wifi.json"
DEFAULT_DATASETS_DIR = ROOT / "datasets"

# 固定硬件指纹（2026-12 实机核对）
CAM_WRIST_CH342_SER = "5C38089142"   # 腕部相机（Eye-in-Hand）：A=控制台, B=REPL
CAM_TOP_CH342_SER = "5C78108979"     # 全局相机（Eye-to-Hand）：A=控制台, B=空
CAM_TOP_OTG_VID_PID = (0x1209, 0xABD1)  # cam_top USB OTG 高速 CDC
CH342_VID_PID = (0x1A86, 0x55D2)
LEADER_CH340_VID_PID = (0x1A86, 0x7523)  # Star Arm 102-LD 主动臂

CAMERA_NAMES = ("cam_top", "cam_wrist")
DEFAULT_IMG_WIDTH = 640
DEFAULT_IMG_HEIGHT = 480
# K230 VICAP CAM_CHN_ID_0 (1920x1080) 实机验证 640x480 + SetOutBufs(8) 100% 稳定出流；
# 同板减负靠 wrist_skip=3 (10 FPS) + 128 KB 零分配复用缓冲 + 禁运行期 gc + 主动让出 GIL 实现
DEFAULT_WRIST_IMG_WIDTH = 640
DEFAULT_WRIST_IMG_HEIGHT = 480
DEFAULT_WRIST_SKIP = 3
# 纯双路采集走两块板的全帧硬编。上面的值留给共享板的旧遥操作配置。
DUAL_WRIST_SKIP = 1
DEFAULT_FPS = 15
DEFAULT_WRIST_TCP_PORT = 8088


def ensure_workbench_sdk_on_path() -> None:
    """让系统 Python 在无需重复安装的情况下也能导入 .venv-workbench 里的 fashionstar_uart_sdk。"""
    for p in (ROOT, ROOT / "tools"):
        s = str(p)
        if s not in sys.path:
            sys.path.insert(0, s)
    wb_site = ROOT / ".venv-workbench" / "Lib" / "site-packages"
    if wb_site.is_dir():
        s = str(wb_site)
        if s not in sys.path:
            sys.path.append(s)


@dataclass(frozen=True)
class HardwarePorts:
    cam_wrist_repl: Optional[str] = None     # 原 COM11 (CH342 B)
    cam_wrist_ctrl: Optional[str] = None     # 原 COM9  (CH342 A)
    cam_top_otg: Optional[str] = None        # 原 COM15 (1209:ABD1)
    cam_top_ctrl: Optional[str] = None       # 原 COM10 (CH342 A)
    leader_arm: Optional[str] = None         # 原 COM16 (CH340)


def detect_hardware_ports(comports=None) -> HardwarePorts:
    """按 USB VID/PID 与序列号自动识别所有设备串口。"""
    if comports is None:
        from serial.tools import list_ports
        comports = list(list_ports.comports())

    wrist_repl = wrist_ctrl = top_ctrl = leader = None
    otg_candidates = []
    for info in comports:
        vid_pid = (info.vid, info.pid)
        hwid = (info.hwid or "").upper()
        desc = (info.description or "").upper()
        dev = info.device

        if vid_pid == CAM_TOP_OTG_VID_PID:
            otg_candidates.append(dev)
        elif vid_pid == LEADER_CH340_VID_PID:
            leader = dev
        elif vid_pid == CH342_VID_PID:
            is_b = "SERIAL-B" in desc or "MI_02" in hwid or ":X.2" in hwid
            if CAM_WRIST_CH342_SER in hwid:
                if is_b:
                    wrist_repl = dev
                else:
                    wrist_ctrl = dev
            elif CAM_TOP_CH342_SER in hwid:
                if not is_b:
                    top_ctrl = dev

    return HardwarePorts(
        cam_wrist_repl=wrist_repl,
        cam_wrist_ctrl=wrist_ctrl,
        # 两块同 VID/PID 的 CanMV 同时出现时，不按枚举顺序猜哪块是俯视板。
        cam_top_otg=otg_candidates[0] if len(otg_candidates) == 1 else None,
        cam_top_ctrl=top_ctrl,
        leader_arm=leader,
    )


def load_wifi_config(path: Path = LOCAL_WIFI_PATH) -> dict:
    """读取本地（已被 .gitignore 忽略的）Wi-Fi 配置。"""
    p = Path(path)
    if not p.is_file():
        return {}
    try:
        data = json.loads(p.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def save_wifi_config(ssid: str, password: str, wrist_port: int = DEFAULT_WRIST_TCP_PORT,
                     path: Path = LOCAL_WIFI_PATH) -> Path:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(
        json.dumps({"ssid": ssid, "password": password, "wrist_tcp_port": int(wrist_port)},
                   ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    return p
