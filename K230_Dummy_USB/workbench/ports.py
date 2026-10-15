"""串口枚举、K230 自动识别与工作台设置（上次使用的串口）。

K230 开发板的 REPL 走板载 CH342 双串口芯片（VID 1A86 / PID 55D2）的 B 通道
（实测 “USB-Enhanced-SERIAL-B CH342 (COM11)”）。换一台电脑 COM 号会变，所以按
芯片和通道识别，而不是写死 COM11。
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SETTINGS_PATH = ROOT / "calibration_data" / "workbench" / "settings.json"
K230_VID_PID = (0x1A86, 0x55D2)
DEFAULT_PORT = "COM11"


def list_ports():
    """[(device, 描述)]，按 COM 号排序。"""
    try:
        from serial.tools import list_ports as tools
    except ImportError:
        return []
    ports = []
    for info in tools.comports():
        ports.append((info.device, info.description or info.device, info.vid, info.pid))
    ports.sort(key=lambda item: (len(item[0]), item[0]))
    return ports


def detect_k230(ports=None):
    """返回最像 K230 REPL 的串口；找不到返回 None。"""
    ports = list_ports() if ports is None else ports
    ch342 = [item for item in ports if (item[2], item[3]) == K230_VID_PID]
    for device, description, _vid, _pid in ch342:
        if "SERIAL-B" in description.upper():
            return device
    return ch342[0][0] if ch342 else None


def load_settings(path=SETTINGS_PATH):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def save_settings(updates, path=SETTINGS_PATH):
    data = load_settings(path)
    data.update(updates)
    path = Path(path)
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    except OSError:
        return False
    return True


def choose_port(saved=None, ports=None):
    """启动时选串口：上次使用且仍存在的 > 自动识别的 K230 > 上次使用的 > COM11。"""
    ports = list_ports() if ports is None else ports
    devices = {item[0] for item in ports}
    if saved and saved in devices:
        return saved
    return detect_k230(ports) or saved or DEFAULT_PORT
