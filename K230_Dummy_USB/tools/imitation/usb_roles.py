"""双 CanMV USB OTG CDC 串口只读身份绑定。

仅通过板端 `machine.chipid()` 的 UTF-8 SHA-256 摘要辨识俯视板（top）与腕部板（wrist），
不按枚举顺序、固定 COM 号或 USB 设备序列号猜测角色；无复位、无中断、无文件写入、
无网络访问，也不改变任何控制或安全状态。
"""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import hmac
import time
import uuid

import serial
from serial.tools import list_ports

from tools.imitation.config import (
    CAM_TOP_CH342_SER,
    CAM_TOP_OTG_VID_PID,
    CAM_WRIST_CH342_SER,
    CH342_VID_PID,
    detect_hardware_ports,
)
from workbench import wrist_stream as ws

TOP_HASH = "569a9ab551485bebbbfb733d330158cb1d6e0ac3fc57e50486308918915c646c"
WRIST_HASH = "f03bcc0942b87f6fdc8938948a00d67c16cf6d30289b1bd4d609da624e0e3e81"

_VALID_ROLES = ("top", "wrist")
_CDC_BAUDRATE = 115200
_CDC_TIMEOUT_S = 0.08
_CDC_WRITE_TIMEOUT_S = 1.5
_CDC_IDLE_WAIT_S = 0.2
_HEX_CHARS = frozenset("0123456789abcdef")


@dataclass(frozen=True)
class DualPorts:
    """已通过芯片身份哈希核验的双 CanMV 串口绑定结果。"""

    cam_top_otg: str
    cam_wrist_otg: str
    cam_top_ctrl: str
    cam_wrist_ctrl: str
    cam_wrist_repl: str


def _is_valid_sha256_hex(value: object) -> bool:
    return (
        isinstance(value, str)
        and len(value) == 64
        and all(ch in _HEX_CHARS for ch in value)
    )


def _port_key(name: str) -> str:
    trimmed = name.strip()
    upper = trimmed.upper()
    if upper.startswith("\\\\.\\COM"):
        return upper[4:]
    if upper.startswith("COM"):
        return upper
    return trimmed


def _read_chipid_hash(ser: object) -> str:
    """在已打开且空闲的串口上只读获取 machine.chipid() 的 UTF-8 SHA-256。"""
    if ser is None:
        raise RuntimeError("串口对象无效")
    try:
        is_open = getattr(ser, "is_open", True)
        waiting = ser.in_waiting if is_open else None
    except Exception:
        raise RuntimeError("无法读取串口空闲状态") from None

    if not is_open:
        raise RuntimeError("串口未打开")
    if type(waiting) is not int or waiting != 0:
        raise RuntimeError("串口非空闲，拒绝打断现有通信")

    try:
        with ws._borrowed(ser, uuid.uuid4().hex) as repl:
            raw = ws._call(repl, "import machine", "repr(machine.chipid())")
    except Exception:
        raise RuntimeError("读取板端芯片身份失败") from None

    if not isinstance(raw, str) or not raw.strip():
        raise RuntimeError("板端芯片身份返回值无效")

    try:
        return hashlib.sha256(raw.encode("utf-8")).hexdigest()
    except Exception:
        raise RuntimeError("计算板端芯片身份摘要失败") from None


def verify_open_port(ser: object, role: str) -> bool:
    """核验已打开且空闲的串口是否匹配指定角色（'top' 或 'wrist'）。"""
    if role not in _VALID_ROLES:
        raise ValueError("无效角色，仅支持 'top' 或 'wrist'")

    expected, other = (TOP_HASH, WRIST_HASH) if role == "top" else (WRIST_HASH, TOP_HASH)
    if not _is_valid_sha256_hex(expected):
        raise RuntimeError(f"角色 {role} 的 SHA256 常量未配置或格式无效")
    if isinstance(other, str) and hmac.compare_digest(expected, other):
        raise RuntimeError("TOP_HASH 与 WRIST_HASH 不可相同")

    digest = _read_chipid_hash(ser)
    if not hmac.compare_digest(digest, expected):
        raise RuntimeError(f"串口身份与角色 {role} 不匹配")
    return True


def _validate_ch342_uniqueness(ports: list) -> None:
    counts = {"top_ctrl": 0, "wrist_ctrl": 0, "wrist_repl": 0}
    for info in ports:
        if (getattr(info, "vid", None), getattr(info, "pid", None)) != CH342_VID_PID:
            continue
        hwid = (getattr(info, "hwid", None) or "").upper()
        desc = (getattr(info, "description", None) or "").upper()
        is_b = "SERIAL-B" in desc or "MI_02" in hwid or ":X.2" in hwid
        if CAM_WRIST_CH342_SER.upper() in hwid:
            counts["wrist_repl" if is_b else "wrist_ctrl"] += 1
        elif CAM_TOP_CH342_SER.upper() in hwid:
            if not is_b:
                counts["top_ctrl"] += 1
    if any(count != 1 for count in counts.values()):
        raise RuntimeError("CH342 控制口或腕部 REPL 缺失或重复")


def _probe_cdc_hash(port_name: str) -> str:
    port = serial.Serial(
        port=None,
        baudrate=_CDC_BAUDRATE,
        timeout=_CDC_TIMEOUT_S,
        write_timeout=_CDC_WRITE_TIMEOUT_S,
    )
    failed = False
    try:
        port.dtr = True  # CanMV CDC v1.8 gates its REPL on DTR.
        port.rts = False
        port.port = port_name
        port.open()
        time.sleep(_CDC_IDLE_WAIT_S)
        return _read_chipid_hash(port)
    except BaseException:
        failed = True
        raise
    finally:
        try:
            port.close()
        except Exception:
            if not failed:
                raise RuntimeError(f"关闭串口 {port_name} 失败") from None


def detect_dual_ports() -> DualPorts:
    """枚举并只读辨识双 CanMV CDC 串口与 CH342 身份控制口。"""
    top_hash = TOP_HASH
    wrist_hash = WRIST_HASH
    if not _is_valid_sha256_hex(top_hash) or not _is_valid_sha256_hex(wrist_hash):
        raise RuntimeError("TOP_HASH 或 WRIST_HASH 未配置或格式无效")
    if hmac.compare_digest(top_hash, wrist_hash):
        raise RuntimeError("TOP_HASH 与 WRIST_HASH 不可相同")

    ports = list(list_ports.comports())
    otg_ports = [
        getattr(info, "device", None)
        for info in ports
        if (getattr(info, "vid", None), getattr(info, "pid", None)) == CAM_TOP_OTG_VID_PID
    ]
    if len(otg_ports) != 2 or any(not isinstance(p, str) or not p.strip() for p in otg_ports):
        raise RuntimeError("未检测到恰好两个 CanMV CDC (1209:ABD1) 串口")

    _validate_ch342_uniqueness(ports)
    hw = detect_hardware_ports(ports)
    fixed_ports = (hw.cam_top_ctrl, hw.cam_wrist_ctrl, hw.cam_wrist_repl)
    if any(not isinstance(p, str) or not p.strip() for p in fixed_ports):
        raise RuntimeError("CH342 控制口或腕部 REPL 缺失")

    all_ports = (*otg_ports, *fixed_ports)
    if len({_port_key(p) for p in all_ports}) != len(all_ports):
        raise RuntimeError("检测到重复的串口设备名")

    cam_top_otg: str | None = None
    cam_wrist_otg: str | None = None
    for port_name in otg_ports:
        digest = _probe_cdc_hash(port_name)
        if hmac.compare_digest(digest, top_hash):
            if cam_top_otg is not None:
                raise RuntimeError("检测到重复的俯视板芯片身份")
            cam_top_otg = port_name
        elif hmac.compare_digest(digest, wrist_hash):
            if cam_wrist_otg is not None:
                raise RuntimeError("检测到重复的腕部板芯片身份")
            cam_wrist_otg = port_name
        else:
            raise RuntimeError("检测到未知芯片身份，拒绝绑定")

    if cam_top_otg is None or cam_wrist_otg is None:
        raise RuntimeError("未能同时确认俯视板与腕部板身份")

    return DualPorts(
        cam_top_otg=cam_top_otg,
        cam_wrist_otg=cam_wrist_otg,
        cam_top_ctrl=hw.cam_top_ctrl,
        cam_wrist_ctrl=hw.cam_wrist_ctrl,
        cam_wrist_repl=hw.cam_wrist_repl,
    )
