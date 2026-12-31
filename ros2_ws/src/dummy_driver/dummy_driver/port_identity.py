"""按 CH342 的序列号和 USB 接口编号解析腕部 REPL，不靠 COM 号。"""
from pathlib import Path
import os
import re

WRIST = "5C38089142"


def _channel(p):
    marker = (p.hwid or "").upper()
    if "MI_02" in marker or ":X.2" in marker or "SERIAL-B" in (p.description or "").upper():
        return 2
    if "MI_00" in marker or ":X.0" in marker or "SERIAL-A" in (p.description or "").upper():
        return 0
    # Linux 的 ttyACM 序号可能变化，按 sysfs 的 USB interface 识别。
    sysdev = Path("/sys/class/tty") / Path(p.device).name / "device"
    for directory in (sysdev.resolve(), *sysdev.resolve().parents):
        f = directory / "bInterfaceNumber"
        if f.is_file():
            return int(f.read_text().strip(),16)
    return None


def resolve_wrist(requested="auto", ports=None):
    if ports is None:
        from serial.tools.list_ports import comports
        ports = comports()
    options=[]
    for p in ports:
        if (p.vid, p.pid) != (0x1a86,0x55d2):
            continue
        sn = getattr(p,"serial_number",None)
        if not sn:
            match = re.search(r"\bSER=([^ ]+)",p.hwid or "")
            sn = match.group(1) if match else ""
        if sn.upper() == WRIST and _channel(p)==2:
            options.append(p.device)
    if len(options)!=1:
        raise ValueError("腕部 CH342 通道 B 缺失或不唯一")
    key=lambda v: os.path.normcase(os.path.realpath(v))
    if requested != "auto" and key(requested)!=key(options[0]):
        raise ValueError("指定串口与腕部 CH342 身份不符")
    return options[0]
