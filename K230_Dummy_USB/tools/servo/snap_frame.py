#!/usr/bin/env python3
"""只读拍一帧（视觉处理分辨率、与正式视觉同方向），连同关节角和夹爪状态传回电脑。

    .venv-workbench/Scripts/python.exe tools/servo/snap_frame.py [--name gripper_open] [--port COM11]

板端只在内存里压 JPEG、base64 分块读回，不写 SD 卡；不导入/调用任何运动或夹爪指令接口
（只读关节角与夹爪 status()）。会停一次视觉服务。结果写 build/servo_approach/<name>_<时间>.jpg/.json。
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import re
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for _path in (ROOT, ROOT / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

OUT = ROOT / "build" / "servo_approach"
CHUNK = 6144

SNAP = r'''
def _sf_snap():
    from media.sensor import CAM_CHN_ID_2
    global _sf_jpeg
    dc, c, api = _vs_api()
    q = list(api.joint_angles(True, 60))
    s = _vs_sensor()
    try:
        img = s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
        jpeg = img.compress(quality=95)
        _sf_jpeg = bytes(memoryview(jpeg))
        jpeg = None
        img = None
    finally:
        _vs_close(s)
    grip = __import__('local_gripper').status()
    return {'size': len(_sf_jpeg), 'joints_deg': q, 'gripper': grip}
'''


def _call(repl, expr, tag):
    out = repl.exec("print('%s=' + repr(%s))" % (tag, expr))
    match = re.search(tag + r"=(.*)", out, re.S)
    if not match:
        raise RuntimeError("板端没有返回结果：%r" % out[-300:])
    return match.group(1).strip()


def fetch_bytes(repl, var, size):
    """把板端全局变量 var（bytes）base64 分块读回，读完释放。"""
    import ast

    data = bytearray()
    while len(data) < size:
        chunk = _call(repl, "__import__('ubinascii').b2a_base64(%s[%d:%d])" % (var, len(data), len(data) + CHUNK),
                      "B64")
        data += base64.b64decode(ast.literal_eval(chunk))
    repl.exec("%s = None\n__import__('gc').collect()" % var)
    if len(data) != size:
        raise RuntimeError("JPEG 长度不符 %d/%d" % (len(data), size))
    return bytes(data)


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--name", default="frame")
    args = parser.parse_args(argv)
    if not re.fullmatch(r"[A-Za-z0-9_-]+", args.name):
        parser.error("名称只能包含字母、数字、下划线和连字符")

    import ast
    import serial
    from tools.nn.fast_upload import RawRepl
    from tools.servo.feasibility import COMMON
    from upload_canmv_files import BAUDRATE, enter_friendly_repl, prepare_hot_deploy

    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.2, write_timeout=60)
    port.dtr, port.rts, port.port = False, False, args.port
    port.open()
    try:
        enter_friendly_repl(port)
        prepare_hot_deploy(port, stop_vision=True)
        repl = RawRepl(port)
        repl.enter()
        try:
            repl.exec(COMMON + SNAP)
            info = ast.literal_eval(_call(repl, "_sf_snap()", "SF"))
            data = fetch_bytes(repl, "_sf_jpeg", info["size"])
        finally:
            repl.exit()
    finally:
        port.close()
    OUT.mkdir(parents=True, exist_ok=True)
    stem = "%s_%s" % (args.name, time.strftime("%Y%m%d_%H%M%S"))
    (OUT / (stem + ".jpg")).write_bytes(bytes(data))
    info.update(time=time.strftime("%Y-%m-%d %H:%M:%S"), sha256=hashlib.sha256(data).hexdigest())
    (OUT / (stem + ".json")).write_text(json.dumps(info, ensure_ascii=False, indent=1), encoding="utf-8")
    print("关节 %s\n夹爪 %s\n图像 %s（%d 字节）" % ([round(v, 3) for v in info["joints_deg"]], info["gripper"],
                                          OUT / (stem + ".jpg"), len(data)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
