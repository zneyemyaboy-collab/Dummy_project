#!/usr/bin/env python3
"""只部署新增 6D 视觉文件并限时运行；绝不发送机械臂运动命令。"""

import argparse
import codecs
from pathlib import Path
import time

import serial

from upload_canmv_files import (BAUDRATE, PROMPT, command, enter_friendly_repl,
                                find_k230_port, prepare_hot_deploy, upload)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--capture-corners", action="store_true",
                        help="保存一张角点与原图同帧的调试图，不输出 6D 位姿")
    parser.add_argument("--save-first-frame", action="store_true",
                        help="另存第一帧完整原图及当时角点，位姿照常输出")
    parser.add_argument("--roi", choices=("on", "off"),
                        help="本次运行临时开/关上一帧附近 ROI 检测")
    parser.add_argument("--corner-refine", choices=("on", "off"),
                        help="本次运行临时开/关黑框边线亚像素精化，不改配置文件")
    args = parser.parse_args()
    if not 3.0 <= args.seconds <= 300.0:
        parser.error("--seconds 必须是 3～300")
    if args.capture_corners and args.corner_refine:
        parser.error("--capture-corners 不计算位姿，不能与 --corner-refine 同用")

    root = Path(__file__).resolve().parents[1]
    source_names = ("marker_pose.py", "cube_pose_config.py", "cube_pose_app.py")
    port_name = find_k230_port(args.port)
    serial_port = serial.Serial(port=None, baudrate=BAUDRATE,
                                timeout=0.1, write_timeout=2.0)
    serial_port.dtr = False
    serial_port.rts = False
    serial_port.port = port_name
    with serial_port as port:
        enter_friendly_repl(port)
        prepare_hot_deploy(port, stop_vision=True)
        for name in source_names:
            upload(port, root / "canmv" / name, "/sdcard/" + name,
                   module_names=(name[:-3],), stop_controller=False)
        # An unchanged app module can retain references to an older config after
        # the config file is updated. Reload the whole independent pose stack.
        command(port, "import sys,gc; "
                "[sys.modules.pop(_n,None) for _n in "
                "('cube_pose_app','cube_pose_config','marker_pose')]; "
                "gc.collect()")
        for attempt in range(2):
            decoder = codecs.getincrementaldecoder("utf-8")("replace")
            port.reset_input_buffer()
            if args.capture_corners:
                override = ("cube_pose_app.pose_config.CORNER_ORDER=None; "
                            "cube_pose_app.pose_config.CAPTURE_ORDER_FRAME_ONCE=True; ")
            else:
                override = ""
                if args.corner_refine:
                    override += ("cube_pose_app.pose_config.CORNER_REFINE=%s; " %
                                 (args.corner_refine == "on"))
                if args.roi:
                    override += ("cube_pose_app.pose_config.DETECT_ROI=%s; " %
                                 (args.roi == "on"))
                if args.save_first_frame:
                    override += "cube_pose_app.pose_config.SAVE_FIRST_FRAME=True; "
            entry = ("import cube_pose_app; " + override +
                     "cube_pose_app.main()\r\n")
            port.write(entry.encode("ascii"))
            port.flush()
            started = time.monotonic()
            deadline = started + args.seconds
            tail = b""
            captured = bytearray()
            stopped_by_board = False
            user_stopped = False
            try:
                while time.monotonic() < deadline:
                    payload = port.read(port.in_waiting or 1)
                    if payload:
                        print(decoder.decode(payload), end="", flush=True)
                        captured.extend(payload)
                        tail = (tail + payload)[-128:]
                        if PROMPT in tail:
                            stopped_by_board = True
                            break
            except KeyboardInterrupt:
                user_stopped = True
                print("\n[HOST] 请求停止 6D 视觉程序")
            finally:
                # 只中止当前 MicroPython 主循环；app.finally 负责释放相机。
                if not stopped_by_board:
                    port.write(b"\x03")
                    port.flush()
                stop_deadline = time.monotonic() + 10.0
                tail = b""
                while not stopped_by_board and time.monotonic() < stop_deadline:
                    payload = port.read(port.in_waiting or 1)
                    if payload:
                        print(decoder.decode(payload), end="", flush=True)
                        captured.extend(payload)
                        tail = (tail + payload)[-128:]
                        if PROMPT in tail:
                            break
            # This firmware occasionally delivers a stale Ctrl+C at startup.
            # Retry only an early board-side stop before any pose frame.
            if (attempt == 0 and not user_stopped and stopped_by_board and
                    b"POSE_STOP,keyboard" in captured and b"POSE," not in captured and
                    time.monotonic() - started < args.seconds):
                print("\n[HOST] 首帧前中断，自动重试一次")
                continue
            break
        print("\n[HOST] 运行结束，串口已关闭")


if __name__ == "__main__":
    main()
