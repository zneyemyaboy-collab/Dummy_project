#!/usr/bin/env python3
"""只上传并运行只读 K230 位姿 API 探针；不会部署/修改现有入口。"""

import argparse
from pathlib import Path

import serial

from upload_canmv_files import (BAUDRATE, command, enter_friendly_repl,
                                find_k230_port, prepare_hot_deploy, upload)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--frames", type=int, default=8)
    args = parser.parse_args()
    if not 1 <= args.frames <= 30:
        parser.error("--frames 必须是 1～30")

    source = Path(__file__).resolve().parents[1] / "canmv" / "probe_pose_api.py"
    port_name = find_k230_port(args.port)
    serial_port = serial.Serial(port=None, baudrate=BAUDRATE,
                                timeout=0.1, write_timeout=2.0)
    # 避免打开 COM 口时脉冲复位；只运行相机探针。
    serial_port.dtr = False
    serial_port.rts = False
    serial_port.port = port_name
    with serial_port as port:
        enter_friendly_repl(port)
        prepare_hot_deploy(port, stop_vision=True)
        upload(port, source, "/sdcard/probe_pose_api.py",
               module_names=("probe_pose_api",), stop_controller=False)
        result = command(
            port,
            "import probe_pose_api; probe_pose_api.main(frames=%d)" % args.frames,
            timeout=120.0,
        )
        print(result.decode("utf-8", "replace"))


if __name__ == "__main__":
    main()
