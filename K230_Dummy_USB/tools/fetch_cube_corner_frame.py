#!/usr/bin/env python3
"""下载 cube_pose_app 输出的同帧角点 JPG，供 solve_cube_corner_order 使用。"""

import argparse
from pathlib import Path
import sys

import serial

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.calibration.capture_client import download_file  # noqa: E402
from tools.upload_canmv_files import (  # noqa: E402
    BAUDRATE, enter_friendly_repl, find_k230_port)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("remote_path", help="CORNER_FRAME 中的 /sdcard/calibration_frames/...jpg")
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--output-dir", type=Path,
                        default=ROOT / "calibration_data" / "cube_pose")
    args = parser.parse_args()
    port_name = find_k230_port(args.port)
    serial_port = serial.Serial(port=None, baudrate=BAUDRATE,
                                timeout=0.1, write_timeout=2.0)
    serial_port.dtr = False
    serial_port.rts = False
    serial_port.port = port_name
    with serial_port as port:
        enter_friendly_repl(port)
        destination = download_file(port, args.remote_path, args.output_dir)
    print("DOWNLOADED %s" % destination)


if __name__ == "__main__":
    main()
