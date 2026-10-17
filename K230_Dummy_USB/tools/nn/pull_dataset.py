#!/usr/bin/env python3
"""把板上 /sdcard/nn_dataset/<会话>/ 的图片走串口拉回电脑（只读，不动臂）。

    python tools/nn/pull_dataset.py --session trainB [--session trial1] [--port COM11]

base64 分块读、逐个文件核对 SHA-256，约 8 KB/s（400×240 JPEG 约 57 KB/张 ≈ 7 s）。
已在本地且大小一致的文件跳过，可随时中断后重跑（断点续传）。用读卡器拷更快，
拷到 datasets/nn_cubes/<会话>/images/ 后再运行本脚本只会补齐缺的。
会停一次视觉服务（相机文件读写期间不与视觉线程抢资源），不导入/调用任何运动接口。
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.nn import dataset  # noqa: E402


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--session", action="append", required=True)
    args = parser.parse_args(argv)

    import serial
    from tools.grasp.auto_grasp import GraspRunner
    from tools.nn.collect_dataset import fetch_file
    from tools.upload_canmv_files import (BAUDRATE, enter_friendly_repl, find_k230_port,
                                          prepare_hot_deploy)

    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.1, write_timeout=2)
    port.dtr, port.rts, port.port = False, False, find_k230_port(args.port)
    port.open()
    runner = GraspRunner(port, emit=lambda *_: None)
    try:
        enter_friendly_repl(port)
        prepare_hot_deploy(port, stop_vision=True)
        for session in args.session:
            session = dataset.safe_session(session)
            remote_dir = "/sdcard/nn_dataset/" + session
            names = sorted(runner.value("__import__('os').listdir(%r)" % remote_dir, 30))
            local = dataset.DATASET_DIR / session / "images"
            local.mkdir(parents=True, exist_ok=True)
            todo = []
            for name in names:
                if not name.endswith(".jpg"):
                    continue
                size = runner.value("__import__('os').stat(%r)[6]" % (remote_dir + "/" + name))
                target = local / name
                if not (target.exists() and target.stat().st_size == size):
                    todo.append((name, size))
            total = sum(size for _, size in todo)
            print("[%s] 板上 %d 张，需下载 %d 张（%.1f MB）" % (
                session, len(names), len(todo), total / 1e6), flush=True)
            started, done = time.time(), 0
            for index, (name, size) in enumerate(todo, 1):
                data = fetch_file(runner, remote_dir + "/" + name)
                partial = local / (name + ".part")
                partial.write_bytes(data)
                partial.replace(local / name)
                done += size
                if index % 20 == 0 or index == len(todo):
                    rate = done / max(1e-6, time.time() - started)
                    print("[%s] %d/%d  %.1f KB/s  剩余约 %.0f 分钟" % (
                        session, index, len(todo), rate / 1e3,
                        (total - done) / max(rate, 1) / 60), flush=True)
    finally:
        port.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
