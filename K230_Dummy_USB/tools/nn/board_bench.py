#!/usr/bin/env python3
"""板端 NPU 检测测速与核对（只用相机和 NPU，不发任何机械臂/夹爪/RGB/授权命令）。

    .venv-workbench/Scripts/python.exe tools/nn/board_bench.py \
        --model smoke_u8=/sdcard/nn_models/smoke_u8.kmodel \
        --model box16=build/nn/smoke_box16/best.kmodel:/sdcard/nn_models/smoke_box16.kmodel \
        --out build/nn/board_bench

须先关闭 Dummy K230 Studio / 工作台以释放串口。流程：停视觉服务 → 上传 canmv/nn_detect_probe.py
（以及 --model 里带本地路径、板上没有或不一致的 kmodel）→ 每个模型分别用 ulab 补边和 ai2d 补边各跑
--seconds 秒 → 对第一个模型拍一帧 capture_check，下载送进 NPU 的输入与输出到 --out/<名字>/，
再离线比较两种解码 → 复核视觉服务可正常启停。
板端输出与模拟器的逐数比对用 .venv-nncase 跑 tools/nn/check_board_output.py。
"""

from __future__ import annotations

import argparse
import ast
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

PROBE = ROOT / "canmv" / "nn_detect_probe.py"
PROBE_REMOTE = "/sdcard/nn_detect_probe.py"
CHECK_PREFIX = "/sdcard/nn_models/check"


def parse_model(text):
    """名字=板上路径，或 名字=本地路径:板上路径（Windows 盘符的冒号不算分隔）。"""
    name, spec = text.split("=", 1)
    local, sep, remote = spec.rpartition(":/sdcard/")
    if sep:
        return name, Path(local), "/sdcard/" + remote
    return name, None, spec


class Board:
    def __init__(self, port):
        self.port = port

    def value(self, expression, timeout=60):
        from tools.calibration.execute_joint_path import _remote

        return ast.literal_eval(_remote(self.port, "repr(%s)" % expression, "__NNB__", timeout=timeout))


def remote_sha(board, remote):
    return board.value(
        "(lambda os, h, b: (lambda f: (b.hexlify(h.sha256(f.read()).digest()).decode(), f.close())[0])"
        "(open(%r, 'rb')) if %r.rsplit('/', 1)[1] in os.listdir(%r.rsplit('/', 1)[0]) else None)"
        "(__import__('os'), __import__('hashlib'), __import__('ubinascii'))" % (remote, remote, remote), 120)


def push_kmodel(port, board, local, remote):
    import hashlib
    from tools.nn import fast_upload

    digest = hashlib.sha256(local.read_bytes()).hexdigest()
    if remote_sha(board, remote) == digest:
        return {"uploaded": False, "sha256": digest}
    timeout, write_timeout = port.timeout, port.write_timeout
    port.timeout, port.write_timeout = 0.2, 60
    try:
        result = fast_upload.upload(port, local, remote)
    finally:
        port.timeout, port.write_timeout = timeout, write_timeout
    from tools.upload_canmv_files import enter_friendly_repl
    enter_friendly_repl(port)
    result["uploaded"] = True
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--model", action="append", required=True, help="名字=板上路径 或 名字=本地路径:板上路径")
    parser.add_argument("--out", type=Path, default=ROOT / "build" / "nn" / "board_bench")
    parser.add_argument("--seconds", type=int, default=10)
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--pads", default="ulab,ai2d")
    args = parser.parse_args(argv)
    models = [parse_model(text) for text in args.model]

    import serial
    from tools.nn.collect_dataset import fetch_file
    from tools.upload_canmv_files import (BAUDRATE, command, enter_friendly_repl, find_k230_port,
                                          prepare_hot_deploy, upload)

    report = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "models": {}}
    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.1, write_timeout=2)
    port.dtr, port.rts, port.port = False, False, find_k230_port(args.port)
    port.open()
    board = Board(port)
    args.out.mkdir(parents=True, exist_ok=True)
    try:
        enter_friendly_repl(port)
        prepare_hot_deploy(port, stop_vision=True)
        upload(port, PROBE, PROBE_REMOTE, vision_only=True, module_names=("nn_detect_probe",),
               stop_controller=False)
        command(port, "import sys; sys.modules.pop('nn_detect_probe', None)")
        for name, local, remote in models:
            entry = report["models"].setdefault(name, {"remote": remote})
            if local is not None:
                entry["upload"] = push_kmodel(port, board, local, remote)
                print(name, "upload", entry["upload"], flush=True)
            for pad in args.pads.split(","):
                entry[pad] = board.value("__import__('nn_detect_probe').run(%r, seconds=%d, pad=%r)"
                                         % (remote, args.seconds, pad), args.seconds + 90)
                print(name, pad, json.dumps(entry[pad], ensure_ascii=False), flush=True)
        name, _, remote = models[0]
        check = report["check"] = board.value(
            "__import__('nn_detect_probe').capture_check(%r, prefix=%r)" % (remote, CHECK_PREFIX), 120)
        print("check", json.dumps(check, ensure_ascii=False), flush=True)
        report["decode_bench"] = {conf: board.value(
            "__import__('nn_detect_probe').bench_decode(%r, conf=%r)" % (CHECK_PREFIX + "_output.bin", conf), 120)
            for conf in (0.25, 0.01)}
        print("decode", json.dumps(report["decode_bench"]), flush=True)
        folder = args.out / name
        folder.mkdir(parents=True, exist_ok=True)
        for suffix in ("_input.bin", "_output.bin", "_view.jpg"):
            (folder / ("check" + suffix)).write_bytes(fetch_file(board, CHECK_PREFIX + suffix))
        (folder / "board_result.json").write_text(json.dumps(check, ensure_ascii=False), encoding="utf-8")
    finally:
        try:
            report["vision_restart"] = board.value(
                "(__import__('vision_service').start(), __import__('vision_service').stop(8000))", 90)
        except Exception as error:
            report["vision_restart"] = "ERR %r" % (error,)
        (args.out / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=1),
                                              encoding="utf-8")
        port.close()
    print(json.dumps(report, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
