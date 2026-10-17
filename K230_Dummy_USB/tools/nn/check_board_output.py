#!/usr/bin/env python3
"""用 nncase 模拟器复算板端 capture_check 存下的那一帧，逐数比较板上 NPU 输出（用 .venv-nncase 运行）。

    .venv-nncase/Scripts/python.exe tools/nn/check_board_output.py --kmodel build/nn/smoke/best.kmodel \
        --check build/nn/board_bench/smoke_u8

--check 目录里是 board_bench.py 下载的 check_input.bin（1×3×256×416 uint8，即 ai2d 补边后的 NPU 输入）
与 check_output.bin（float32 输出）。另外核对输入四周 8 px 都是 114，并比较两边解码出的检测。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.nn.compile_kmodel import H, PAD_VALUE, PAD_X, PAD_Y, W, decode, setup_nncase_env  # noqa: E402


def border_ok(x):
    inner = np.zeros((H, W), bool)
    inner[PAD_Y:H - PAD_Y, PAD_X:W - PAD_X] = True
    return bool((x[0][:, ~inner] == PAD_VALUE).all())


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--kmodel", required=True, type=Path)
    parser.add_argument("--check", required=True, type=Path)
    args = parser.parse_args(argv)
    setup_nncase_env()
    import nncase

    x = np.frombuffer((args.check / "check_input.bin").read_bytes(), np.uint8).reshape(1, 3, H, W)
    board = np.frombuffer((args.check / "check_output.bin").read_bytes(), np.float32)
    simulator = nncase.Simulator()
    simulator.load_model(args.kmodel.read_bytes())
    simulator.set_input_tensor(0, nncase.RuntimeTensor.from_numpy(np.ascontiguousarray(x)))
    simulator.run()
    sim = simulator.get_output_tensor(0).to_numpy()
    board = board.reshape(sim.shape)
    report = {"border_is_pad_value": border_ok(x), "output_shape": list(sim.shape),
              "max_abs_diff": float(np.abs(sim - board).max()),
              "board_detections": decode(board), "simulator_detections": decode(sim)}
    report["same_detections"] = report["board_detections"] == report["simulator_detections"]
    print(json.dumps(report, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
