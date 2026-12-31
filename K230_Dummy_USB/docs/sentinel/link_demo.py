"""用工程自带的 SimIO 对比三种断线。只执行模拟循环，无设备入口。"""
import os
from pathlib import Path
import runpy
import sys

ROOT = Path(__file__).resolve().parents[2]
CUT_MS = 3000
END_MS = 6000


def main():
    sys.path.insert(0, str(ROOT))
    os.environ["DUMMY_ACTIVE_CALIBRATION_DIR"] = str(
        ROOT / "tests" / "fixtures" / "calibration_layout_20261005")
    sim = runpy.run_path(str(ROOT / "tests" / "test_tele_stream.py"))
    # 仅输入仿真帧，不启动 run_session、串口、相机或网络。
    for case, options, expected in (
        ("局部链路不再发帧", dict(until_ms=CUT_MS), "link"),
        ("外网断，电脑继续发帧", {}, "time"),
        ("外网断，模拟本地立即发停止帧", dict(stop_ms=CUT_MS), "stop"),
    ):
        source = sim["stream"](lambda t: sim["offset"](1 + 3 * t), **options)
        p = sim["params"](duration_ms=END_MS)
        io = sim["SimIO"](p, source)
        result = sim["NS"]["_tl_loop"](p, io)
        before = [q[0] for t, q, _ in io.sent if t < CUT_MS][-1]
        delta = max([abs(q[0] - before) for t, q, _ in io.sent if t >= CUT_MS] or [0])
        print(f"{case} | {result['why']} | {result['elapsed_ms']} ms | "
              f"断线后 J1 目标最大变化 {delta:.3f}°")
        if result["why"] != expected:
            raise RuntimeError("退出原因与预期不符，请检查控制循环")
        if expected == "time" and delta < 5:
            raise RuntimeError("未复现本机继续发帧的情况")


if __name__ == "__main__":
    main()
