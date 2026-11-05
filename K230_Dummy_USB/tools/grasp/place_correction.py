#!/usr/bin/env python3
"""放置落点的纸面 x 修正（方案 1，可开关）。

    python tools/grasp/place_correction.py status
    python tools/grasp/place_correction.py on
    python tools/grasp/place_correction.py off

来源：2026-11-05 实机验证（docs/KINEMATIC_IDENTIFICATION.md“11-05 实机验证结果”）。放到纸面 (x, y) 时，方块真实落点的
纸面 x 比目标偏 e(x, y) = a + b·x + c·y（主因 J4 零点），放置目标反向挪开这么多。

只修纸面 x：纸面 y 随方块从哪一格抓起而变，放置目标修不掉。
只用于“放到纸面某处”。放回原位不走这里：那时的目标是夹取时的模型夹爪位置，和抓取有同样的偏差，本来就能放回原处。
不改标定文件、运动学、碰撞包络或放行门；挪动后的放置角照常过逆解和路径检查。配置文件缺失时不修正。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:      # 作为脚本直接运行时
    sys.path.insert(0, str(ROOT))
from tools.active_calibration import PLACE_CORRECTION_PATH  # noqa: E402

MAX_SHIFT_MM = 12.0


def load(path=None):
    """读配置；缺失时返回关闭状态。内容不合格抛 ValueError。"""
    path = Path(PLACE_CORRECTION_PATH if path is None else path)
    if not path.exists():
        return {"enabled": False, "missing": True}
    data = json.loads(path.read_text(encoding="utf-8"))
    plane = np.asarray(data.get("landing_error_x_mm"), float)
    if plane.shape != (3,) or not np.isfinite(plane).all():
        raise ValueError("%s：landing_error_x_mm 须为 [a, b, c] 三个数" % path)
    return data


def landing_error_x(xy, data):
    a, b, c = data["landing_error_x_mm"]
    return float(a + b * float(xy[0]) + c * float(xy[1]))


def corrected_xy(xy, path=None):
    """放到纸面 xy 时实际要瞄准的纸面位置。修正量超过 MAX_SHIFT_MM 抛 ValueError（通常是纸面外的外推）。"""
    data = load(path)
    x, y = float(xy[0]), float(xy[1])
    if not data.get("enabled"):
        return x, y
    error = landing_error_x((x, y), data)
    if abs(error) > MAX_SHIFT_MM:
        raise ValueError("纸面 (%.1f, %.1f) mm 的放置修正 %.1f mm 超过 %.0f mm" % (x, y, -error, MAX_SHIFT_MM))
    return x - error, y


def set_enabled(enabled, path=None):
    path = Path(PLACE_CORRECTION_PATH if path is None else path)
    data = load(path)
    if data.get("missing"):
        raise ValueError("%s 不存在，没有可开关的修正" % path)
    data["enabled"] = bool(enabled)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return data


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description="放置落点的纸面 x 修正")
    parser.add_argument("command", choices=("status", "on", "off"))
    args = parser.parse_args(argv)
    data = load() if args.command == "status" else set_enabled(args.command == "on")
    print("放置修正：%s" % ("开" if data.get("enabled") else "关"))
    if not data.get("missing"):
        print("落点 x 偏差 = %.3f %+.5f·x %+.5f·y mm" % tuple(data["landing_error_x_mm"]))
        print("来源：%s" % data.get("source", "未记录"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
