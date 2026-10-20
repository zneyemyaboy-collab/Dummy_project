#!/usr/bin/env python3
"""主观察位方块定位的常量偏差补偿（可开关）。

    python tools/grasp/position_bias.py status
    python tools/grasp/position_bias.py on      # 开启
    python tools/grasp/position_bias.py off     # 关闭

来源：2026-10-18 标签格真值对比（docs/VISUAL_SERVO_FEASIBILITY.md）。方块精确放在 7 个标签格中心，
主观察位 BOARD_OBSERVATION_POSES[0] 的单帧拟合误差（估计 − 真值）均值 (−1.93, +0.18) mm，
扣掉常量后残差平均 0.45、最大 0.85 mm，与颜色、位置关系很小。因此只在该观察位、只对纸面 xy
加反向修正 (+1.93, −0.18) mm；其他观察位没有测过，不补偿。10-18 抓取对比 4 次：补偿开时定位误差
1.9 → 0.5 mm、抓取全部成功，随后开启（随附配置 enabled=true；配置文件缺失时按关闭处理）。
只改抓取目标与运动前复核用的方块位置；不改标定文件、碰撞包络或放行门。
"""

from __future__ import annotations

import argparse
import copy
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:      # 作为脚本直接运行时
    sys.path.insert(0, str(ROOT))
from tools.active_calibration import POSITION_BIAS_PATH  # noqa: E402
BIAS_PATH = POSITION_BIAS_PATH
DEFAULT = {
    "schema_version": 1,
    "enabled": False,
    "correction_board_mm": [1.93, -0.18],
    "applies_to_joints_deg": [[0.0, -45.0, 150.0, 2.742609, 10.0, 0.0]],
    "pose_tolerance_deg": 0.5,
    "source": "2026-10-18 标签格真值对比 7 格（13/18/14/4/21/19/7），估计−真值均值 (−1.93, +0.18) mm，"
              "扣常量后残差平均 0.45 / 最大 0.85 mm；见 docs/VISUAL_SERVO_FEASIBILITY.md",
}


def load(path=None):
    path = Path(BIAS_PATH if path is None else path)
    if not path.exists():
        return dict(DEFAULT)
    data = json.loads(path.read_text(encoding="utf-8"))
    correction = np.asarray(data.get("correction_board_mm"), float)
    poses = np.asarray(data.get("applies_to_joints_deg"), float)
    if (correction.shape != (2,) or not np.isfinite(correction).all() or
            np.linalg.norm(correction) > 5.0 or poses.ndim != 2 or poses.shape[1] != 6 or
            not isinstance(data.get("enabled"), bool) or
            not 0 < float(data.get("pose_tolerance_deg", 0)) <= 2.0):
        raise ValueError("定位补偿配置无效：%s" % path)
    return data


def save(data, path=None):
    path = BIAS_PATH if path is None else path
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(json.dumps(data, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")


def applies(joints_deg, data):
    joints = np.asarray(joints_deg, float)
    tolerance = float(data["pose_tolerance_deg"])
    return any(np.max(np.abs(joints - np.asarray(pose, float))) <= tolerance
               for pose in data["applies_to_joints_deg"])


def apply(fit, joints_deg, board, *, path=None):
    """返回 (修正后的 fit 副本, 说明)。未开启或不在测过的观察位时原样返回。"""
    data = load(path)
    info = {"enabled": data["enabled"], "applied": False,
            "correction_board_mm": list(data["correction_board_mm"])}
    if not data["enabled"]:
        info["reason"] = "未开启"
        return fit, info
    if not applies(joints_deg, data):
        info["reason"] = "图像不在测过偏差的观察位，不补偿"
        return fit, info
    corrected = copy.deepcopy(fit)
    top = np.asarray(fit["board_top_center_mm"], float).copy()
    top[:2] += np.asarray(data["correction_board_mm"], float)
    corrected["board_top_center_mm"] = top.tolist()
    corrected["base_top_center_mm"] = (np.asarray(board, float) @ np.r_[top, 1.0])[:3].tolist()
    corrected["uncorrected_board_top_center_mm"] = list(fit["board_top_center_mm"])
    corrected["position_bias_correction_mm"] = list(data["correction_board_mm"])
    info.update(applied=True, uncorrected_board_mm=list(fit["board_top_center_mm"]),
                corrected_board_mm=top.tolist())
    return corrected, info


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("action", choices=("status", "on", "off"))
    args = parser.parse_args(argv)
    data = load()
    if args.action != "status":
        data["enabled"] = args.action == "on"
        save(data)
    print("定位补偿：%s；修正 %s mm（纸面 xy）；适用观察位 %s" %
          ("开启" if data["enabled"] else "关闭", data["correction_board_mm"],
           data["applies_to_joints_deg"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
