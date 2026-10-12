#!/usr/bin/env python3
"""生成已标定指针 TCP 的板面悬停位姿预演；本工具绝不发送运动请求。"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
from typing import Iterable

import numpy as np


ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402
from tools.calibration.physical_correction import (  # noqa: E402
    correct_board_point,
    load_correction,
)


DEFAULT_BOARD = Path("calibration_data/results/board_in_base.json")
DEFAULT_TOOL = Path("calibration_data/results/tool_tip_tcp_active.json")
DEFAULT_CORRECTION = Path(
    "calibration_data/results/board_command_physical_correction.json")
REFERENCE_HOVER_BOARD_Z_MM = -30.0
MAX_PREVIEW_TCP_TRAVEL_MM = 120.0


def _accepted_json(path: str | Path, name: str) -> dict:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("status") != "accepted":
        raise ValueError("%s 当前无效或未启用：%s" % (
            name, data.get("invalidation_reason", data.get("status", "缺少状态"))))
    if not data.get("quality", {}).get("accepted", False):
        raise ValueError("%s 尚未通过质量验收" % name)
    return data


def preview_pointer_hover(
        physical_board_xy_mm: Iterable[float],
        current_joints_deg: Iterable[float],
        board_path: str | Path = DEFAULT_BOARD,
        tool_path: str | Path = DEFAULT_TOOL,
        correction_path: str | Path = DEFAULT_CORRECTION) -> dict:
    """返回指针在目标上方 30 mm 的 MoveL 数学预览，不具备执行入口。"""

    xy = tuple(float(value) for value in physical_board_xy_mm)
    joints = tuple(float(value) for value in current_joints_deg)
    if len(xy) != 2 or not all(math.isfinite(value) for value in xy):
        raise ValueError("physical_board_xy_mm 必须包含两个有限数值")
    if len(joints) != 6 or not all(math.isfinite(value) for value in joints):
        raise ValueError("current_joints_deg 必须包含六个有限角度")

    board = _accepted_json(board_path, "T_base_board")
    tool = _accepted_json(tool_path, "指针 TCP")
    correction = load_correction(correction_path)
    command_board = correct_board_point(
        (xy[0], xy[1], REFERENCE_HOVER_BOARD_Z_MM), correction)
    t_base_board = np.asarray(board["T_base_board"], dtype=np.float64)
    if t_base_board.shape != (4, 4):
        raise ValueError("T_base_board 必须是 4x4 矩阵")
    command_h = np.asarray(
        [command_board[0], command_board[1], command_board[2], 1.0])
    target_tip_base = (t_base_board @ command_h)[:3]

    fk = forward_kinematics(joints)
    current_tcp = np.asarray(fk["position_mm"], dtype=np.float64)
    rotation = np.asarray(fk["rotation_matrix"], dtype=np.float64)
    offset = np.asarray(tool["tool_tip_offset_tool_mm"], dtype=np.float64)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError("指针 TCP 偏移格式错误")
    target_tcp = target_tip_base - rotation @ offset
    travel = float(np.linalg.norm(target_tcp - current_tcp))
    pose = target_tcp.tolist() + list(map(float, fk["abc_deg"]))
    return {
        "schema_version": 1,
        "mode": "preview_only",
        "tool": "calibrated_pointer_tip",
        "execution_allowed": False,
        "execution_block_reason": (
            "本阶段只生成指针 TCP 数学预演；夹爪抓取 TCP 和物体高度尚未标定"),
        "physical_target_board_mm": [
            xy[0], xy[1], REFERENCE_HOVER_BOARD_Z_MM],
        "corrected_command_board_mm": list(command_board),
        "target_pointer_tip_base_mm": target_tip_base.tolist(),
        "current_joints_deg": list(joints),
        "current_tcp_base_mm": current_tcp.tolist(),
        "preview_move_l_xyzabc": pose,
        "tcp_travel_mm": travel,
        "within_preview_travel_limit": (
            travel <= MAX_PREVIEW_TCP_TRAVEL_MM),
        "preview_travel_limit_mm": MAX_PREVIEW_TCP_TRAVEL_MM,
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="预演已标定指针 TCP 的板面 30 mm 悬停位姿（不运动）")
    parser.add_argument("--board-xy", nargs=2, type=float, required=True,
                        metavar=("X", "Y"))
    parser.add_argument("--joints", nargs=6, type=float, required=True,
                        metavar=("J1", "J2", "J3", "J4", "J5", "J6"))
    parser.add_argument("--board", default=str(DEFAULT_BOARD))
    parser.add_argument("--tool", default=str(DEFAULT_TOOL))
    parser.add_argument("--correction", default=str(DEFAULT_CORRECTION))
    parser.add_argument("--output")
    arguments = parser.parse_args()
    result = preview_pointer_hover(
        arguments.board_xy, arguments.joints,
        arguments.board, arguments.tool, arguments.correction)
    encoded = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    if arguments.output:
        destination = Path(arguments.output)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(encoded, encoding="utf-8")
        print("指针悬停预演：%s" % destination)
    else:
        print(encoded, end="")
    print("TCP 预计移动=%.3f mm 预演限值=%s 执行=禁止" % (
        result["tcp_travel_mm"],
        "通过" if result["within_preview_travel_limit"] else "超限"))


if __name__ == "__main__":
    main()
