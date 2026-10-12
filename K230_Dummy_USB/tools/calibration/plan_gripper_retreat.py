#!/usr/bin/env python3
"""J2/J4/J6保持、J1/J3/J5联合近板抬升。默认纯预览，无串口入口。"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.calibration.dummy_fk import tool_point_in_base
from canmv.retreat_safety import (
    JOINT_MIN, JOINT_MAX, MAX_SEGMENT_DEG, MAX_WAYPOINTS,
    board_transform, joints, validate_path, vector,
)


def plan_retreat(start, offset, board, lift_mm=40., collision_profile=None):
    q0 = np.asarray(joints(start), dtype=float)
    offset = np.asarray(vector(offset, 3, "工具偏移"), dtype=float)
    board = np.asarray(board_transform(board), dtype=float)
    lift = vector([lift_mm], 1, "抬升量")[0]
    if not 1. <= lift <= 50.:
        raise ValueError("近板抬升量必须在1～50mm")
    start_point = np.asarray(tool_point_in_base(q0, offset))
    moving = [0, 2, 4]
    lower, upper = np.asarray(JOINT_MIN)[moving], np.asarray(JOINT_MAX)[moving]
    previous, waypoints, height = q0.copy(), [], 0.
    # 先限制空间步长，再自适应缩短；不能大角度转腕扫过方块。
    increment = min(0.5, lift)
    while height < lift - 1e-9:
        attempted = min(lift, height + increment)
        target_point = start_point - board[:3, 2] * attempted

        def residual(values):
            trial = q0.copy()
            trial[moving] = values
            return np.asarray(tool_point_in_base(trial, offset)) - target_point

        solution = least_squares(
            residual, np.clip(previous[moving], lower + 1e-9, upper - 1e-9),
            bounds=(lower, upper), max_nfev=160,
            xtol=1e-11, ftol=1e-11, gtol=1e-11)
        trial = q0.copy()
        trial[moving] = solution.x
        delta = float(np.max(np.abs(trial - previous)))
        if not solution.success or np.linalg.norm(solution.fun) > 0.03:
            raise ValueError("J2保持条件下抬升IK不收敛，未生成执行路径")
        if delta > MAX_SEGMENT_DEG:
            increment /= 2.
            if increment < 0.01:
                raise ValueError("起点接近奇异位形，安全步长内不能生成路径")
            continue
        waypoints.append(trial.tolist())
        if len(waypoints) > MAX_WAYPOINTS:
            raise ValueError("路径段数超过安全上限")
        height, previous = attempted, trial
    plan = {
        "schema_version": 1, "phase": "LIFT_CLEARANCE", "mode": "preview_only",
        "start_joints_deg": q0.tolist(), "waypoints": waypoints,
        "target_joints_deg": previous.tolist(), "held_axes": [2, 4, 6],
        "j6_reference_deg": float(q0[5]), "j2_reference_deg": float(q0[1]),
        "lift_mm": lift, "T_base_board": board.tolist(),
        "tool_grasp_offset_tool_mm": offset.tolist(),
        "collision_profile": collision_profile,
        "minimum_joint_segment_sampling_step_deg": 0.05,
        "speed_deg_s": 1., "acceleration_percent": 3.,
        "execution_allowed": False,
        "torque_reduction_proven": False,
        "automatic_resting_included": False,
        "note": "只做抬升净空阶段；J2固定不代表保持力矩一定充足，必须实时检查反馈。后续收臂/回位另行规划验收。",
    }
    checks = validate_path(plan)
    plan["safety_checks"] = checks
    plan["execution_allowed"] = checks["execution_allowed"]
    return plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", type=Path, default=ROOT / "calibration_data/gripper_tcp/session.json")
    parser.add_argument("--board", type=Path, default=ROOT / "calibration_data/results/board_in_base.json")
    parser.add_argument("--profile", type=Path)
    parser.add_argument("--lift", type=float, default=40.)
    args = parser.parse_args()
    session = json.loads(args.session.read_text(encoding="utf8"))
    board = json.loads(args.board.read_text(encoding="utf8"))
    if board.get("status") != "accepted" or board.get("quality", {}).get("accepted") is not True:
        raise ValueError("板参考变换未通过验收")
    # 保存的姿态只用于预览；真机执行前必须重新采集并验证起点。
    q = session["j6_operator_reference_20261001"]["joints_samples_deg"][-1]
    profile = None if args.profile is None else json.loads(args.profile.read_text(encoding="utf8"))
    plan = plan_retreat(q, session["tool_grasp_offset_tool_mm"], board["T_base_board"], args.lift, profile)
    print(json.dumps(plan, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
