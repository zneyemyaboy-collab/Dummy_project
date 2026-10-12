#!/usr/bin/env python3
"""用数值 IK 为指针定点旋转生成小幅 MoveJ 目标。"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.calibration.dummy_fk import forward_kinematics
from canmv.dummy_kinematics import (
    forward_kinematics as lightweight_fk,
    plan_pivot,
)


JOINT_MIN = np.asarray([-170, -75, 35, -180, -120, -720], float)
JOINT_MAX = np.asarray([170, 90, 180, 180, 120, 720], float)


def solve_joint_target(start_joints_deg, offset_tool_mm,
                       rx_deg, ry_deg, rz_deg=0.0) -> dict:
    start = np.asarray(start_joints_deg, dtype=float)
    if start.shape != (6,) or not np.isfinite(start).all():
        raise ValueError("start_joints_deg 必须包含 6 个有限角度")
    reference = lightweight_fk(start.tolist())
    plan = plan_pivot(reference, offset_tool_mm, rx_deg, ry_deg, rz_deg)
    target_position = np.asarray(plan["tcp_position_mm"], dtype=float)
    target_rotation = np.asarray(plan["rotation_matrix"], dtype=float)

    def residual(joints):
        fk = forward_kinematics(joints)
        position = np.asarray(fk["position_mm"], dtype=float)
        rotation = np.asarray(fk["rotation_matrix"], dtype=float)
        rotation_error = Rotation.from_matrix(
            target_rotation.T @ rotation).as_rotvec()
        return np.concatenate([
            (position - target_position) / 3.0,
            np.degrees(rotation_error),
        ])

    seed = np.clip(start, JOINT_MIN + 1e-6, JOINT_MAX - 1e-6)
    solved = least_squares(
        residual,
        seed,
        bounds=(JOINT_MIN, JOINT_MAX),
        max_nfev=4000,
        xtol=1e-12,
        ftol=1e-12,
        gtol=1e-12,
    )
    actual = forward_kinematics(solved.x)
    position_error = float(np.linalg.norm(
        np.asarray(actual["position_mm"]) - target_position))
    rotation_error = math.degrees(float(np.linalg.norm(
        Rotation.from_matrix(
            target_rotation.T @ np.asarray(actual["rotation_matrix"])
        ).as_rotvec())))
    max_delta = float(np.max(np.abs(solved.x - start)))
    accepted = (
        solved.success and position_error <= 0.1 and
        rotation_error <= 0.1 and max_delta <= 10.0
    )
    return {
        "accepted": bool(accepted),
        "start_joints_deg": start.tolist(),
        "target_joints_deg": solved.x.tolist(),
        "relative_rotation_deg": [float(rx_deg), float(ry_deg),
                                  float(rz_deg)],
        "position_error_mm": position_error,
        "rotation_error_deg": rotation_error,
        "max_joint_delta_deg": max_delta,
        "tcp_travel_mm": float(plan["tcp_travel_mm"]),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="生成安全的小幅枢轴 MoveJ 目标")
    parser.add_argument("--joints", nargs=6, type=float, required=True)
    parser.add_argument("--offset", nargs=3, type=float, required=True)
    parser.add_argument("--rotate", nargs=3, type=float, required=True)
    arguments = parser.parse_args()
    result = solve_joint_target(
        arguments.joints, arguments.offset, *arguments.rotate)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if not result["accepted"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
