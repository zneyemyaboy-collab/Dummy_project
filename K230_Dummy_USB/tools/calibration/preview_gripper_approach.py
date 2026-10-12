#!/usr/bin/env python3
"""J5=0 的夹爪高位悬停数学预览；无串口和动作入口。"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import least_squares


ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402


JOINT_MIN = np.array([-170., -75., 35., -180., -120., -720.])
JOINT_MAX = np.array([170., 90., 180., 180., 120., 720.])
J5_FEEDBACK_TOLERANCE_DEG = 0.25
MIN_INITIAL_HOVER_ABOVE_TOP_MM = 50.0
DEFAULT_BOARD = ROOT / "calibration_data/results/board_in_base.json"


def _vector(values, size, name):
    result = np.asarray(list(values), dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError("%s 必须包含 %d 个有限数值" % (name, size))
    return result


def preview_hover(current_joints_deg, assumed_offset_tool_mm,
                  board_xy_mm=(91., 129.), cube_height_mm=25.,
                  hover_above_top_mm=80., board_path=DEFAULT_BOARD,
                  fingertip_extension_mm=None):
    """偏移仅为显式数学假设；收敛不代表实测准确或可执行。"""
    current = _vector(current_joints_deg, 6, "关节角")
    offset = _vector(assumed_offset_tool_mm, 3, "假设工具偏移")
    xy = _vector(board_xy_mm, 2, "板面坐标")
    if abs(current[4]) > J5_FEEDBACK_TOLERANCE_DEG:
        raise ValueError("当前 J5 不是 0 度；只读规划不会自动改变该关节")
    # 容许微小读数越限（如J2=-75.00031），但不把明显越限状态作为起点。
    if np.any(current < JOINT_MIN - 0.3) or np.any(current > JOINT_MAX + 0.3):
        raise ValueError("当前关节读数明显超出规划限位")
    height, hover = float(cube_height_mm), float(hover_above_top_mm)
    if not math.isfinite(height) or height <= 0:
        raise ValueError("物块高度必须为正的有限数值")
    if not math.isfinite(hover) or hover < MIN_INITIAL_HOVER_ABOVE_TOP_MM:
        raise ValueError("首次高位预览须在物块顶面上方至少 50 mm")
    extension = None if fingertip_extension_mm is None else float(fingertip_extension_mm)
    if extension is not None and (not math.isfinite(extension) or extension < 0.):
        raise ValueError("指尖突出长度必须为非负的有限数值")
    board = json.loads(Path(board_path).read_text(encoding="utf-8"))
    if board.get("status") != "accepted" or not board.get("quality", {}).get("accepted"):
        raise ValueError("板位姿当前无效或未通过验收")
    transform = np.asarray(board["T_base_board"], dtype=float)
    if transform.shape != (4, 4) or not np.isfinite(transform).all():
        raise ValueError("板位姿必须是有限 4x4 矩阵")
    target_board = np.array([xy[0], xy[1], -(height + hover), 1.])
    target_base = (transform @ target_board)[:3]
    fixed = current.copy()
    fixed[4] = 0.

    def joints_for(q123):
        joints = fixed.copy()
        joints[:3] = q123
        return joints

    def point_for(joints):
        fk = forward_kinematics(joints)
        return np.asarray(fk["position_mm"]) + np.asarray(fk["rotation_matrix"]) @ offset

    def residual(q123):
        return point_for(joints_for(q123)) - target_base

    heading = math.degrees(math.atan2(target_base[1], target_base[0]))
    seeds = [current[:3], np.array([heading, 35., 90.]),
             np.array([heading, 60., 130.])]
    candidates = []
    for seed in seeds:
        solved = least_squares(
            residual, np.clip(seed, JOINT_MIN[:3] + 1e-6, JOINT_MAX[:3] - 1e-6),
            bounds=(JOINT_MIN[:3], JOINT_MAX[:3]), max_nfev=600,
            xtol=1e-10, ftol=1e-10, gtol=1e-10)
        error = float(np.linalg.norm(solved.fun))
        joints = joints_for(solved.x)
        candidates.append((error, float(np.linalg.norm(joints - current)), joints, solved.success))
    converged = [item for item in candidates if item[0] <= 0.1 and item[3]]
    best = min(converged, key=lambda item: item[1]) if converged else min(candidates, key=lambda item: item[0])
    error, _, target_joints, success = best
    # 这是插值几何诊断，不是经过碰撞检查的实际运动路径。
    preview_start = current.copy()
    preview_start[4] = 0.
    interpolated = np.linspace(preview_start, target_joints, 101)
    inverse_board = np.linalg.inv(transform)
    board_points = np.asarray([
        (inverse_board @ np.append(point_for(joints), 1.))[:3]
        for joints in interpolated])
    axial_tip_clearance = None
    if extension is not None:
        # 只检查中心轴上的最远指尖，不包含两夹指横向尺寸、开口及相机外壳。
        axial_tip_z = []
        for joints, point_board in zip(interpolated, board_points):
            tool_z_base = np.asarray(forward_kinematics(joints)["rotation_matrix"])[:, 2]
            tool_z_board = inverse_board[:3, :3] @ tool_z_base
            axial_tip_z.append(float(point_board[2] + extension * tool_z_board[2]))
        axial_tip_clearance = -max(axial_tip_z)
    rotation = np.asarray(forward_kinematics(target_joints)["rotation_matrix"])
    tilt = math.degrees(math.acos(float(np.clip(np.dot(rotation[:, 2], transform[:3, 2]), -1., 1.))))
    return {
        "mode": "preview_only",
        "execution_allowed": False,
        "approach": "inclined_with_j5_fixed_zero",
        "tool_offset_is_calibrated": False,
        "assumed_offset_tool_mm": offset.tolist(),
        "current_joints_deg": current.tolist(),
        "physical_target_board_mm": target_board[:3].tolist(),
        "physical_target_base_mm": target_base.tolist(),
        "hover_above_top_mm": hover,
        "ik_converged_under_assumption": bool(success and error <= 0.1),
        "candidate_joints_deg": target_joints.tolist(),
        "model_position_error_mm": error,
        "model_tool_z_tilt_from_board_normal_deg": tilt,
        "j5_in_all_preview_samples_deg": 0.,
        "minimum_assumed_grasp_center_board_clearance_mm": float(-np.max(board_points[:, 2])),
        "fingertip_extension_mm": extension,
        "minimum_assumed_axial_fingertip_board_clearance_mm": axial_tip_clearance,
        "axial_tip_clearance_includes_finger_width_and_body": False,
        "clearance_is_fingertip_or_body_clearance": False,
        "full_path_collision_checked": False,
        "physical_board_command_correction_applied": False,
        "execution_block_reasons": [
            "安装面粗测距离尚未映射到固件 TCP 原点，横向偏心未测",
            "即使已给出指尖突出长度，夹指宽度/开口及夹爪/相机完整外形净空仍未核实",
            "插值只是几何诊断，整条路径没有通过实物碰撞验收",
            "夹爪 TCP 及独立定位检查尚未完成",
        ],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--joints", nargs=6, type=float, required=True)
    parser.add_argument("--assumed-offset", nargs=3, type=float, required=True,
                        help="必须显式给出；不会当作已验收 TCP")
    parser.add_argument("--board-xy", nargs=2, type=float, default=(91., 129.))
    parser.add_argument("--cube-height", type=float, default=25.)
    parser.add_argument("--hover-above-top", type=float, default=80.)
    parser.add_argument("--board", default=str(DEFAULT_BOARD))
    parser.add_argument("--fingertip-extension", type=float,
                        help="夹持中心到指尖的轴向距离；不等于完整碰撞外形")
    args = parser.parse_args()
    print(json.dumps(preview_hover(
        args.joints, args.assumed_offset, args.board_xy, args.cube_height,
        args.hover_above_top, args.board, args.fingertip_extension), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
