#!/usr/bin/env python3
"""用标定板拟合点和独立标尺约束细化指针 TCP 三维偏移。

前四个 ``role=fit`` 触点参与工具偏移和 ``T_base_board`` 的联合拟合；
``role=check`` 触点只用于最终验收，不参与优化。标尺两端点提供独立的
100 mm 距离等式约束，防止平面点集把错误的工具偏移吸收到板位姿中。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import minimize

try:
    from .dummy_fk import forward_kinematics
    from .solve_eye_to_hand import rigid_transform
except ImportError:
    from dummy_fk import forward_kinematics
    from solve_eye_to_hand import rigid_transform


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _checked_transform(value) -> np.ndarray:
    matrix = np.asarray(value, dtype=np.float64)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError("TCP 位姿必须是有限的 4x4 齐次矩阵")
    return matrix


def _tool_points(transforms: np.ndarray, offset) -> np.ndarray:
    homogeneous = np.r_[np.asarray(offset, dtype=np.float64), 1.0]
    return np.asarray([(matrix @ homogeneous)[:3]
                       for matrix in transforms], dtype=np.float64)


def _apply(transform: np.ndarray, points: np.ndarray) -> np.ndarray:
    homogeneous = np.column_stack([points, np.ones(len(points))])
    return (transform @ homogeneous.T).T[:, :3]


def refine_offset(board_points, transforms, roles, ruler_transforms,
                  ruler_distance_mm: float, initial_offset) -> dict:
    """在标尺距离约束下细化工具偏移，并保留独立检查点。

    ``fit`` 点用于目标函数；``check`` 点完全不参与求解，只用于报告最终
    残差。这样不会用验证点反过来美化拟合结果。
    """

    board = np.asarray(board_points, dtype=np.float64)
    matrices = np.asarray([_checked_transform(item) for item in transforms])
    ruler = np.asarray([_checked_transform(item)
                        for item in ruler_transforms])
    initial = np.asarray(initial_offset, dtype=np.float64)
    if board.ndim != 2 or board.shape[1] != 3 or not np.isfinite(board).all():
        raise ValueError("board_points 必须是有限的 Nx3 点集")
    if len(board) != len(matrices) or len(board) != len(roles):
        raise ValueError("板点、TCP 位姿和角色数量必须一致")
    if len(ruler) != 2:
        raise ValueError("标尺验证必须恰好包含两个端点")
    if initial.shape != (3,) or not np.isfinite(initial).all():
        raise ValueError("initial_offset 必须包含 3 个有限数值")
    reference = float(ruler_distance_mm)
    if not math.isfinite(reference) or reference <= 0.0:
        raise ValueError("标尺参考距离必须是正的有限数值")

    fit_indices = [index for index, role in enumerate(roles)
                   if str(role) == "fit"]
    check_indices = [index for index, role in enumerate(roles)
                     if str(role) == "check"]
    if len(fit_indices) < 4:
        raise ValueError("至少需要 4 个 role=fit 点")
    if len(check_indices) < 2:
        raise ValueError("至少需要 2 个独立 role=check 点")
    fit_board = board[fit_indices]

    def fit_for(offset):
        points = _tool_points(matrices, offset)
        transform = rigid_transform(fit_board, points[fit_indices])
        predicted = _apply(transform, fit_board)
        residual = predicted - points[fit_indices]
        return points, transform, residual

    def objective(offset):
        return float(np.sum(np.square(fit_for(offset)[2])))

    def ruler_constraint(offset):
        points = _tool_points(ruler, offset)
        return float(np.linalg.norm(points[1] - points[0]) - reference)

    bounds = [
        (float(initial[0] - 30.0), float(initial[0] + 30.0)),
        (float(initial[1] - 30.0), float(initial[1] + 30.0)),
        (float(max(0.0, initial[2] - 50.0)), float(initial[2] + 50.0)),
    ]
    optimized = minimize(
        objective,
        initial,
        method="SLSQP",
        bounds=bounds,
        constraints={"type": "eq", "fun": ruler_constraint},
        options={"ftol": 1e-12, "maxiter": 1000},
    )
    offset = np.asarray(optimized.x, dtype=np.float64)
    points, transform, _ = fit_for(offset)
    predicted = _apply(transform, board)
    residual_vectors = predicted - points
    residuals = np.linalg.norm(residual_vectors, axis=1)
    fit_errors = residuals[fit_indices]
    check_errors = residuals[check_indices]
    fit_rms = math.sqrt(float(np.mean(np.square(fit_errors))))
    check_median = float(np.median(check_errors))
    check_max = float(np.max(check_errors))
    ruler_actual = reference + ruler_constraint(offset)
    ruler_error = ruler_actual - reference
    accepted = (
        bool(optimized.success) and
        abs(ruler_error) <= 0.05 and
        fit_rms <= 3.0 and
        check_median <= 5.0 and
        check_max <= 10.0
    )
    return {
        "tool_tip_offset_tool_mm": offset.tolist(),
        "T_base_board": transform.tolist(),
        "base_points_mm": points.tolist(),
        "residual_vectors_mm": residual_vectors.tolist(),
        "residuals_mm": residuals.tolist(),
        "quality": {
            "accepted": accepted,
            "optimizer_success": bool(optimized.success),
            "optimizer_message": str(optimized.message),
            "fit_points": len(fit_indices),
            "check_points": len(check_indices),
            "fit_rms_mm": fit_rms,
            "check_median_mm": check_median,
            "check_max_mm": check_max,
            "ruler_reference_mm": reference,
            "ruler_calculated_mm": ruler_actual,
            "ruler_error_mm": ruler_error,
            "thresholds": {
                "fit_rms_mm": 3.0,
                "check_median_mm": 5.0,
                "check_max_mm": 10.0,
                "ruler_absolute_error_mm": 0.05,
            },
        },
    }


def solve_files(touch_path: str | Path, ruler_path: str | Path) -> dict:
    touch_file = Path(touch_path)
    ruler_file = Path(ruler_path)
    touch = json.loads(touch_file.read_text(encoding="utf-8"))
    ruler = json.loads(ruler_file.read_text(encoding="utf-8"))
    initial = touch.get("tool_tip_offset_tool_mm")
    if initial is None:
        raise ValueError("触碰数据缺少 tool_tip_offset_tool_mm")

    samples = touch.get("samples", [])
    board_points = []
    transforms = []
    roles = []
    names = []
    for sample in samples:
        joints = sample.get("joints_deg")
        if joints is None:
            raise ValueError("触碰点 %s 尚未填写 joints_deg" %
                             sample.get("name", "未命名"))
        board_points.append(sample.get("board_point_mm"))
        transforms.append(forward_kinematics(joints)["T_base_tcp"])
        roles.append(str(sample.get("role", "fit")))
        names.append(str(sample.get("name", "point-%d" % (len(names) + 1))))

    ruler_samples = ruler.get("samples", [])
    if len(ruler_samples) != 2:
        raise ValueError("标尺文件必须包含两个端点")
    ruler_transforms = []
    for sample in ruler_samples:
        joints = sample.get("joints_deg")
        if joints is None:
            raise ValueError("标尺端点缺少 joints_deg")
        ruler_transforms.append(forward_kinematics(joints)["T_base_tcp"])
    result = refine_offset(
        board_points,
        transforms,
        roles,
        ruler_transforms,
        ruler.get("reference_distance_mm"),
        initial,
    )
    result.update({
        "schema_version": 1,
        "length_unit": "mm",
        "transform_convention": "p_base=T_base_tcp*p_tcp",
        "method": "board_fit_with_independent_ruler_constraint",
        "initial_tool_tip_offset_tool_mm": list(map(float, initial)),
        "samples": [
            {
                "name": name,
                "role": role,
                "residual_mm": float(result["residuals_mm"][index]),
            }
            for index, (name, role) in enumerate(zip(names, roles))
        ],
        "sources": {
            "touch_points": {
                "path": str(touch_file.resolve()),
                "sha256": _sha256(touch_file),
            },
            "ruler_validation": {
                "path": str(ruler_file.resolve()),
                "sha256": _sha256(ruler_file),
            },
        },
        "limitation": (
            "工具偏移由4个板拟合点与独立标尺约束细化；"
            "2个check点未参与优化，仅用于验收"
        ),
    })
    return result


def main() -> None:
    parser = argparse.ArgumentParser(
        description="用标定板拟合点和独立标尺约束细化 Dummy 指针 TCP")
    parser.add_argument("--touch-points", required=True)
    parser.add_argument("--ruler", required=True)
    parser.add_argument(
        "--output",
        default="calibration_data/results/tool_tip_tcp_refined.json")
    arguments = parser.parse_args()
    result = solve_files(arguments.touch_points, arguments.ruler)
    destination = Path(arguments.output)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8")
    quality = result["quality"]
    print("指针 TCP 细化结果：%s" % destination)
    print("偏移(mm)=%s" % [
        round(value, 4) for value in result["tool_tip_offset_tool_mm"]])
    print("拟合RMS=%.3f mm  检查中位=%.3f mm  检查最大=%.3f mm" % (
        quality["fit_rms_mm"], quality["check_median_mm"],
        quality["check_max_mm"]))
    print("标尺=%.3f mm  验收=%s" % (
        quality["ruler_calculated_mm"],
        "通过" if quality["accepted"] else "未通过"))
    if not quality["accepted"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
