#!/usr/bin/env python3
"""固定相机专用的旧 Eye-to-Hand 求解器。

本项目实物相机安装在机器人末端，不得使用本工具生成运行时外参。正确入口是
``solve_eye_in_hand.py``。本文件仅保留固定相机算法和历史回归测试。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

try:
    from .dummy_fk import tool_point_in_base
except ImportError:
    from dummy_fk import tool_point_in_base


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rigid_transform(source_points, target_points) -> np.ndarray:
    """Kabsch：求 target = R*source + t。"""

    source = np.asarray(source_points, dtype=np.float64)
    target = np.asarray(target_points, dtype=np.float64)
    if source.shape != target.shape or source.ndim != 2 or source.shape[1] != 3:
        raise ValueError("source/target 必须是相同尺寸的 Nx3 点集")
    if len(source) < 3:
        raise ValueError("刚体配准至少需要 3 个点")
    if np.linalg.matrix_rank(source - source.mean(axis=0)) < 2:
        raise ValueError("板上标定点不能共线")
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    covariance = (source - source_center).T @ (target - target_center)
    u, _, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1, :] *= -1.0
        rotation = vt.T @ u.T
    translation = target_center - rotation @ source_center
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


def _transform_points(transform, points):
    points = np.asarray(points, dtype=np.float64)
    homogeneous = np.column_stack([points, np.ones(len(points))])
    return (np.asarray(transform) @ homogeneous.T).T[:, :3]


def _sample_base_point(sample, tip_offset):
    if "base_point_mm" in sample:
        value = np.asarray(sample["base_point_mm"], dtype=np.float64)
        if value.shape != (3,) or not np.isfinite(value).all():
            raise ValueError("base_point_mm 必须包含 3 个有限数值")
        return value.tolist(), "recorded_base_point"
    if "joints_deg" in sample:
        return tool_point_in_base(sample["joints_deg"], tip_offset), "fk_from_joints"
    raise ValueError("每个触碰样本必须提供 base_point_mm 或 joints_deg")


def solve(touch_path: str | Path, board_pose_path: str | Path,
          intrinsics_path: str | Path) -> dict:
    touch_file = Path(touch_path)
    pose_file = Path(board_pose_path)
    intrinsics_file = Path(intrinsics_path)
    touch = json.loads(touch_file.read_text(encoding="utf-8"))
    pose = json.loads(pose_file.read_text(encoding="utf-8"))
    intrinsics = json.loads(intrinsics_file.read_text(encoding="utf-8"))
    if not pose.get("quality", {}).get("accepted", False):
        raise ValueError("T_camera_board 尚未通过质量验收")
    if not intrinsics.get("quality", {}).get("accepted", False):
        raise ValueError("相机内参尚未通过质量验收")
    tip_offset = touch.get("tool_tip_offset_tool_mm")
    if tip_offset is None:
        raise ValueError("触碰数据缺少 tool_tip_offset_tool_mm")

    samples = []
    for raw in touch.get("samples", []):
        board_point = np.asarray(raw.get("board_point_mm"), dtype=np.float64)
        if board_point.shape != (3,) or not np.isfinite(board_point).all():
            raise ValueError("board_point_mm 必须包含 3 个有限数值")
        base_point, source = _sample_base_point(raw, tip_offset)
        samples.append({
            "name": str(raw.get("name", "point-%d" % (len(samples) + 1))),
            "role": str(raw.get("role", "fit")),
            "board_point_mm": board_point.tolist(),
            "base_point_mm": base_point,
            "base_point_source": source,
        })
    fit = [item for item in samples if item["role"] == "fit"]
    check = [item for item in samples if item["role"] == "check"]
    if len(fit) < 4:
        raise ValueError("至少需要 4 个 role=fit 的不共线触碰点")
    t_base_board = rigid_transform(
        [item["board_point_mm"] for item in fit],
        [item["base_point_mm"] for item in fit],
    )
    predicted = _transform_points(
        t_base_board, [item["board_point_mm"] for item in samples])
    errors = []
    for item, point in zip(samples, predicted):
        delta = point - np.asarray(item["base_point_mm"])
        error = float(np.linalg.norm(delta))
        item["predicted_base_point_mm"] = point.tolist()
        item["error_vector_mm"] = delta.tolist()
        item["error_mm"] = error
        errors.append(error)
    fit_errors = [item["error_mm"] for item in samples if item["role"] == "fit"]
    check_errors = [item["error_mm"] for item in samples if item["role"] == "check"]
    if len(check_errors) < 2:
        raise ValueError("至少需要 2 个独立的 role=check 验证点")
    t_camera_board = np.asarray(pose["T_camera_board"], dtype=np.float64)
    t_base_camera = t_base_board @ np.linalg.inv(t_camera_board)
    t_camera_base = np.linalg.inv(t_base_camera)
    fit_rms = math.sqrt(float(np.mean(np.square(fit_errors))))
    check_median = float(np.median(check_errors))
    check_max = float(max(check_errors))
    accepted = fit_rms <= 3.0 and check_median <= 5.0 and check_max <= 10.0
    return {
        "schema_version": 1,
        "calibration_type": "fixed_camera_eye_to_hand",
        "camera_mount_requirement": "camera_fixed_in_base",
        "length_unit": "mm",
        "transform_convention": "column_vector",
        "T_base_camera": t_base_camera.tolist(),
        "T_camera_base": t_camera_base.tolist(),
        "T_base_board": t_base_board.tolist(),
        "quality": {
            "accepted": accepted,
            "fit_points": len(fit),
            "check_points": len(check),
            "fit_rms_mm": fit_rms,
            "check_median_mm": check_median,
            "check_max_mm": check_max,
            "thresholds": {
                "fit_rms_mm": 3.0,
                "check_median_mm": 5.0,
                "check_max_mm": 10.0,
            },
        },
        "tool_tip_offset_tool_mm": list(map(float, tip_offset)),
        "samples": samples,
        "sources": {
            "touch_points": {"path": str(touch_file.resolve()),
                             "sha256": _sha256(touch_file)},
            "board_pose": {"path": str(pose_file.resolve()),
                           "sha256": _sha256(pose_file)},
            "intrinsics": {"path": str(intrinsics_file.resolve()),
                           "sha256": _sha256(intrinsics_file)},
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="固定相机 Eye-to-Hand T_base_camera（不适用于本机末端相机）")
    parser.add_argument("--touch-points", required=True)
    parser.add_argument(
        "--board-pose",
        default="calibration_data/results/board_pose_camera.json")
    parser.add_argument(
        "--intrinsics",
        default="calibration_data/results/camera_intrinsics.json")
    parser.add_argument(
        "--output",
        default="calibration_data/results/eye_to_hand.json")
    parser.add_argument(
        "--allow-fixed-camera-model",
        action="store_true",
        help="仅在相机确实固定在机器人外部时显式允许旧模型",
    )
    arguments = parser.parse_args()
    if not arguments.allow_fixed_camera_model:
        parser.error(
            "本机相机安装在机械臂末端；禁止生成固定 T_base_camera。"
            "请改用 tools/calibration/solve_eye_in_hand.py")
    result = solve(
        arguments.touch_points, arguments.board_pose, arguments.intrinsics)
    destination = Path(arguments.output)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    quality = result["quality"]
    print("Eye-to-Hand 结果：%s" % destination)
    print("拟合RMS=%.3f mm  检查中位=%.3f mm  检查最大=%.3f mm  验收=%s" % (
        quality["fit_rms_mm"], quality["check_median_mm"],
        quality["check_max_mm"],
        "通过" if quality["accepted"] else "未通过",
    ))
    if not quality["accepted"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
