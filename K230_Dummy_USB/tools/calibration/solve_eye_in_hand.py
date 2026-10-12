#!/usr/bin/env python3
"""求解腕部相机的 Eye-in-Hand ``T_wrist_camera``。

坐标约定均使用列向量：

``T_base_wrist @ T_wrist_camera @ T_camera_board = T_base_board``

每个样本必须把一张标定板照片与同一静止时刻的六轴角绑定。求解只读取
关节角和文件，不控制机械臂。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

try:
    from .dummy_fk import forward_kinematics
except ImportError:
    from dummy_fk import forward_kinematics


MIN_FIT_SAMPLES = 6
MIN_CHECK_SAMPLES = 2
THRESHOLDS = {
    "fit_translation_rms_mm": 5.0,
    "fit_translation_max_mm": 10.0,
    "check_translation_median_mm": 7.0,
    "check_translation_max_mm": 12.0,
    "fit_rotation_rms_deg": 1.5,
    "check_rotation_max_deg": 2.5,
    "mount_translation_span_mm": 30.0,
    "mount_rotation_span_deg": 15.0,
}


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _matrix4(value, name: str) -> np.ndarray:
    matrix = np.asarray(value, dtype=np.float64)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError("%s 必须是 4x4 有限数值矩阵" % name)
    if not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0], atol=1e-9):
        raise ValueError("%s 的齐次矩阵末行无效" % name)
    rotation = matrix[:3, :3]
    if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5) or
            abs(float(np.linalg.det(rotation)) - 1.0) > 1e-5):
        raise ValueError("%s 的旋转矩阵无效" % name)
    return matrix


def _rotation_delta_deg(first: np.ndarray, second: np.ndarray) -> float:
    cosine = (float(np.trace(first.T @ second)) - 1.0) * 0.5
    return math.degrees(math.acos(float(np.clip(cosine, -1.0, 1.0))))


def _rms(values) -> float:
    return math.sqrt(float(np.mean(np.square(values))))


def _average_rigid_transforms(transforms) -> np.ndarray:
    """以平移均值和投影到 SO(3) 的旋转均值合并刚体变换。"""

    translations = np.asarray([item[:3, 3] for item in transforms])
    rotation_sum = sum(item[:3, :3] for item in transforms)
    left, _, right_t = np.linalg.svd(rotation_sum)
    rotation = left @ right_t
    if np.linalg.det(rotation) < 0.0:
        left[:, -1] *= -1.0
        rotation = left @ right_t
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = rotation
    result[:3, 3] = translations.mean(axis=0)
    return result


def _pairwise_spans(transforms) -> tuple[float, float]:
    translation_span = 0.0
    rotation_span = 0.0
    for index, first in enumerate(transforms):
        for second in transforms[index + 1:]:
            translation_span = max(
                translation_span,
                float(np.linalg.norm(first[:3, 3] - second[:3, 3])),
            )
            rotation_span = max(
                rotation_span,
                _rotation_delta_deg(first[:3, :3], second[:3, :3]),
            )
    return translation_span, rotation_span


def _resolve_path(dataset_path: Path, raw_path: str) -> Path:
    path = Path(raw_path)
    if not path.is_absolute():
        path = dataset_path.parent / path
    return path.resolve()


def _load_sample_board_pose(sample: dict, dataset_path: Path):
    if "T_camera_board" in sample:
        return _matrix4(sample["T_camera_board"], "T_camera_board"), None
    raw_path = sample.get("board_pose")
    if not isinstance(raw_path, str) or not raw_path:
        raise ValueError("每个样本必须提供 board_pose 或 T_camera_board")
    pose_path = _resolve_path(dataset_path, raw_path)
    pose = json.loads(pose_path.read_text(encoding="utf-8"))
    if not pose.get("quality", {}).get("accepted", False):
        raise ValueError("标定板位姿未通过质量验收: %s" % pose_path)
    return _matrix4(pose.get("T_camera_board"), "T_camera_board"), pose_path


def _load_samples(dataset_path: Path) -> tuple[list[dict], dict]:
    dataset = json.loads(dataset_path.read_text(encoding="utf-8"))
    if dataset.get("camera_mount") != "eye_in_hand":
        raise ValueError("camera_mount 必须明确为 eye_in_hand")
    if dataset.get("camera_mount_frame") != "wrist_before_j6":
        raise ValueError("camera_mount_frame 必须明确为 wrist_before_j6")
    if dataset.get("board_fixed_in_base") is not True:
        raise ValueError("board_fixed_in_base 必须为 true")
    samples = []
    names = set()
    for index, raw in enumerate(dataset.get("samples", [])):
        name = str(raw.get("name", "pose-%02d" % (index + 1)))
        if name in names:
            raise ValueError("样本名称重复: %s" % name)
        names.add(name)
        role = str(raw.get("role", "fit"))
        if role not in ("fit", "check"):
            raise ValueError("样本 role 仅支持 fit 或 check: %s" % name)
        joints = np.asarray(raw.get("joints_deg"), dtype=np.float64)
        if joints.shape != (6,) or not np.isfinite(joints).all():
            raise ValueError("%s.joints_deg 必须包含 6 个有限角度" % name)
        t_camera_board, pose_path = _load_sample_board_pose(
            raw, dataset_path)
        t_base_mount = _matrix4(
            forward_kinematics(joints)["T_base_wrist_before_j6"],
            "T_base_wrist_before_j6")
        samples.append({
            "name": name,
            "role": role,
            "joints_deg": joints.tolist(),
            "T_base_mount": t_base_mount,
            "T_camera_board": t_camera_board,
            "board_pose_path": pose_path,
        })
    fit_count = sum(sample["role"] == "fit" for sample in samples)
    check_count = sum(sample["role"] == "check" for sample in samples)
    if fit_count < MIN_FIT_SAMPLES:
        raise ValueError("Eye-in-Hand 至少需要 %d 个 fit 姿态" %
                         MIN_FIT_SAMPLES)
    if check_count < MIN_CHECK_SAMPLES:
        raise ValueError("Eye-in-Hand 至少需要 %d 个独立 check 姿态" %
                         MIN_CHECK_SAMPLES)
    return samples, dataset


def solve_from_transforms(samples: list[dict],
                          t_base_board) -> dict:
    """由已知板位姿和配对样本求固定的安装坐标系到相机变换。"""

    t_base_board = _matrix4(t_base_board, "T_base_board")
    fit = [sample for sample in samples if sample["role"] == "fit"]
    check = [sample for sample in samples if sample["role"] == "check"]
    if len(fit) < MIN_FIT_SAMPLES or len(check) < MIN_CHECK_SAMPLES:
        raise ValueError("需要至少 6 个 fit 和 2 个独立 check 姿态")

    fit_mount = [_matrix4(
        sample.get("T_base_mount", sample.get("T_base_tcp")),
        "T_base_mount") for sample in fit]
    fit_board = [_matrix4(sample["T_camera_board"], "T_camera_board")
                 for sample in fit]
    translation_span, rotation_span = _pairwise_spans(fit_mount)
    if translation_span < THRESHOLDS["mount_translation_span_mm"]:
        raise ValueError("相机安装坐标系平移跨度不足，至少需要 %.1f mm" %
                         THRESHOLDS["mount_translation_span_mm"])
    if rotation_span < THRESHOLDS["mount_rotation_span_deg"]:
        raise ValueError("相机安装坐标系旋转跨度不足，至少需要 %.1f 度" %
                         THRESHOLDS["mount_rotation_span_deg"])

    # T_base_board 已由独立触碰点求得，因此每个 fit 样本都能直接反算固定
    # 外参。对这些独立估计求刚体均值，比在有限运动范围内仅用相对运动方程
    # 更稳定，并保留 check 姿态作真正的未参与求解验证。
    fit_candidates = [
        np.linalg.inv(t_base_mount) @ t_base_board @
        np.linalg.inv(t_camera_board)
        for t_base_mount, t_camera_board in zip(fit_mount, fit_board)
    ]
    t_mount_camera = _matrix4(
        _average_rigid_transforms(fit_candidates), "T_mount_camera")

    evaluated = []
    for sample in samples:
        t_base_mount = _matrix4(
            sample.get("T_base_mount", sample.get("T_base_tcp")),
            "T_base_mount")
        t_camera_board = _matrix4(
            sample["T_camera_board"], "T_camera_board")
        candidate = (
            np.linalg.inv(t_base_mount) @ t_base_board @
            np.linalg.inv(t_camera_board))
        predicted = t_base_mount @ t_mount_camera @ t_camera_board
        translation_error = float(np.linalg.norm(
            predicted[:3, 3] - t_base_board[:3, 3]))
        rotation_error = _rotation_delta_deg(
            predicted[:3, :3], t_base_board[:3, :3])
        evaluated.append({
            "name": sample["name"],
            "role": sample["role"],
            "translation_error_mm": translation_error,
            "rotation_error_deg": rotation_error,
            "sample_T_mount_camera": candidate.tolist(),
            "predicted_T_base_board": predicted.tolist(),
        })

    fit_translation = [item["translation_error_mm"] for item in evaluated
                       if item["role"] == "fit"]
    check_translation = [item["translation_error_mm"] for item in evaluated
                         if item["role"] == "check"]
    fit_rotation = [item["rotation_error_deg"] for item in evaluated
                    if item["role"] == "fit"]
    check_rotation = [item["rotation_error_deg"] for item in evaluated
                      if item["role"] == "check"]
    metrics = {
        "fit_translation_rms_mm": _rms(fit_translation),
        "fit_translation_max_mm": float(max(fit_translation)),
        "check_translation_median_mm": float(np.median(check_translation)),
        "check_translation_max_mm": float(max(check_translation)),
        "fit_rotation_rms_deg": _rms(fit_rotation),
        "fit_rotation_max_deg": float(max(fit_rotation)),
        "check_rotation_median_deg": float(np.median(check_rotation)),
        "check_rotation_max_deg": float(max(check_rotation)),
        "mount_translation_span_mm": translation_span,
        "mount_rotation_span_deg": rotation_span,
    }
    accepted = (
        metrics["fit_translation_rms_mm"] <=
        THRESHOLDS["fit_translation_rms_mm"] and
        metrics["fit_translation_max_mm"] <=
        THRESHOLDS["fit_translation_max_mm"] and
        metrics["check_translation_median_mm"] <=
        THRESHOLDS["check_translation_median_mm"] and
        metrics["check_translation_max_mm"] <=
        THRESHOLDS["check_translation_max_mm"] and
        metrics["fit_rotation_rms_deg"] <=
        THRESHOLDS["fit_rotation_rms_deg"] and
        metrics["check_rotation_max_deg"] <=
        THRESHOLDS["check_rotation_max_deg"]
    )
    return {
        "T_mount_camera": t_mount_camera.tolist(),
        "T_camera_mount": np.linalg.inv(t_mount_camera).tolist(),
        "solve_method": (
            "known_T_base_board absolute per-sample transform mean; "
            "check poses excluded"),
        "quality": {
            "accepted": bool(accepted),
            "fit_samples": len(fit),
            "check_samples": len(check),
            **metrics,
            "thresholds": dict(THRESHOLDS),
        },
        "samples": evaluated,
    }


def solve(dataset_path: str | Path,
          board_in_base_path: str | Path) -> dict:
    dataset_file = Path(dataset_path).resolve()
    board_file = Path(board_in_base_path).resolve()
    board_data = json.loads(board_file.read_text(encoding="utf-8"))
    if (board_data.get("status") != "accepted" or
            not board_data.get("quality", {}).get("accepted", False)):
        raise ValueError("T_base_board 尚未通过质量验收")
    t_base_board = _matrix4(board_data.get("T_base_board"), "T_base_board")
    samples, dataset = _load_samples(dataset_file)
    result = solve_from_transforms(samples, t_base_board)
    result["T_wrist_camera"] = result.pop("T_mount_camera")
    result["T_camera_wrist"] = result.pop("T_camera_mount")
    result.update({
        "schema_version": 2,
        "status": "accepted" if result["quality"]["accepted"] else "rejected",
        "calibration_type": "eye_in_hand",
        "camera_mount": "robot_wrist_before_j6",
        "camera_mount_frame": "wrist_before_j6_same_origin_as_tcp",
        "length_unit": "mm",
        "transform_convention": (
            "column_vector; T_base_wrist_before_j6 @ T_wrist_camera @ "
            "T_camera_board = T_base_board"),
        "T_base_board": t_base_board.tolist(),
        "sources": {
            "dataset": {"path": str(dataset_file),
                        "sha256": _sha256(dataset_file)},
            "board_in_base": {"path": str(board_file),
                              "sha256": _sha256(board_file)},
            "intrinsics": dataset.get("intrinsics"),
            "board": dataset.get("board"),
        },
    })
    for output, source in zip(result["samples"], samples):
        if source["board_pose_path"] is not None:
            output["board_pose"] = str(source["board_pose_path"])
            output["board_pose_sha256"] = _sha256(
                source["board_pose_path"])
        output["joints_deg"] = source["joints_deg"]
    return result


def main() -> None:
    parser = argparse.ArgumentParser(
        description="求解腕部相机 Eye-in-Hand T_wrist_camera（只读，不运动）")
    parser.add_argument(
        "--dataset", required=True,
        help="包含同步 joints_deg 与逐姿态 board_pose 的样本清单")
    parser.add_argument(
        "--board-in-base",
        default="calibration_data/results/board_in_base.json")
    parser.add_argument(
        "--output",
        default="calibration_data/results/eye_in_hand.json")
    arguments = parser.parse_args()
    result = solve(arguments.dataset, arguments.board_in_base)
    destination = Path(arguments.output)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    quality = result["quality"]
    print("Eye-in-Hand 结果：%s" % destination)
    print(
        "拟合平移RMS=%.3f mm  独立检查最大=%.3f mm  "
        "独立检查旋转最大=%.3f deg  验收=%s" % (
            quality["fit_translation_rms_mm"],
            quality["check_translation_max_mm"],
            quality["check_rotation_max_deg"],
            "通过" if quality["accepted"] else "未通过",
        )
    )
    if not quality["accepted"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
