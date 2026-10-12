"""Single-source loader and transforms for the active gripper-center TCP."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Iterable

import numpy as np


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = ROOT / "calibration_data/results/gripper_tcp_active.json"


def _vector(values: Iterable[float], size: int, name: str) -> np.ndarray:
    result = np.asarray(list(values), dtype=np.float64)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f"{name} 必须包含 {size} 个有限数值")
    return result


def load_active_gripper_tcp(path: str | Path = DEFAULT_CONFIG, *,
                            allow_blocked: bool = False) -> dict:
    config = json.loads(Path(path).read_text(encoding="utf-8"))
    if config.get("status") != "active" and not (
            allow_blocked and config.get("status") == "blocked_after_second_table_contact"):
        raise ValueError("夹爪 TCP 配置不是 active")
    if config.get("length_unit") != "mm" or config.get("angle_unit") != "degree":
        raise ValueError("夹爪 TCP 配置单位必须为 mm / degree")
    gripper = _vector(config["gripper_tcp_offset_tool_mm"], 3, "夹爪 TCP")
    method = config.get("calibration_method")
    if method == "pointer_axis_translation":
        pointer = _vector(config["source_pointer_tcp_offset_tool_mm"], 3, "指针 TCP")
        delta = _vector(config["migration_delta_tool_mm"], 3, "迁移偏移")
        distance = float(config["pointer_tip_to_gripper_center_mm"])
        if not np.isfinite(distance) or abs(distance - 34.0) > 1e-9:
            raise ValueError("指针到夹爪中心距离不是 34.0 mm")
        if config.get("pointer_axis_in_tool_frame") != "+Z":
            raise ValueError("当前项目只接受已核对的工具 +Z 指针轴")
        if np.linalg.norm((pointer + delta) - gripper) > 1e-9:
            raise ValueError("夹爪 TCP 与指针 TCP 迁移关系不一致")
        if np.linalg.norm(delta - np.array([0.0, 0.0, -distance])) > 1e-9:
            raise ValueError("34 mm 偏移没有沿工具 -Z 应用")
    elif method == "direct_gripper_center_two_pose_fit":
        fit = config.get("direct_fit", {})
        transfer = config.get("pointer_transfer", {})
        if (int(fit.get("source_samples", 0)) < 2 or
                not np.isfinite(float(fit.get("residual_rms_mm", float("nan")))) or
                float(fit["residual_rms_mm"]) > 5.0):
            raise ValueError("夹爪 TCP 两姿态拟合质量无效")
        if transfer.get("status") != "invalidated_by_real_grasp_tests":
            raise ValueError("失效的指针迁移仍未明确隔离")
    elif method == "direct_measured_tool_axis":
        measurement = config.get("direct_measurement", {})
        distance = float(measurement.get("flange_to_gripper_center_mm", float("nan")))
        if (not np.isfinite(distance) or abs(distance - 125.0) > 1e-9 or
                measurement.get("axis_in_tool_frame") != "+Z"):
            raise ValueError("夹爪中心 125 mm 工具轴测量配置无效")
        if np.linalg.norm(gripper - np.array([0.0, 0.0, distance])) > 1e-9:
            raise ValueError("夹爪 TCP 未沿工具 +Z 应用 125 mm")
        if measurement.get("six_pose_tcp_fit_used") is not False:
            raise ValueError("直接测量配置错误混入六姿态拟合")
    else:
        raise ValueError("未知夹爪 TCP 标定方法")
    if config.get("usage", {}).get("apply_offset_exactly_once") is not True:
        raise ValueError("TCP 配置未声明单次应用规则")
    return config


def tcp_point_from_firmware_pose(position_mm: Iterable[float],
                                 rotation_base_tool: Iterable[Iterable[float]],
                                 offset_tool_mm: Iterable[float]) -> np.ndarray:
    position = _vector(position_mm, 3, "固件 TCP 位置")
    rotation = np.asarray(rotation_base_tool, dtype=np.float64)
    offset = _vector(offset_tool_mm, 3, "工具偏移")
    if rotation.shape != (3, 3) or not np.isfinite(rotation).all():
        raise ValueError("工具旋转必须为有限 3x3 矩阵")
    return position + rotation @ offset


def firmware_origin_for_tcp_target(target_base_mm: Iterable[float],
                                   rotation_base_tool: Iterable[Iterable[float]],
                                   offset_tool_mm: Iterable[float]) -> np.ndarray:
    """Convert a gripper-center target into the firmware TCP origin.

    The active gripper calibration is already contained in ``offset_tool_mm``.
    Callers must not add another pointer or visual-coordinate compensation.
    """

    target = _vector(target_base_mm, 3, "夹爪中心目标")
    rotation = np.asarray(rotation_base_tool, dtype=np.float64)
    offset = _vector(offset_tool_mm, 3, "工具偏移")
    if rotation.shape != (3, 3) or not np.isfinite(rotation).all():
        raise ValueError("工具旋转必须为有限 3x3 矩阵")
    return target - rotation @ offset
