#!/usr/bin/env python3
"""用枢轴法标定 Dummy 固件 TCP 到指针尖端的三维偏移。"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

try:
    from .dummy_fk import forward_kinematics
except ImportError:
    from dummy_fk import forward_kinematics


def _rotation_delta_deg(first: np.ndarray, second: np.ndarray) -> float:
    cosine = (float(np.trace(first.T @ second)) - 1.0) * 0.5
    return math.degrees(math.acos(float(np.clip(cosine, -1.0, 1.0))))


def solve_pivot(transforms) -> dict:
    """求解 ``R_i * p_tcp + t_i = p_pivot``。

    ``transforms`` 是一组 Base<-TCP 齐次矩阵。返回 TCP 坐标系中的
    指针尖偏移和固定枢轴点在 Base 坐标系中的位置。
    """

    matrices = [np.asarray(item, dtype=np.float64) for item in transforms]
    if len(matrices) < 6:
        raise ValueError("指针 TCP 标定至少需要 6 个不同末端姿态")
    for matrix in matrices:
        if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
            raise ValueError("每个 TCP 位姿必须是有限的 4x4 齐次矩阵")

    blocks = []
    values = []
    for matrix in matrices:
        blocks.append(np.column_stack([matrix[:3, :3], -np.eye(3)]))
        values.append(-matrix[:3, 3])
    design = np.row_stack(blocks)
    target = np.concatenate(values)
    solution, _, rank, singular_values = np.linalg.lstsq(
        design, target, rcond=None)
    tip_tcp = solution[:3]
    pivot_base = solution[3:]
    predicted = np.asarray([
        matrix[:3, :3] @ tip_tcp + matrix[:3, 3]
        for matrix in matrices
    ])
    residual_vectors = predicted - pivot_base
    residual_mm = np.linalg.norm(residual_vectors, axis=1)
    rms_mm = math.sqrt(float(np.mean(residual_mm * residual_mm)))
    max_mm = float(np.max(residual_mm))
    orientation_spread = max(
        _rotation_delta_deg(first[:3, :3], second[:3, :3])
        for index, first in enumerate(matrices)
        for second in matrices[index + 1:]
    )
    condition = float(singular_values[0] / singular_values[-1]) \
        if singular_values[-1] > 0 else float("inf")
    accepted = (
        int(rank) == 6 and
        orientation_spread >= 20.0 and
        rms_mm <= 2.0 and
        max_mm <= 4.0 and
        condition <= 100.0
    )
    return {
        "tool_tip_offset_tool_mm": tip_tcp.tolist(),
        "pivot_point_base_mm": pivot_base.tolist(),
        "quality": {
            "accepted": accepted,
            "samples": len(matrices),
            "matrix_rank": int(rank),
            "condition_number": condition,
            "orientation_spread_deg": orientation_spread,
            "residual_rms_mm": rms_mm,
            "residual_max_mm": max_mm,
            "thresholds": {
                "minimum_samples": 6,
                "matrix_rank": 6,
                "condition_number": 100.0,
                "orientation_spread_deg": 20.0,
                "residual_rms_mm": 2.0,
                "residual_max_mm": 4.0,
            },
        },
        "residuals_mm": residual_mm.tolist(),
    }


def solve_file(path: str | Path) -> dict:
    source = Path(path)
    data = json.loads(source.read_text(encoding="utf-8"))
    samples = data.get("samples", [])
    transforms = []
    names = []
    joints = []
    for sample in samples:
        angles = sample.get("joints_deg")
        if angles is None:
            raise ValueError("姿态 %s 尚未填写 joints_deg" %
                             sample.get("name", "未命名"))
        fk = forward_kinematics(angles)
        transforms.append(fk["T_base_tcp"])
        names.append(str(sample.get("name", "pose_%d" % (len(names) + 1))))
        joints.append(list(map(float, angles)))
    result = solve_pivot(transforms)
    result.update({
        "schema_version": 1,
        "length_unit": "mm",
        "transform_convention": "p_base=T_base_tcp*p_tcp",
        "samples": [
            {
                "name": name,
                "joints_deg": angle,
                "residual_mm": result["residuals_mm"][index],
            }
            for index, (name, angle) in enumerate(zip(names, joints))
        ],
        "source": str(source.resolve()),
    })
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description="Dummy 指针尖端 TCP 枢轴标定")
    parser.add_argument("--input", required=True, help="包含关节角的枢轴姿态 JSON")
    parser.add_argument(
        "--output",
        default="calibration_data/results/tool_tip_tcp.json")
    arguments = parser.parse_args()
    result = solve_file(arguments.input)
    destination = Path(arguments.output)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8")
    quality = result["quality"]
    print("指针 TCP 标定结果：%s" % destination)
    print("偏移(mm)=%s  姿态跨度=%.2f deg  RMS=%.3f mm  最大=%.3f mm  验收=%s" % (
        [round(value, 4) for value in result["tool_tip_offset_tool_mm"]],
        quality["orientation_spread_deg"],
        quality["residual_rms_mm"],
        quality["residual_max_mm"],
        "通过" if quality["accepted"] else "未通过",
    ))
    if not quality["accepted"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
