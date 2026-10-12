#!/usr/bin/env python3
"""由工具触碰点求固定标定板的 ``T_base_board``；与相机安装方式无关。"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

try:
    from .solve_eye_to_hand import (
        _sample_base_point,
        _sha256,
        _transform_points,
        rigid_transform,
    )
except ImportError:
    from solve_eye_to_hand import (
        _sample_base_point,
        _sha256,
        _transform_points,
        rigid_transform,
    )


def solve(touch_path: str | Path) -> dict:
    touch_file = Path(touch_path)
    touch = json.loads(touch_file.read_text(encoding="utf-8"))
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
    if len(check) < 2:
        raise ValueError("至少需要 2 个独立的 role=check 验证点")
    transform = rigid_transform(
        [item["board_point_mm"] for item in fit],
        [item["base_point_mm"] for item in fit],
    )
    predicted = _transform_points(
        transform, [item["board_point_mm"] for item in samples])
    for item, point in zip(samples, predicted):
        delta = point - np.asarray(item["base_point_mm"])
        item["predicted_base_point_mm"] = point.tolist()
        item["error_vector_mm"] = delta.tolist()
        item["error_mm"] = float(np.linalg.norm(delta))
    fit_errors = [item["error_mm"] for item in fit]
    check_errors = [item["error_mm"] for item in check]
    fit_rms = math.sqrt(float(np.mean(np.square(fit_errors))))
    check_median = float(np.median(check_errors))
    check_max = float(max(check_errors))
    accepted = fit_rms <= 3.0 and check_median <= 5.0 and check_max <= 10.0
    return {
        "schema_version": 1,
        "status": "accepted" if accepted else "rejected",
        "length_unit": "mm",
        "transform_convention": "column_vector; p_base=T_base_board*p_board",
        "T_base_board": transform.tolist(),
        "quality": {
            "accepted": bool(accepted),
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
            "touch_points": {
                "path": str(touch_file.resolve()),
                "sha256": _sha256(touch_file),
            },
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="由板面触碰点求 T_base_board（与相机安装方式无关）")
    parser.add_argument("--touch-points", required=True)
    parser.add_argument(
        "--output", default="calibration_data/results/board_in_base.json")
    arguments = parser.parse_args()
    result = solve(arguments.touch_points)
    destination = Path(arguments.output)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    quality = result["quality"]
    print("标定板基座位姿：%s" % destination)
    print("拟合RMS=%.3f mm  检查中位=%.3f mm  检查最大=%.3f mm  验收=%s" % (
        quality["fit_rms_mm"], quality["check_median_mm"],
        quality["check_max_mm"],
        "通过" if quality["accepted"] else "未通过",
    ))
    if not quality["accepted"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
