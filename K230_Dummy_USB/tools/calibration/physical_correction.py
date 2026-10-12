#!/usr/bin/env python3
"""Apply the physically validated board-plane robot command correction.

This correction is independent of camera mounting. It maps a desired physical
point in Board coordinates to the Board point that should be passed to
``T_base_board`` and the downstream IK solver. For vision, first use a valid
Eye-in-Hand transform to obtain Board coordinates.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Iterable


DEFAULT_CORRECTION = Path(
    "calibration_data/results/board_command_physical_correction.json")


def _finite_triplet(name: str, values: Iterable[float]) -> tuple[float, ...]:
    result = tuple(float(value) for value in values)
    if len(result) != 3 or not all(math.isfinite(value) for value in result):
        raise ValueError("%s must contain three finite values" % name)
    return result


def load_correction(path: str | Path = DEFAULT_CORRECTION) -> dict:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("status") != "accepted":
        raise ValueError("physical correction has not been accepted")
    if not data.get("quality", {}).get("accepted", False):
        raise ValueError("physical correction quality has not been accepted")
    matrix = data.get("transform", {}).get(
        "command_xy_matrix_for_row_vector_xy1")
    z_coeff = data.get("transform", {}).get(
        "command_z_offset_coeff_for_row_vector_xy1")
    if (not isinstance(matrix, list) or len(matrix) != 3 or
            any(not isinstance(row, list) or len(row) != 2
                for row in matrix)):
        raise ValueError("XY correction matrix must be 3x2")
    flat = [value for row in matrix for value in row]
    _finite_triplet("first three XY coefficients", flat[:3])
    _finite_triplet("last three XY coefficients", flat[3:])
    _finite_triplet("Z correction coefficients", z_coeff or ())
    return data


def in_validated_region(point_mm: Iterable[float], correction: dict) -> bool:
    x, y, _ = _finite_triplet("point_mm", point_mm)
    region = correction.get("validated_physical_region_board_mm", {})
    x_range = region.get("x")
    y_range = region.get("y")
    if (not isinstance(x_range, list) or len(x_range) != 2 or
            not isinstance(y_range, list) or len(y_range) != 2):
        raise ValueError("validated physical region is missing")
    return (float(x_range[0]) <= x <= float(x_range[1]) and
            float(y_range[0]) <= y <= float(y_range[1]))


def correct_board_point(
        point_mm: Iterable[float], correction: dict,
        allow_extrapolation: bool = False) -> tuple[float, float, float]:
    """Return the model Board command for a desired physical Board point."""

    x, y, z = _finite_triplet("point_mm", point_mm)
    if not allow_extrapolation and not in_validated_region(
            (x, y, z), correction):
        raise ValueError(
            "point is outside the physically validated X/Y region")
    transform = correction["transform"]
    matrix = transform["command_xy_matrix_for_row_vector_xy1"]
    z_coeff = transform["command_z_offset_coeff_for_row_vector_xy1"]
    x_command = x * matrix[0][0] + y * matrix[1][0] + matrix[2][0]
    y_command = x * matrix[0][1] + y * matrix[1][1] + matrix[2][1]
    z_command = z + x * z_coeff[0] + y * z_coeff[1] + z_coeff[2]
    return float(x_command), float(y_command), float(z_command)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Apply validated board-plane robot command correction")
    parser.add_argument("--point", nargs=3, type=float, required=True,
                        metavar=("X", "Y", "Z"))
    parser.add_argument("--correction", default=str(DEFAULT_CORRECTION))
    parser.add_argument(
        "--allow-extrapolation", action="store_true",
        help="allow a point outside the physically validated X/Y region")
    arguments = parser.parse_args()
    correction = load_correction(arguments.correction)
    result = correct_board_point(
        arguments.point, correction,
        allow_extrapolation=arguments.allow_extrapolation)
    print("commanded_board_mm = [%.9f, %.9f, %.9f]" % result)


if __name__ == "__main__":
    main()
