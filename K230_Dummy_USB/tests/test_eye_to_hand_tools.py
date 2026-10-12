#!/usr/bin/env python3
"""Dummy FK 与 Eye-to-Hand 求解器离线测试。"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import tempfile

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.calibration.dummy_fk import (  # noqa: E402
    forward_kinematics,
    tool_point_in_base,
)
from tools.calibration.solve_eye_to_hand import (  # noqa: E402
    rigid_transform,
    solve,
)
from tools.calibration.calibrate_tool_tip import solve_pivot  # noqa: E402
from tools.calibration.record_touch_point import (  # noqa: E402
    geometry_check,
)
from tools.calibration.refine_tool_tip_from_board import (  # noqa: E402
    refine_offset,
)


def _rotation_xyz(rx, ry, rz):
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    x = np.asarray([[1, 0, 0], [0, cx, -sx], [0, sx, cx]], float)
    y = np.asarray([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]], float)
    z = np.asarray([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], float)
    return z @ y @ x


def _transform(rotation, translation):
    result = np.eye(4, dtype=float)
    result[:3, :3] = rotation
    result[:3, 3] = translation
    return result


def _apply(transform, points):
    points = np.asarray(points, float)
    homogeneous = np.column_stack([points, np.ones(len(points))])
    return (transform @ homogeneous.T).T[:, :3]


def test_dummy_fk_matches_firmware_reference_pose():
    # REF 固件初始化姿态 currentJoints=(0,0,90,0,0,0) 的冻结参考值。
    result = forward_kinematics((0, 0, 90, 0, 0, 0))
    assert np.allclose(result["position_mm"], [222.0, 0.0, 307.0], atol=1e-6)
    rotation = np.asarray(result["rotation_matrix"])
    assert np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-12)
    assert abs(np.linalg.det(rotation) - 1.0) < 1e-12
    assert np.allclose(result["abc_deg"], [0.0, 90.0, 0.0], atol=1e-6)
    # 该姿态工具 +Z 指向 Base +X，所以 +30 mm 偏移只增加 Base X。
    point = tool_point_in_base((0, 0, 90, 0, 0, 0), (0, 0, 30))
    assert np.allclose(point, [252.0, 0.0, 307.0], atol=1e-6)


def test_rigid_transform_recovers_planar_correspondence():
    board = np.asarray([
        [0, 0, 0], [182, 0, 0], [0, 220, 0],
        [182, 220, 0], [76, 76, 0], [106, 144, 0],
    ], float)
    expected = _transform(
        _rotation_xyz(math.radians(4), math.radians(-7), math.radians(22)),
        [135.0, -48.0, 12.0],
    )
    actual = rigid_transform(board, _apply(expected, board))
    assert np.allclose(actual, expected, atol=1e-9)


def test_eye_to_hand_composition_and_independent_checks():
    board_points = np.asarray([
        [0, 0, 0], [182, 0, 0], [0, 220, 0], [182, 220, 0],
        [76, 76, 0], [106, 144, 0],
        [76, 0, 0], [0, 76, 0], [182, 76, 0],
        [0, 182, 0], [182, 182, 0], [76, 190, 0],
    ], float)
    t_base_board = _transform(
        _rotation_xyz(math.radians(2), math.radians(3), math.radians(-18)),
        [205.0, -110.0, 28.0],
    )
    t_camera_board = _transform(
        _rotation_xyz(math.radians(178), math.radians(5), math.radians(8)),
        [-75.0, -95.0, 610.0],
    )
    base_points = _apply(t_base_board, board_points)
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        touch_path = root / "touch.json"
        pose_path = root / "pose.json"
        intrinsics_path = root / "intrinsics.json"
        touch_path.write_text(json.dumps({
            "tool_tip_offset_tool_mm": [0, 0, 50],
            "samples": [
                {
                    "name": "p%d" % index,
                    "role": "fit" if index < 6 else "check",
                    "board_point_mm": board_points[index].tolist(),
                    "base_point_mm": base_points[index].tolist(),
                }
                for index in range(len(board_points))
            ],
        }), encoding="utf-8")
        pose_path.write_text(json.dumps({
            "quality": {"accepted": True},
            "T_camera_board": t_camera_board.tolist(),
        }), encoding="utf-8")
        intrinsics_path.write_text(json.dumps({
            "quality": {"accepted": True},
        }), encoding="utf-8")
        result = solve(touch_path, pose_path, intrinsics_path)
    expected = t_base_board @ np.linalg.inv(t_camera_board)
    assert result["quality"]["accepted"] is True
    assert result["quality"]["check_points"] == 6
    assert result["quality"]["check_max_mm"] < 1e-8
    assert np.allclose(result["T_base_board"], t_base_board, atol=1e-9)
    assert np.allclose(result["T_base_camera"], expected, atol=1e-9)
    assert np.allclose(
        np.asarray(result["T_base_camera"]) @
        np.asarray(result["T_camera_base"]),
        np.eye(4), atol=1e-9)


def test_pivot_calibration_recovers_tool_tip_offset():
    tip_tcp = np.asarray([2.5, -1.5, 86.0])
    pivot_base = np.asarray([185.0, -42.0, 16.0])
    rotations = [
        _rotation_xyz(math.radians(rx), math.radians(ry), math.radians(rz))
        for rx, ry, rz in (
            (0, 0, 0), (18, 0, 0), (-16, 8, 0),
            (0, 20, 6), (10, -18, -8), (-12, -14, 15),
        )
    ]
    transforms = [
        _transform(rotation, pivot_base - rotation @ tip_tcp)
        for rotation in rotations
    ]
    result = solve_pivot(transforms)
    assert result["quality"]["accepted"] is True
    assert np.allclose(result["tool_tip_offset_tool_mm"], tip_tcp, atol=1e-9)
    assert np.allclose(result["pivot_point_base_mm"], pivot_base, atol=1e-9)
    assert result["quality"]["residual_max_mm"] < 1e-9


def test_ruler_pair_validates_effective_168mm_tool_offset():
    first = [-20.07689, 27.76059, 122.8905,
             9.108281, -4.611938, -72.98438]
    second = [-15.84422, 55.28737, 85.2975,
              9.107859, -4.316906, -93.28359]
    data = {
        "tool_tip_offset_tool_mm": [0.0, 0.0, 168.0],
        "samples": [
            {"name": "a", "board_point_mm": [0, 0, 0],
             "joints_deg": first},
            {"name": "b", "board_point_mm": [100, 0, 0],
             "joints_deg": None},
        ],
    }
    result = geometry_check(data, "b", second, tolerance_mm=2.0)
    assert result["accepted"] is True
    assert len(result["checks"]) == 1
    assert abs(result["checks"][0]["robot_distance_mm"] - 100.0) < 0.3
    rejected = geometry_check(data, "b", first, tolerance_mm=2.0)
    assert rejected["accepted"] is False


def test_board_and_ruler_refinement_preserves_independent_checks():
    board = np.asarray([
        [0, 0, 0], [182, 0, 0], [0, 220, 0],
        [182, 220, 0], [76, 76, 0], [106, 144, 0],
    ], float)
    t_base_board = _transform(
        _rotation_xyz(math.radians(3), math.radians(-2), math.radians(-16)),
        [280.0, 125.0, -42.0],
    )
    base_points = _apply(t_base_board, board)
    expected_offset = np.asarray([-0.5, 6.0, 175.0])
    tool_rotations = [
        _rotation_xyz(math.radians(rx), math.radians(ry), math.radians(rz))
        for rx, ry, rz in (
            (0, -12, -80), (3, -8, -102), (1, 14, -138),
            (4, -5, -126), (2, 3, -128), (5, 2, -137),
        )
    ]
    transforms = [
        _transform(rotation, point - rotation @ expected_offset)
        for rotation, point in zip(tool_rotations, base_points)
    ]
    ruler_rotations = [
        _rotation_xyz(math.radians(8), math.radians(-5), math.radians(-72)),
        _rotation_xyz(math.radians(9), math.radians(-4), math.radians(-94)),
    ]
    ruler_points = [np.asarray([310.0, -120.0, -35.0]),
                    np.asarray([410.0, -120.0, -35.0])]
    ruler_transforms = [
        _transform(rotation, point - rotation @ expected_offset)
        for rotation, point in zip(ruler_rotations, ruler_points)
    ]
    result = refine_offset(
        board,
        transforms,
        ["fit", "fit", "fit", "fit", "check", "check"],
        ruler_transforms,
        100.0,
        [0.0, 0.0, 168.0],
    )
    assert result["quality"]["accepted"] is True
    assert np.allclose(
        result["tool_tip_offset_tool_mm"], expected_offset, atol=1e-4)
    assert result["quality"]["fit_rms_mm"] < 1e-5
    assert result["quality"]["check_max_mm"] < 1e-4
    assert abs(result["quality"]["ruler_error_mm"]) < 1e-8


def main():
    test_dummy_fk_matches_firmware_reference_pose()
    test_rigid_transform_recovers_planar_correspondence()
    test_eye_to_hand_composition_and_independent_checks()
    test_pivot_calibration_recovers_tool_tip_offset()
    test_ruler_pair_validates_effective_168mm_tool_offset()
    test_board_and_ruler_refinement_preserves_independent_checks()
    print("PASS: Dummy FK、刚体配准和 Eye-to-Hand 组合离线测试")


if __name__ == "__main__":
    main()
