#!/usr/bin/env python3
"""Eye-in-Hand 变换方向、独立检查和姿态多样性离线测试。"""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.calibration.solve_eye_in_hand import (  # noqa: E402
    solve_from_transforms,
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


def _synthetic_samples():
    expected_tcp_camera = _transform(
        _rotation_xyz(math.radians(4), math.radians(-7), math.radians(13)),
        [31.0, -12.0, 78.0],
    )
    t_base_board = _transform(
        _rotation_xyz(math.radians(1), math.radians(-2), math.radians(-18)),
        [288.0, 124.0, -45.0],
    )
    poses = [
        (0, 0, 0, (200, 0, 210)),
        (12, -7, 8, (245, 25, 185)),
        (-9, 14, -11, (178, -42, 232)),
        (17, 11, -6, (232, 53, 251)),
        (-14, -12, 16, (269, -23, 211)),
        (6, 18, 14, (211, 62, 191)),
        (-18, 6, 7, (189, 31, 261)),
        (14, -17, -15, (258, -51, 241)),
        (8, 10, -17, (224, -63, 226)),
        (-11, -15, 12, (276, 44, 198)),
    ]
    samples = []
    for index, (rz, ry, rx, translation) in enumerate(poses):
        t_base_tcp = _transform(
            _rotation_xyz(
                math.radians(rx), math.radians(ry), math.radians(rz)),
            translation,
        )
        t_camera_board = (
            np.linalg.inv(expected_tcp_camera) @
            np.linalg.inv(t_base_tcp) @
            t_base_board
        )
        samples.append({
            "name": "pose-%02d" % (index + 1),
            "role": "fit" if index < 8 else "check",
            "T_base_tcp": t_base_tcp,
            "T_camera_board": t_camera_board,
        })
    return samples, t_base_board, expected_tcp_camera


def test_eye_in_hand_recovers_mount_camera_and_checks_unused_poses():
    samples, t_base_board, expected = _synthetic_samples()
    result = solve_from_transforms(samples, t_base_board)
    assert result["quality"]["accepted"] is True
    assert result["quality"]["fit_samples"] == 8
    assert result["quality"]["check_samples"] == 2
    assert result["quality"]["check_translation_max_mm"] < 1e-8
    assert result["quality"]["check_rotation_max_deg"] < 1e-6
    assert np.allclose(result["T_mount_camera"], expected, atol=1e-9)
    assert np.allclose(
        np.asarray(result["T_mount_camera"]) @
        np.asarray(result["T_camera_mount"]),
        np.eye(4), atol=1e-9)


def test_eye_in_hand_rejects_insufficient_pose_diversity():
    samples, t_base_board, _ = _synthetic_samples()
    for index, sample in enumerate(samples):
        sample["T_base_tcp"] = _transform(
            np.eye(3), [200.0 + index * 5.0, 0.0, 210.0])
    try:
        solve_from_transforms(samples, t_base_board)
    except ValueError as error:
        assert "旋转跨度不足" in str(error)
    else:
        raise AssertionError("旋转跨度不足的样本未被拒绝")


def main():
    test_eye_in_hand_recovers_mount_camera_and_checks_unused_poses()
    test_eye_in_hand_rejects_insufficient_pose_diversity()
    print("PASS: Eye-in-Hand 安装坐标系外参、独立检查与姿态多样性测试")


if __name__ == "__main__":
    main()
