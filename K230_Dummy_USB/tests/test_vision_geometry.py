#!/usr/bin/env python3
"""Eye-in-Hand 运行时像素坐标链的离线闭环测试。"""

from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))
sys.path.insert(0, str(ROOT))

from dummy_kinematics import forward_kinematics  # noqa: E402
from vision_geometry import (  # noqa: E402
    CAMERA_MATRIX,
    COMMAND_XY_MATRIX,
    COMMAND_Z_COEFF,
    DIST_COEFFS,
    T_BASE_BOARD,
    T_WRIST_CAMERA,
    J5_PIVOT_DEG,
    J5_SCALE_DEG,
    J5_ROTATION_SLOPE_DEG,
    J5_TRANSLATION_SLOPE_MM,
    _j5_camera_delta,
    VisionGeometry,
    board_command_point,
)
from vision_bridge import VisionBridge  # noqa: E402
from tools.calibration.preview_pointer_target import (  # noqa: E402
    preview_pointer_hover,
)


JOINTS = (-14.20397, 30.31912, 57.08011,
          18.28041, 62.00521, -125.1773)


def _json(name):
    return json.loads(
        (ROOT / "calibration_data" / "results" / name).read_text(
            encoding="utf-8"))


def test_embedded_constants_match_accepted_artifacts():
    intrinsics = _json("camera_intrinsics.json")
    vision = _json("vision_calibration_active.json")
    correction = _json("board_command_physical_correction.json")
    assert intrinsics["quality"]["accepted"] is True
    assert vision["status"] == "accepted_for_read_only_projection"
    assert vision["quality"]["candidate_gates_passed"] is True
    assert correction["quality"]["accepted"] is True
    assert np.allclose(CAMERA_MATRIX, intrinsics["camera_matrix"])
    assert np.allclose(DIST_COEFFS, intrinsics["dist_coeffs"])
    assert np.allclose(T_WRIST_CAMERA, vision["T_wrist_camera_at_j5_60"])
    assert np.allclose(T_BASE_BOARD, vision["T_base_board"])
    assert J5_PIVOT_DEG == vision["j5_pivot_deg"]
    assert J5_SCALE_DEG == vision["j5_scale_deg"]
    assert np.allclose(J5_ROTATION_SLOPE_DEG,
                       vision["delta_rotation_slope_rotvec_deg"])
    assert np.allclose(J5_TRANSLATION_SLOPE_MM,
                       vision["delta_translation_slope_mm"])
    transform = correction["transform"]
    assert np.allclose(
        COMMAND_XY_MATRIX,
        transform["command_xy_matrix_for_row_vector_xy1"])
    assert np.allclose(
        COMMAND_Z_COEFF,
        transform["command_z_offset_coeff_for_row_vector_xy1"])


def _distorted_pixel(point_camera):
    x = point_camera[0] / point_camera[2]
    y = point_camera[1] / point_camera[2]
    radius2 = x * x + y * y
    scale = 1.0 + DIST_COEFFS[0] * radius2 + DIST_COEFFS[1] * radius2 ** 2
    u = CAMERA_MATRIX[0][0] * x * scale + CAMERA_MATRIX[0][2]
    v = CAMERA_MATRIX[1][1] * y * scale + CAMERA_MATRIX[1][2]
    return (u, v)


def test_project_and_back_project_closes_on_board_plane():
    geometry = VisionGeometry()
    fk = forward_kinematics(JOINTS)
    t_base_wrist = np.asarray(
        fk["T_base_wrist_before_j6"], dtype=float)
    t_base_camera = (t_base_wrist @ np.asarray(T_WRIST_CAMERA, dtype=float) @
                     np.asarray(_j5_camera_delta(JOINTS[4]), dtype=float))
    expected_board = np.asarray([91.0, 110.0, 0.0, 1.0])
    point_base = np.asarray(T_BASE_BOARD, dtype=float) @ expected_board
    point_camera = np.linalg.inv(t_base_camera) @ point_base
    assert point_camera[2] > 0.0
    pixel = _distorted_pixel(point_camera)
    assert 0.0 <= pixel[0] < 400.0
    assert 0.0 <= pixel[1] < 240.0
    result = geometry.locate_pixel(pixel, JOINTS)
    assert np.allclose(
        result["board_surface_mm"], expected_board[:3], atol=1e-7)
    assert np.allclose(result["base_mm"], point_base[:3], atol=1e-7)
    assert result["inside_board"] is True
    assert result["inside_validated_region"] is True
    assert result["reference_command_board_mm"] is None
    assert result["actuation_enabled"] is False


def test_camera_pose_is_independent_of_j6():
    first = forward_kinematics(JOINTS)["T_base_wrist_before_j6"]
    changed = list(JOINTS)
    changed[5] += 83.0
    second = forward_kinematics(changed)["T_base_wrist_before_j6"]
    assert np.allclose(first, second, atol=1e-12)


def test_physical_correction_rejects_unvalidated_region():
    command = board_command_point((91.0, 110.0, -30.0))
    assert len(command) == 3
    try:
        board_command_point((10.0, 10.0, -30.0))
    except ValueError as error:
        assert "验证" in str(error)
    else:
        raise AssertionError("验证区域外的点未被拒绝")


class _Logger:
    def __init__(self):
        self.lines = []

    def info(self, module, message):
        self.lines.append(("INFO", module, message))

    def warn(self, module, message):
        self.lines.append(("WARN", module, message))


class _Controller:
    state = "READY"


class _Geometry:
    def locate_pixel(self, pixel, joints):
        assert tuple(joints) == JOINTS
        return {
            "pixel": list(pixel),
            "board_surface_mm": [91.0, 110.0, 0.0],
            "inside_validated_region": True,
            "actuation_enabled": False,
        }


def test_bridge_attaches_read_only_geometry_and_copies_status():
    logger = _Logger()
    bridge = VisionBridge(
        _Controller(), logger,
        geometry=_Geometry(), joint_provider=lambda: JOINTS,
        geometry_interval_ms=100,
    )
    target = bridge.update([{
        "track_id": 7,
        "color": "RED",
        "cx": 200,
        "cy": 120,
        "area": 900,
        "confidence": 0.9,
    }])
    assert target["geometry"]["board_surface_mm"] == [91.0, 110.0, 0.0]
    status = bridge.status()
    status["target"]["geometry"]["board_surface_mm"][0] = 999.0
    assert bridge.status()["target"]["geometry"]["board_surface_mm"][0] == 91.0
    assert bridge.status()["actuation_enabled"] is False
    assert any("只读坐标" in message for _, _, message in logger.lines)


def test_pointer_target_preview_is_non_executable_and_uses_validated_chain():
    # 数学链测试使用显式的合成工具，不把现场已取下的指针重新视为有效。
    with tempfile.TemporaryDirectory() as directory:
        tool = Path(directory) / "synthetic_pointer.json"
        tool.write_text(json.dumps({
            "status": "accepted",
            "quality": {"accepted": True},
            "tool_tip_offset_tool_mm": [0.0, 0.0, 100.0],
        }), encoding="utf-8")
        preview = preview_pointer_hover(
            (91.0, 129.0), JOINTS,
            board_path=ROOT / "calibration_data/results/board_in_base.json",
            tool_path=tool,
            correction_path=ROOT / "calibration_data/results/board_command_physical_correction.json")
    assert preview["mode"] == "preview_only"
    assert preview["tool"] == "calibrated_pointer_tip"
    assert preview["execution_allowed"] is False
    assert np.allclose(
        preview["corrected_command_board_mm"],
        [92.20024373, 120.54551969, -34.69956014], atol=1e-8)
    assert len(preview["preview_move_l_xyzabc"]) == 6
    assert preview["tcp_travel_mm"] >= 0.0


def main():
    test_embedded_constants_match_accepted_artifacts()
    test_project_and_back_project_closes_on_board_plane()
    test_camera_pose_is_independent_of_j6()
    test_physical_correction_rejects_unvalidated_region()
    test_bridge_attaches_read_only_geometry_and_copies_status()
    test_pointer_target_preview_is_non_executable_and_uses_validated_chain()
    print("PASS: Eye-in-Hand 运行时像素到板面坐标闭环测试")


if __name__ == "__main__":
    main()
