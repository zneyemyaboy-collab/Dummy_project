#!/usr/bin/env python3
"""标定板、内参求解和 K230 无动作采集器的离线测试。"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
from unittest.mock import patch
import xml.etree.ElementTree as ET

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "canmv"))

from tools.calibration.board_model import make_board  # noqa: E402
from tools.calibration.calibrate_intrinsics import (  # noqa: E402
    CALIBRATION_FLAGS,
    calibrate_observations,
)
from tools.calibration.capture_client import (  # noqa: E402
    _checked_remote_path,
    _marker_value,
    analyze_image,
)
from tools.calibration.generate_board import generate  # noqa: E402
import calibration_capture  # noqa: E402
from tools.calibration import capture_client  # noqa: E402


BOARD_CONFIG = {
    "dictionary": "DICT_APRILTAG_36h11",
    "columns": 5,
    "rows": 6,
    "first_id": 0,
    "marker_length_mm": 30.0,
    "marker_separation_mm": 8.0,
}


def test_generated_board_is_detectable_and_dimensioned():
    with tempfile.TemporaryDirectory() as directory:
        result = generate(directory, "board", dpi=150)
        manifest = json.loads(result["manifest"].read_text(encoding="utf-8"))
        assert manifest["board"]["board_width_mm"] == 182.0
        assert manifest["board"]["board_height_mm"] == 220.0
        assert "width=\"210.000mm\"" in result["svg"].read_text(encoding="utf-8")
        ET.parse(result["svg"])
        image = cv2.imread(str(result["png"]), cv2.IMREAD_GRAYSCALE)
        assert image.shape == (round(297 / 25.4 * 150),
                               round(210 / 25.4 * 150))
        detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(
                cv2.aruco.DICT_APRILTAG_36h11))
        _, ids, _ = detector.detectMarkers(image)
        assert ids is not None
        assert sorted(ids.reshape(-1).tolist()) == list(range(30))


def _synthetic_observations():
    board = make_board(BOARD_CONFIG)
    marker_ids = np.asarray(board.getIds(), dtype=np.int32).reshape(-1)
    marker_points = np.asarray(board.getObjPoints(), dtype=np.float32)
    camera_matrix = np.array([
        [330.0, 0.0, 201.0],
        [0.0, 326.0, 118.0],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)
    distortion = np.zeros((5, 1), dtype=np.float64)
    observations = []
    for index in range(16):
        rvec = np.array([
            0.08 * math.sin(index * 0.7),
            0.13 * math.cos(index * 0.45),
            0.04 * math.sin(index * 0.31),
        ], dtype=np.float64)
        tvec = np.array([
            -90.0 + (index % 4) * 28.0,
            -90.0 + (index % 5) * 18.0,
            560.0 + index * 9.0,
        ], dtype=np.float64)
        corners = []
        for object_points in marker_points:
            projected, _ = cv2.projectPoints(
                object_points, rvec, tvec, camera_matrix, distortion)
            corners.append(projected.astype(np.float32).reshape(1, 4, 2))
        observations.append({
            "file": "synthetic-%02d.png" % index,
            "corners": corners,
            "ids": marker_ids.reshape(-1, 1),
        })
    return board, observations, camera_matrix


def test_intrinsic_solver_recovers_synthetic_camera():
    board, observations, expected = _synthetic_observations()
    result = calibrate_observations(observations, (400, 240), board)
    actual = np.asarray(result["camera_matrix"])
    assert result["rms_px"] < 0.05
    assert abs(actual[0, 0] - expected[0, 0]) < 2.0
    assert abs(actual[1, 1] - expected[1, 1]) < 2.0
    assert abs(actual[0, 2] - expected[0, 2]) < 2.0
    assert abs(actual[1, 2] - expected[1, 2]) < 2.0
    assert CALIBRATION_FLAGS & cv2.CALIB_FIX_K3
    assert CALIBRATION_FLAGS & cv2.CALIB_ZERO_TANGENT_DIST
    distortion = np.asarray(result["dist_coeffs"])
    assert abs(distortion[2]) < 1e-12
    assert abs(distortion[3]) < 1e-12
    assert abs(distortion[4]) < 1e-12


class _FakeImage:
    def save(self, path, quality=95):
        Path(path).write_bytes(b"fake-jpeg")


class _FakeDetector:
    def __init__(self):
        self.warmup_frames = None
        self.closed = False

    def warmup(self, frames):
        self.warmup_frames = frames

    def snapshot(self):
        return _FakeImage()

    def deinit(self):
        self.closed = True


def test_canmv_capture_is_explicit_and_robot_free():
    source = (ROOT / "canmv" / "calibration_capture.py").read_text(
        encoding="utf-8")
    for forbidden in (
            "dummy_controller", "dummy_robot", "move_j(", "move_l(",
            "arm_motion", "import gripper", "from gripper"):
        assert forbidden not in source

    config = SimpleNamespace(
        PROC_W=400, PROC_H=240, ROTATE_180=True,
        AUTO_EXPOSURE=True, WARMUP_FRAMES=30, LCD_ENABLED=True)
    with tempfile.TemporaryDirectory() as directory:
        session = calibration_capture.CalibrationCaptureSession(
            capture_dir=directory,
            detector_factory=_FakeDetector,
            config_module=config,
        )
        assert session.state == calibration_capture.STOPPED
        assert session.start(warmup_frames=2)
        assert config.LCD_ENABLED is True
        image_path = Path(session.capture("pose-a"))
        assert image_path.read_bytes() == b"fake-jpeg"
        metadata = json.loads(image_path.with_suffix(".json").read_text())
        assert metadata["width"] == 400
        assert metadata["height"] == 240
        assert metadata["rotate_180"] is True
        assert session.status()["robot_actuation_enabled"] is False
        detector = session.detector
        assert session.stop()
        assert detector.closed


def test_canmv_capture_label_validation_uses_micropython_subset():
    assert calibration_capture._safe_label("intrinsics-01") == "intrinsics-01"
    for invalid in ("带中文", "bad label", "../escape", "bad.jpg"):
        try:
            calibration_capture._safe_label(invalid)
        except ValueError:
            pass
        else:
            raise AssertionError("非法采集标签未被拒绝: " + invalid)


def test_capture_client_parses_only_marker_lines_and_checks_paths():
    response = (
        b"print('__CAL_PATH__','echo-only')\r\n"
        b"__CAL_PATH__ '/sdcard/calibration_frames/intrinsics_0001.jpg'\r\n"
        b">>> "
    )
    assert _marker_value(response, "__CAL_PATH__") == (
        "'/sdcard/calibration_frames/intrinsics_0001.jpg'")
    assert _checked_remote_path(
        "/sdcard/calibration_frames/intrinsics_0001.jpg")
    for unsafe in (
            "/sdcard/main.py", "../main.py",
            "/sdcard/calibration_frames/../../main.py"):
        try:
            _checked_remote_path(unsafe)
        except ValueError:
            pass
        else:
            raise AssertionError("不安全远端路径未被拒绝: " + unsafe)


def test_capture_client_analyzes_a_detectable_board_image():
    with tempfile.TemporaryDirectory() as directory:
        result = generate(directory, "board", dpi=150)
        analysis = analyze_image(result["png"])
        assert analysis["tag_count"] == 30
        assert analysis["blur_score"] > 20.0
        assert analysis["coverage"] > 0.08
        assert analysis["usable"] is True


def test_capture_safety_refuses_offline_or_open_authorization():
    safe = {"offline_enabled": False, "offline_running": False,
            "authorization": {"motion_armed": False, "maintenance_armed": False}}
    states = [safe, dict(safe, authorization=None)]
    blocked = [dict(safe, offline_enabled=True), dict(safe, offline_running=True),
               dict(safe, authorization={"motion_armed": True, "maintenance_armed": False}),
               dict(safe, authorization={"motion_armed": False, "maintenance_armed": True}),
               dict(safe, authorization={}), {}, dict(safe, offline_enabled=None)]
    for state in states + blocked:
        reply = ("__CAL_SAFETY__ " + repr(state) + "\r\n>>> ").encode("ascii")
        with patch.object(capture_client, "command", return_value=reply):
            if state in states:
                assert capture_client.check_capture_safety(object()) == state
            else:
                try:
                    capture_client.check_capture_safety(object())
                except RuntimeError:
                    pass
                else:
                    raise AssertionError("不安全采集未被拒绝：%r" % state)


def test_capture_session_keeps_control_lines_neutral_and_never_resets():
    class Port:
        dtr = True
        rts = True

        def __init__(self):
            self.writes = []
            self.open_lines = None

        def __enter__(self):
            self.open_lines = (self.dtr, self.rts)
            return self

        def __exit__(self, *_):
            pass

        def write(self, data):
            self.writes.append(data)

        def flush(self):
            pass

    args = capture_client.build_parser().parse_args(["--count", "1", "--no-deploy"])
    for fail in (False, True):
        port = Port()
        outcome = {"usable": True, "tag_count": 30, "blur_score": 100., "coverage": .5}
        with patch.object(capture_client, "find_k230_port", return_value="COM11"), \
             patch.object(capture_client.serial, "Serial", return_value=port) as factory, \
             patch.object(capture_client, "enter_friendly_repl"), \
             patch.object(capture_client, "check_capture_safety"), \
             patch.object(capture_client, "start_capture"), \
             patch.object(capture_client, "request_capture", return_value="/sdcard/calibration_frames/t_0001.jpg",
                          side_effect=RuntimeError("capture failed") if fail else None), \
             patch.object(capture_client, "download_capture", return_value=(Path("t.jpg"), Path("t.json"))), \
             patch.object(capture_client, "analyze_image", return_value=outcome), \
             patch.object(capture_client, "stop_capture") as stop:
            try:
                assert capture_client.run_session(args) == 0
                assert not fail
            except RuntimeError:
                assert fail
            assert factory.call_args.kwargs["port"] is None
            assert port.open_lines == (False, False)
            assert b"\x04" not in port.writes
            stop.assert_called_once_with(port)


def test_blocked_capture_does_not_deploy_or_start_camera():
    args = capture_client.build_parser().parse_args(["--count", "1"])
    with patch.object(capture_client, "find_k230_port", return_value="COM11"), \
         patch.object(capture_client.serial, "Serial"), \
         patch.object(capture_client, "enter_friendly_repl"), \
         patch.object(capture_client, "check_capture_safety", side_effect=RuntimeError("offline enabled")), \
         patch.object(capture_client, "deploy_capture_module") as deploy, \
         patch.object(capture_client, "start_capture") as start:
        try:
            capture_client.run_session(args)
        except RuntimeError:
            pass
        else:
            raise AssertionError("存在脱机启动标志时仍继续采集")
        deploy.assert_not_called()
        start.assert_not_called()


def main():
    test_generated_board_is_detectable_and_dimensioned()
    test_intrinsic_solver_recovers_synthetic_camera()
    test_canmv_capture_is_explicit_and_robot_free()
    test_canmv_capture_label_validation_uses_micropython_subset()
    test_capture_client_parses_only_marker_lines_and_checks_paths()
    test_capture_client_analyzes_a_detectable_board_image()
    test_capture_safety_refuses_offline_or_open_authorization()
    test_capture_session_keeps_control_lines_neutral_and_never_resets()
    test_blocked_capture_does_not_deploy_or_start_camera()
    print("PASS: 标定板、内参求解和 K230 无动作采集器离线测试")


if __name__ == "__main__":
    main()

