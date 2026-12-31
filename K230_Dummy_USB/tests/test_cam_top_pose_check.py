"""俯视相机到板的静止多帧核验，全部输入均为合成投影。"""

import json
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.calibration.board_model import load_board_manifest, make_board  # noqa: E402
from tools.calibration.cam_top_pose_check import solve_checked_pose  # noqa: E402


CONFIG = load_board_manifest(ROOT / "calibration_data/board/apriltag_36h11_5x6_a4.json")["board"]
INTRINSICS = {
    "camera": "cam_top", "model": "opencv_pinhole_k1_k2", "quality": {"accepted": True},
    "image": {"width": 640, "height": 480, "channel": 0, "rotate_180": False},
    "camera_matrix": [[670., 0., 315.], [0., 703., 237.], [0., 0., 1.]],
    "dist_coeffs": [-0.1, 0.04, 0., 0., 0.],
}
R = np.array([0.34, -0.15, 0.12])
T = np.array([-78., -105., 565.])


def _batch():
    board = make_board(CONFIG)
    px, _ = cv2.projectPoints(np.concatenate(board.getObjPoints()), R, T,
                              np.array(INTRINSICS["camera_matrix"]), np.array(INTRINSICS["dist_coeffs"]))
    rng = np.random.default_rng(177)
    samples = [{i: xy + rng.normal(0, 0.08, (4, 2))
                for i, xy in enumerate(px.reshape(-1, 4, 2)) if (j+i) % 11}
               for j in range(12)]
    return samples[:8], samples[8:]


def test_pose_recovers_known_transform_and_independent_error():
    fit, verify = _batch()
    result = solve_checked_pose(fit, verify, CONFIG, INTRINSICS)
    json.dumps(result, allow_nan=False)
    q = result["quality"]
    assert q["accepted"] and 0.06 < q["verify_rms_px"] < 0.16
    assert result["rms_px"] < q["verify_rms_px"]
    assert q["max_frame_translation_delta_mm"] < 0.5
    assert q["max_frame_rotation_delta_deg"] < 0.1
    matrix = np.array(result["T_camera_board"])
    np.testing.assert_allclose(matrix[:3, 3], T, atol=0.1)
    np.testing.assert_allclose(matrix[:3, :3], cv2.Rodrigues(R)[0], atol=0.001)
    np.testing.assert_allclose(matrix @ result["T_board_camera"], np.eye(4), atol=1e-10)


def test_shifted_holdout_cannot_bias_fit_or_pass_by_refitting():
    fit, verify = _batch()
    baseline = solve_checked_pose(fit, verify, CONFIG, INTRINSICS)
    shifted = [{i: xy + [6, 0] for i, xy in obs.items()} for obs in verify]
    candidate = solve_checked_pose(fit, shifted, CONFIG, INTRINSICS)
    assert candidate["T_camera_board"] == baseline["T_camera_board"]
    assert not candidate["quality"]["accepted"]
    assert candidate["quality"]["verify_rms_px"] > 5.9


def test_one_bad_fit_frame_triggers_stability_check():
    fit, verify = _batch()
    fit[1] = {i: xy + [0, 5] for i, xy in fit[1].items()}
    q = solve_checked_pose(fit, verify, CONFIG, INTRINSICS)["quality"]
    assert q["verify_rms_px"] < 0.2 and q["max_frame_translation_delta_mm"] > 2
    assert not q["accepted"]


def test_missing_data_mirror_and_wrong_camera_are_rejected():
    fit, verify = _batch()
    for bad in (None, {}, {**INTRINSICS, "camera": "cam_wrist"},
                {**INTRINSICS, "model": "fisheye"}):
        with pytest.raises(ValueError, match="内参"):
            solve_checked_pose(fit, verify, CONFIG, bad)
    with pytest.raises(ValueError, match="验证"):
        solve_checked_pose(fit, [], CONFIG, INTRINSICS)
    with pytest.raises(ValueError, match="标签"):
        solve_checked_pose(fit, [{}, *verify], CONFIG, INTRINSICS)
    mirrored = [{i: xy * [-1, 1] + [639, 0] for i, xy in obs.items()} for obs in verify]
    with pytest.raises(ValueError, match="镜像"):
        solve_checked_pose(fit, mirrored, CONFIG, INTRINSICS)
