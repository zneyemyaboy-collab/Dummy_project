"""独立合成 640×480 俯视图，不连接开发板。"""

import json
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.calibration.board_model import load_board_manifest, make_board  # noqa: E402
from tools.calibration.cam_top_intrinsics import solve_intrinsics, solve_pose  # noqa: E402


CONFIG = load_board_manifest(ROOT / "calibration_data/board/apriltag_36h11_5x6_a4.json")["board"]
BOARD = make_board(CONFIG)
K = np.array([[682., 0., 318.], [0., 732., 244.], [0., 0., 1.]])
DIST = np.array([-0.17, 0.08, 0., 0., 0.])


def _view(index, *, flat=False, noise=0.08):
    tilt = 0.0 if flat else 0.4
    rvec = np.array([tilt*np.sin(index*0.9), tilt*np.cos(index*1.3), 0.18*np.sin(index)])
    rotation = cv2.Rodrigues(rvec)[0]
    center = np.array([95*np.sin(index*1.4), 45*np.cos(index*1.6), 565 + (index % 4)*34])
    tvec = center - rotation @ np.array([91., 110., 0.])
    corners, _ = cv2.projectPoints(np.concatenate(BOARD.getObjPoints()), rvec, tvec, K, DIST)
    xy = corners.reshape(-1, 4, 2) + np.random.default_rng(index).normal(0, noise, (30, 4, 2))
    obs = {i: p for i, p in enumerate(xy)
           if (p >= 0).all() and (p < [640, 480]).all() and (i + index) % 7}
    return obs, rotation, tvec


def test_recovers_intrinsics_and_independent_static_pose():
    views = [_view(i)[0] for i in range(16)]
    result = solve_intrinsics(views + [views[0]], CONFIG)
    assert result["quality"]["accepted"], result["quality"]
    assert result["valid_frames"] == 16
    assert result["rms_px"] < 0.15
    np.testing.assert_allclose(result["camera_matrix"], K, atol=2)
    np.testing.assert_allclose(result["dist_coeffs"], DIST, atol=0.025)
    obs, rot, xyz = _view(20)
    pose = solve_pose(obs, CONFIG, json.loads(json.dumps(result, allow_nan=False)))
    assert pose["quality"]["accepted"] and pose["rms_px"] < 0.2
    T = np.array(json.loads(json.dumps(pose, allow_nan=False))["T_camera_board"])
    np.testing.assert_allclose(T[:3, 3], xyz, atol=1.5)
    np.testing.assert_allclose(T[:3, :3], rot, atol=0.005)
    obs[1] = obs[2].copy()
    assert not solve_pose(obs, CONFIG, result)["quality"]["accepted"]


def test_stationary_board_with_changing_occlusions_is_not_multiview():
    obs = _view(0)[0]
    varied = [{k: v for k, v in obs.items() if k != i} for i in range(15)]
    with pytest.raises(ValueError, match="重复"):
        solve_intrinsics(varied, CONFIG)


def test_planar_motion_without_tilting_is_rejected():
    views = [_view(i, flat=True)[0] for i in range(16)]
    result = solve_intrinsics(views, CONFIG)
    assert not result["quality"]["accepted"]
    assert result["quality"]["reason"]


def test_excessive_noise_and_wrong_camera_are_rejected():
    views = [_view(i, noise=1.6)[0] for i in range(15)]
    result = solve_intrinsics(views, CONFIG)
    assert not result["quality"]["accepted"]
    with pytest.raises(ValueError, match="质量检查"):
        solve_pose(views[0], CONFIG, result)
    result["quality"]["accepted"] = True
    result["image"]["width"] = 400
    with pytest.raises(ValueError, match="640×480"):
        solve_pose(views[0], CONFIG, result)


def test_too_few_tags_or_nonfinite_coordinates():
    with pytest.raises(ValueError, match="8 枚"):
        solve_intrinsics([{}], CONFIG)
    obs = _view(0)[0]
    obs[1][0, 0] = np.nan
    with pytest.raises(ValueError, match="角点无效"):
        solve_intrinsics([obs], CONFIG)
