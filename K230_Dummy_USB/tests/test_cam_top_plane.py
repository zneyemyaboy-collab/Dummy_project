"""俯视平面标定的离线回归，不访问串口或历史拍摄目录。"""

import json
from pathlib import Path

import cv2
import numpy as np
import pytest

from tools.calibration.board_model import load_board_manifest, make_board, make_dictionary
from tools.calibration.cam_top_plane import detect, drift_px, pixel_to_board, solve_plane


ROOT = Path(__file__).resolve().parents[1]
CONFIG = load_board_manifest(ROOT / "calibration_data/board/apriltag_36h11_5x6_a4.json")["board"]
BOARD = make_board(CONFIG)
H = np.array([[1.7, 0.15, 145.], [-0.05, 1.8, 58.], [0.0003, 0.0008, 1.]])


def _pixel(mm):
    return cv2.perspectiveTransform(np.asarray(mm, float).reshape(1, -1, 2), H)[0]


def _frame(offset=(0, 0)):
    return {int(i): _pixel(c[:, :2]) + offset
            for i, c in zip(BOARD.getIds().ravel(), BOARD.getObjPoints())}


def test_detect_pixel_center_and_reject_ambiguous_ids():
    image = np.full((480, 640), 255, np.uint8)
    for x, i in [(20, 2), (200, 0), (320, 2), (470, 31)]:
        image[100:180, x:x + 80] = cv2.aruco.generateImageMarker(make_dictionary(), i, 80)
    actual = detect(cv2.imencode(".jpg", image)[1].tobytes(), CONFIG)
    assert set(actual) == {0}
    corners = np.array([[200, 100], [280, 100], [280, 180], [200, 180]]) - 0.5
    np.testing.assert_allclose(actual[0], corners, atol=0.1)
    assert detect(cv2.imencode(".jpg", image * 0)[1].tobytes(), CONFIG) == {}
    for data in (b"", b"bad", cv2.imencode(".jpg", image[:240, :400])[1].tobytes()):
        with pytest.raises(ValueError, match="640×480"):
            detect(data, CONFIG)


def test_robust_medians_roundtrip_and_drift():
    fit = [_frame() for _ in range(8)]
    fit[0][7] += 25  # 单帧的孤立误检不可拉偏结果
    for frame in fit:
        del frame[0]  # 板角未观测，禁止向该角外推
    result = solve_plane(fit, [_frame() for _ in range(4)], CONFIG)
    result = json.loads(json.dumps(result, allow_nan=False))
    assert result["marker_count"] == 29
    q = result["quality"]
    assert q["accepted"] and max(q["max_mm"], q["loo_rms_mm"]) < 1e-4
    a, b = np.asarray(result["H_board_mm_from_pixel"]), np.asarray(result["H_pixel_from_board_mm"])
    np.testing.assert_allclose(a @ b, np.eye(3), atol=1e-9)
    uv = _pixel([91, 110])[0]
    np.testing.assert_allclose(pixel_to_board(uv, result, CONFIG), [91, 110], atol=1e-4)
    for pt in ([0, 0], [-1, 42], [np.nan, 2], _pixel([1, 1])[0], _pixel([183, 110])[0]):
        assert pixel_to_board(pt, result, CONFIG) is None
    assert drift_px(_frame((3, -4)), result, CONFIG) == pytest.approx(5, abs=1e-4)
    assert drift_px({i: fit[0][i] for i in (1, 2, 3)}, result, CONFIG) is None


@pytest.mark.parametrize("n, m", [(7, 4), (8, 3)])
def test_frame_minima(n, m):
    with pytest.raises(ValueError, match="8 帧"):
        solve_plane([_frame()] * n, [_frame()] * m, CONFIG)


def test_insufficient_spatial_coverage_and_invalid_data():
    fit = [_frame()] * 8
    for bad in ({}, {k: v for k, v in _frame().items() if k < 15},
                {k: v * 0.1 for k, v in _frame().items()}, _frame((0, 120)), _frame((0, np.nan))):
        with pytest.raises(ValueError):
            solve_plane(fit, [_frame()] * 3 + [bad], CONFIG)


def test_independent_verification_and_single_frame_motion():
    verify = [_frame()] * 3 + [_frame((5, 0))]
    result = solve_plane([_frame()] * 8, verify, CONFIG)
    q = result["quality"]
    assert not q["accepted"] and "漂移" in q["reason"]
    assert q["max_drift_px"] == pytest.approx(5, abs=1e-4)
    assert q["rms_mm"] > 1 and q["loo_rms_mm"] < 1e-4
    assert pixel_to_board([250, 250], result, CONFIG) is None
    fit = [_frame()] * 7 + [_frame((0, 3))]
    assert not solve_plane(fit, [_frame()] * 4, CONFIG)["quality"]["accepted"]


def test_motion_around_median_position_is_not_hidden_by_averaging():
    fit = [_frame((-1, 0))] * 4 + [_frame((1, 0))] * 4
    q = solve_plane(fit, [_frame()] * 4, CONFIG)["quality"]
    assert not q["accepted"] and q["max_drift_px"] < 1.5
    assert q["translation_span_px"] == pytest.approx(2)


def test_whole_marker_leave_one_out_rejects_local_warp():
    frame = _frame()
    frame[0] += [7, 0]
    result = solve_plane([frame] * 8, [_frame()] * 4, CONFIG)
    q = result["quality"]
    assert not q["accepted"] and "留一" in q["reason"]
    assert q["loo_max_mm"] > 3 and q["max_mm"] < 1.5
