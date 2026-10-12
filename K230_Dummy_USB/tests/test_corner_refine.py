"""黑框边线拟合亚像素角点：合成真值、失败路径与实拍同帧回归。"""

import math
from pathlib import Path
import py_compile
import sys

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))
sys.path.insert(0, str(ROOT / "tools"))

from marker_pose import (  # noqa: E402
    _edge_crossing, build_T_marker_cube, estimate_marker_pose, marker_points,
    matmul4, project_points, refine_corners_by_edges,
)
import eval_corner_refine as bench  # noqa: E402


def _reader(gray):
    return lambda x, y: int(gray[y, x])


def _mean_dist(first, second):
    return float(np.mean([math.dist(a, b) for a, b in zip(first, second)]))


def test_innermost_edge_wins_over_brighter_background():
    # 黑框(20) → 白边(100) → 更亮的方块侧面(160)：外侧台阶更强，
    # 但真实边缘是靠内的第一个暗→亮跳变（位于 profile 下标 4.5 处）。
    profile = [20, 20, 20, 20, 20, 100, 100, 100, 100, 100, 160, 160, 160, 160, 160]
    offset = _edge_crossing(profile, 0.5, 3.5, 8.0)
    assert offset == -3.5 + 4.5 * 0.5


def test_flat_patch_returns_none_instead_of_guessing():
    gray = np.full((240, 400), 90, dtype=np.uint8)
    corners = ((190, 130), (215, 130), (215, 105), (190, 105))
    assert refine_corners_by_edges(corners, _reader(gray)) is None


def test_synthetic_refinement_beats_integer_and_never_flips_branch():
    rng = np.random.default_rng(1234)
    integer_errors, edge_errors = [], []
    accepted = 0
    trials = 30
    for _ in range(trials):
        T_true, _tilt, _z = bench.random_pose(rng)
        # 背景可比白边更亮，覆盖实拍中黄色方块/标定板的情况。
        levels = (rng.uniform(15, 40), rng.uniform(85, 130),
                  rng.uniform(25, 150))
        gray = bench.render(T_true, levels, rng.uniform(0.4, 0.9),
                            rng.uniform(1.0, 3.0), rng)
        truth = project_points(T_true, marker_points(20.0))
        integer = [(int(round(u + rng.normal(0, 0.5))),
                    int(round(v + rng.normal(0, 0.5)))) for u, v in truth]
        edge = refine_corners_by_edges(integer, _reader(gray))
        integer_errors.append(_mean_dist(integer, truth))
        if edge is None:
            continue  # 板端会拒绝该帧，不会退回整数角点。
        edge_errors.append(_mean_dist(edge, truth))
        pose = estimate_marker_pose(list(edge), 20.0, max_iterations=10)
        if pose["ambiguity_ratio"] >= 1.5 and pose["reproj_err_px"] < 2.0:
            accepted += 1
            assert bench.rotation_error_deg(pose["T_camera_marker"], T_true) < 5.0
    assert len(edge_errors) >= trials - 2
    assert np.mean(edge_errors) < 0.2
    assert np.mean(edge_errors) < 0.4 * np.mean(integer_errors)
    assert accepted >= 0.85 * trials


def test_shift_limit_rejects_corners_far_from_border():
    rng = np.random.default_rng(5)
    T_true, _tilt, _z = bench.random_pose(rng)
    gray = bench.render(T_true, (25, 110, 60), 0.6, 1.5, rng)
    truth = project_points(T_true, marker_points(20.0))
    shifted = [(int(round(u)) + 6, int(round(v))) for u, v in truth]
    assert refine_corners_by_edges(shifted, _reader(gray)) is None


def test_real_tilt_frame_keeps_plausible_branch_and_raises_ratio():
    """T4 同帧：CanMV 角点与精化角点都应选“相对平放约 35°”的分支。

    另一支相对平放约 73°，对垫起的方块不合理；精化应提高双解比，
    而不是像 cornerSubPix 那样降低它。
    """
    frame = ROOT / "calibration_data" / "cube_pose" / "cube_tag_corner_0001.jpg"
    gray = cv2.imdecode(np.fromfile(frame, dtype=np.uint8),
                        cv2.IMREAD_GRAYSCALE)
    raw = ((216, 119), (215, 147), (187, 144), (189, 117))
    integer = [raw[i] for i in (1, 0, 3, 2)]
    edge = refine_corners_by_edges(integer, _reader(gray))
    assert edge is not None
    assert max(math.dist(a, b) for a, b in zip(edge, integer)) < 1.5
    before = estimate_marker_pose(integer, 20.0)
    after = estimate_marker_pose(list(edge), 20.0)
    assert after["reproj_err_px"] < before["reproj_err_px"]
    assert after["ambiguity_ratio"] > 2.0 > before["ambiguity_ratio"]
    assert bench.rotation_error_deg(after["T_camera_marker"],
                                    before["T_camera_marker"]) < 8.0
    # 与倾斜前平放的最后一行 TCAM（cube_pose_flat_rot90.log）比较，
    # 所选分支的码面法向变化应在 25~45°。
    T_flat = np.asarray((
        (-0.004857, -0.997624, 0.068727, 5.378567),
        (-0.568858, -0.053768, -0.820677, 16.342159),
        (0.822422, -0.043082, -0.567245, 384.645844),
        (0.0, 0.0, 0.0, 1.0)))
    T_cube = np.asarray(matmul4(after["T_camera_marker"],
                                build_T_marker_cube(25.0)))
    tilt = math.degrees(math.acos(np.clip(T_flat[:3, 2] @ T_cube[:3, 2], -1, 1)))
    assert 25.0 < tilt < 45.0


def test_board_app_compiles_with_refine_path():
    py_compile.compile(str(ROOT / "canmv" / "cube_pose_app.py"), doraise=True)


def _load_app(monkeypatch):
    """用假 image/color_detect 导入板端应用，只测试纯逻辑路径。"""
    import importlib.util
    import types
    vision_root = ROOT.parent / "K230" / "_Color_Blocks"
    monkeypatch.syspath_prepend(str(vision_root))
    fake_detect = types.ModuleType("color_detect")
    fake_detect.ColorDetector = object
    monkeypatch.setitem(sys.modules, "image", types.ModuleType("image"))
    monkeypatch.setitem(sys.modules, "color_detect", fake_detect)
    spec = importlib.util.spec_from_file_location(
        "tested_cube_pose_app", ROOT / "canmv" / "cube_pose_app.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class _RgbFrame:
    """模拟 CanMV RGB565 帧：get_pixel 返回 (r,g,b)。"""

    def __init__(self, gray):
        self.gray = gray
        self.reads = 0

    def get_pixel(self, x, y):
        self.reads += 1
        value = int(self.gray[y, x])
        return (value, value, value)


def test_app_refine_cache_and_reject_path(monkeypatch):
    app = _load_app(monkeypatch)
    rng = np.random.default_rng(77)
    T_true, _tilt, _z = bench.random_pose(rng)
    gray = bench.render(T_true, (25, 110, 140), 0.6, 1.5, rng)
    truth = project_points(T_true, marker_points(20.0))
    ordered = tuple((int(round(u)), int(round(v))) for u, v in truth)

    monkeypatch.setattr(app.pose_config, "CORNER_REFINE", True)
    cache = {}
    frame = _RgbFrame(gray)
    entry, _refine_ms, _pnp_ms = app._solve_cached(frame, ordered, cache)
    corners, pose = entry
    assert _mean_dist(corners, truth) < _mean_dist(ordered, truth)
    assert pose["reproj_err_px"] < 0.5
    reads = frame.reads
    again, refine_ms, pnp_ms = app._solve_cached(frame, ordered, cache)
    assert again is entry and (refine_ms, pnp_ms) == (0, 0)
    assert frame.reads == reads  # 整数角点不变：不再读像素、不再 PnP。

    flat = _RgbFrame(np.full((240, 400), 90, dtype=np.uint8))
    failed, _refine_ms, pnp_ms = app._solve_cached(flat, ordered, {})
    assert failed is None and pnp_ms == 0

    monkeypatch.setattr(app.pose_config, "CORNER_REFINE", False)
    cache = {}
    plain, _refine_ms, _pnp_ms = app._solve_cached(None, ordered, cache)
    assert plain[0] == ordered and cache[ordered] is plain


def test_bright_background_beyond_narrow_margin_does_not_bias_corners():
    """背景比白边亮得多、白边仅 2～3 px 时，边缘位置不得被外侧台阶拉偏。

    曾用 50% 交点法定位：亮电平被背景抬高，一个角偏 0.57 px，PnP 以
    ratio=6 误选另一分支。梯度峰定位不依赖平台电平。
    """
    rng = np.random.default_rng(488)
    worst = 0.0
    succeeded = 0
    for _ in range(25):
        T_true, _tilt, _z = bench.random_pose(rng)
        gray = bench.render(T_true, (31, 86, 146), 0.7, 2.0, rng)
        truth = project_points(T_true, marker_points(20.0))
        integer = [(int(round(u + rng.normal(0, 0.6))),
                    int(round(v + rng.normal(0, 0.6)))) for u, v in truth]
        edge = refine_corners_by_edges(integer, _reader(gray))
        if edge is not None:
            succeeded += 1
            worst = max(worst, max(math.dist(a, b) for a, b in zip(edge, truth)))
    # 多数帧因台阶被拒（板端显示 REFINE FAIL）；成功的帧不得有偏角。
    assert succeeded >= 3
    assert worst < 0.45
