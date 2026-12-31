"""固定俯视 K230 原始 640×480 像素 ↔ AprilTag 板面毫米坐标。

仅描述标定时的 Z=0 平面。移动相机或板后需重算，不含相机内参及机械臂外参。
"""

from __future__ import annotations

import cv2
import numpy as np

from .board_model import make_board, make_dictionary, validate_board_config


SIZE = (640, 480)
MIN_MARKERS = 8
MIN_BOARD_COVERAGE = 0.75
MIN_IMAGE_COVERAGE = 0.08
LIMITS = {
    "rms_mm": 0.8, "p95_mm": 1.5, "max_mm": 3.0,
    "loo_rms_mm": 1.0, "loo_max_mm": 3.0, "max_drift_px": 1.5,
}


def detect(jpeg: bytes, board_config: dict) -> dict[int, np.ndarray]:
    """返回按印刷方向排列的四角，每码 4×2。丢弃板外 ID 和重复 ID。"""
    flags = cv2.IMREAD_GRAYSCALE | cv2.IMREAD_IGNORE_ORIENTATION
    gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), flags) if jpeg else None
    if gray is None or gray.shape != SIZE[::-1]:
        raise ValueError("俯视标定需要原始 640×480 图像")
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    detector = cv2.aruco.ArucoDetector(make_dictionary(board_config["dictionary"]), p)
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return {}
    first = board_config["first_id"]
    end = first + board_config["columns"] * board_config["rows"]
    labels = ids.ravel().tolist()
    # APRILTAG 细化模式按像素边界返回角点。改到左上像素中心为 (0, 0)。
    return {i: np.asarray(c, float).reshape(4, 2) - 0.5
            for i, c in zip(labels, corners) if first <= i < end and labels.count(i) == 1}


def _board_points(config):
    board = make_board(config)
    return {int(i): np.asarray(p, float)[:, :2]
            for i, p in zip(board.getIds().ravel(), board.getObjPoints())}


def _project(points, h):
    uv = np.asarray(points, float)
    xyz = uv @ h[:, :2].T + h[:, 2]
    w = xyz[..., 2:]
    if not np.isfinite(xyz).all() or np.any(abs(w) < 1e-9) or w.min() < 0 < w.max():
        raise ValueError("平面投影退化，请调整视角")
    return xyz[..., :2] / w


def _fit(pixels, mm):
    h, _ = cv2.findHomography(pixels.reshape(-1, 2), mm.reshape(-1, 2), method=0)
    if h is None or not np.isfinite(h).all() or np.linalg.matrix_rank(h) != 3:
        raise ValueError("无法拟合平面，请检查标签分布")
    return h


def _area(points):
    return cv2.contourArea(cv2.convexHull(np.asarray(points, np.float32).reshape(-1, 2)))


def _pairs(observation, board):
    ids = sorted(observation.keys() & board.keys())
    px = np.asarray([observation[i] for i in ids], float)
    if px.shape != (len(ids), 4, 2) or not np.isfinite(px).all():
        raise ValueError("标签角点格式错误")
    return px, np.asarray([board[i] for i in ids])


def _center_errors(px, mm, inverse):
    # 对投影后的四个角求均值，避免透视下投影中心与角点均值不重合。
    return (px - _project(mm, inverse)).mean(axis=1)


def _median_distance(errors):
    return float(np.median(np.linalg.norm(errors, axis=1)))


def drift_px(observation: dict, result: dict, board_config: dict) -> float | None:
    """相对已存映射的标签中心误差中位数。少于 4 个共同标签则不作判断。"""
    board = _board_points(board_config)
    if len(observation.keys() & board.keys()) < 4:
        return None
    inverse = np.asarray(result["H_pixel_from_board_mm"], float)
    return _median_distance(_center_errors(*_pairs(observation, board), inverse))


def _rms(errors):
    return float(np.sqrt(np.mean(np.square(errors))))


def solve_plane(fit: list[dict], verify: list[dict], board_config: dict) -> dict:
    """只用 fit 求解，verify 保持原始逐帧角点。帧数、覆盖或几何不足抛 ValueError。"""
    if len(fit) < 8 or len(verify) < 4:
        raise ValueError("至少需要 8 帧拟合和 4 帧独立验证")
    config = validate_board_config(board_config)
    board = _board_points(config)
    area = config["board_width_mm"] * config["board_height_mm"]

    def coverage(obs):
        if len(obs.keys() & board.keys()) < MIN_MARKERS:
            raise ValueError("每帧至少需要 8 个标定板标签，请移开遮挡物")
        px, mm = _pairs(obs, board)
        if _area(mm) < MIN_BOARD_COVERAGE * area:
            raise ValueError("有效标签覆盖不足板面的 75%，请让四周标签入镜")
        if np.any(px < -0.5) or np.any(px > np.asarray(SIZE) - 0.5):
            raise ValueError("标签角点超出俯视图像范围")
        if _area(px) < MIN_IMAGE_COVERAGE * SIZE[0] * SIZE[1]:
            raise ValueError("有效标签区域不足画面的 8%，请增大标定板成像")
        return px, mm

    frames = [coverage(obs) for obs in (*fit, *verify)]
    # 每个标签在过半拟合帧可见才参与；每个角仅贡献一个中位数，避免重复采样加权。
    medians = {}
    for i in board:
        samples = [obs[i] for obs in fit if i in obs]
        if len(samples) > len(fit) / 2:
            medians[i] = np.median(samples, axis=0)
    pixels, mm = coverage(medians)
    h = _fit(pixels, mm)
    inverse = np.linalg.inv(h)
    offsets = [_center_errors(p, m, inverse) for p, m in frames]
    # 相机在两个位置各停一半时间时，中位图会落在两者中间，另查帧间平移跨度。
    shifts = np.asarray([np.median(delta, axis=0) for delta in offsets])
    span = float(np.linalg.norm(shifts[:, None] - shifts[None, :], axis=2).max())
    errors = np.concatenate([np.linalg.norm(_project(p, h) - m, axis=2)
                             for p, m in frames[len(fit):]])
    # 同一标签的四角一起留出，避免其它三个角点泄露位置。
    loo = []
    for i in range(len(mm)):
        keep = np.arange(len(mm)) != i
        candidate = _fit(pixels[keep], mm[keep])
        loo.extend(np.linalg.norm(_project(pixels[i], candidate) - mm[i], axis=1))

    metrics = {
        "rms_mm": _rms(errors), "p95_mm": float(np.percentile(errors, 95)),
        "max_mm": float(errors.max()), "loo_rms_mm": _rms(loo),
        "loo_max_mm": float(max(loo)), "max_drift_px": max(map(_median_distance, offsets)),
        "translation_span_px": span,
    }
    reasons = []
    if max(metrics["max_drift_px"], span) > LIMITS["max_drift_px"]:
        reasons.append("检测到画面漂移，请固定相机和标定板")
    if any(metrics[k] > LIMITS[k] for k in ("rms_mm", "p95_mm", "max_mm")):
        reasons.append("独立验证误差超限")
    if any(metrics[k] > LIMITS[k] for k in ("loo_rms_mm", "loo_max_mm")):
        reasons.append("整标签留一误差超限")
    return {
        "schema_version": 1, "camera": "cam_top", "model": "plane_homography",
        "image": {"width": 640, "height": 480, "channel": 0, "rotate_180": False},
        "board": config,
        "H_board_mm_from_pixel": h.tolist(), "H_pixel_from_board_mm": inverse.tolist(),
        "marker_count": len(medians), "marker_ids": sorted(medians),
        "fit_frames": len(fit), "verify_frames": len(verify),
        "quality": {**metrics, "accepted": not reasons, "reason": "；".join(reasons) or "通过",
                    "thresholds": dict(LIMITS), "board_coverage": _area(mm) / area},
    }


def pixel_to_board(uv, result: dict, board_config: dict) -> tuple[float, float] | None:
    """查询已通过验收的映射。画面外、阵列外和未标定区域不作外推。"""
    if not result.get("quality", {}).get("accepted"):
        return None
    point = np.asarray(uv, float)
    if point.shape != (2,) or not np.isfinite(point).all() or (
            np.any(point < 0) or np.any(point > np.asarray(SIZE) - 1)):
        return None
    try:
        x, y = _project(point, np.asarray(result["H_board_mm_from_pixel"], float))
    except ValueError:
        return None
    board = _board_points(board_config)
    support = np.concatenate([board[i] for i in result.get("marker_ids", board)])
    hull = cv2.convexHull(support.astype(np.float32))
    if cv2.pointPolygonTest(hull, (float(x), float(y)), True) < -1e-5:
        return None
    return float(x), float(y)
