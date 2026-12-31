"""K230 俯视相机的离线标定，输入为 OpenCV 像素中心坐标，板坐标单位为 mm。"""

from __future__ import annotations

import cv2
import numpy as np

from .board_model import make_board


IMAGE_SIZE = (640, 480)
MIN_MARKERS = 8
MIN_VIEWS = 10
FLAGS = cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3


def _board_points(config):
    board = make_board(config)
    return dict(zip(map(int, board.getIds().ravel()), board.getObjPoints()))


def _points(observation, board):
    ids = sorted(board.keys() & observation.keys())
    if len(ids) < MIN_MARKERS:
        raise ValueError(f"仅识别到 {len(ids)} 枚板上标签，请完整露出至少 {MIN_MARKERS} 枚。")
    try:
        corners = np.asarray([observation[i] for i in ids], dtype=np.float32)
    except (TypeError, ValueError) as exc:
        raise ValueError("每枚标签应提供四个二维角点，请重新检测。") from exc
    if (corners.shape != (len(ids), 4, 2) or not np.isfinite(corners).all()
            or (corners < -0.5).any() or (corners > np.subtract(IMAGE_SIZE, 0.5)).any()):
        raise ValueError("标签角点无效，请使用未裁剪、未缩放的 640×480 俯视原图重新检测。")
    return np.concatenate([board[i] for i in ids]), corners.reshape(-1, 2)


def _distinct_views(observations, board):
    # 统一投影到整块板的四角，避免遮挡变化、编号变化被误当作移动。
    w, h = np.max(np.concatenate(list(board.values())), axis=0)[:2]
    outline = np.array([[0, 0], [w, 0], [w, h], [0, h]], dtype=np.float32)
    views, projections = [], []
    for index, observation in enumerate(observations):
        obj, img = _points(observation, board)
        H, _ = cv2.findHomography(obj[:, :2], img)
        if H is None or not np.isfinite(H).all():
            raise ValueError(f"第 {index+1} 帧角点退化，请检查标定板并重拍。")
        projected = cv2.perspectiveTransform(outline[None], H)[0]
        if any(np.linalg.norm(projected - other, axis=1).mean() < 8 for other in projections):
            continue
        projections.append(projected)
        views.append((index, obj, img))
    if len(views) < MIN_VIEWS:
        raise ValueError(f"去掉重复画面后仅有 {len(views)} 个视图，至少需要 {MIN_VIEWS} 个。"
                         "请固定相机，改变板的远近、位置及前后和左右倾角。")
    return views


def solve_intrinsics(observations: list[dict[int, np.ndarray]], board_config: dict) -> dict:
    """从多姿态标签角点求 fx、fy、cx、cy、k1、k2，保留逐帧质量和原始帧下标。"""
    views = _distinct_views(observations, _board_points(board_config))
    indices, obj, img = zip(*views)
    try:
        rms, K, dist, rvecs, _, std, _, errors = cv2.calibrateCameraExtended(
            obj, img, IMAGE_SIZE, None, None, flags=FLAGS)
    except cv2.error as exc:
        raise ValueError("内参求解失败，请增加不同倾角的清晰图像并覆盖四角。") from exc
    if not all(np.isfinite(x).all() for x in (rms, K, dist, std, errors, rvecs)):
        raise ValueError("内参求解不稳定，请左右、前后各倾斜标定板 15°～30° 重拍。")

    # 只平移、改变距离或在板面内旋转，不能提供独立的法向约束。
    normals = np.array([cv2.Rodrigues(r)[0][:, 2] for r in rvecs])
    spread = np.degrees(np.linalg.svd(normals - normals.mean(0), compute_uv=False)
                        / np.sqrt(len(views)))
    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[:2, 2]
    max_rms = float(errors.max())
    reason = ""
    if spread[0] < 6 or spread[1] < 3:
        reason = "标定板倾角变化不足。请分别抬高上、下、左、右边缘，倾斜 15°～30° 拍摄。"
    elif rms > 1.0 or max_rms > 1.5:
        reason = f"重投影误差过大，请检查板面平整度并重拍第 {indices[int(errors.argmax())]+1} 帧。"
    elif (np.ptp(np.concatenate(img), axis=0) < np.multiply(IMAGE_SIZE, 0.5)).any():
        reason = "角点覆盖范围不足，请将板移到画面四角并适当靠近镜头。"
    elif not (120 < fx < 3000 and 120 < fy < 3000 and 0.5 < fx / fy < 2
              and 160 < cx < 480 and 120 < cy < 360
              and max(std[0, 0] / fx, std[1, 0] / fy) < 0.08):
        reason = "焦距或主点估计不稳定，请增加近距离、不同方向倾斜的标定板画面。"
    else:
        # 边缘数据不足时，低重投影误差也可能伴随径向投影折返。
        k1, k2 = dist.ravel()[:2]
        r2 = (max(cx, 639 - cx) / fx)**2 + (max(cy, 479 - cy) / fy)**2
        radii = np.linspace(0.0, r2, 64)
        if np.min(1 + 3*k1*radii + 5*k2*radii**2) <= 0:
            reason = "边缘畸变估计异常，请将标签移到四角和边缘补拍。"
    return {
        "model": "opencv_pinhole_k1_k2", "camera": "cam_top",
        "image": {"width": 640, "height": 480, "channel": 0, "rotate_180": False},
        "camera_matrix": K.tolist(), "dist_coeffs": dist.ravel().tolist(),
        "rms_px": float(rms), "valid_frames": len(views),
        "view_indices": list(indices), "view_rms_px": errors.ravel().tolist(),
        "quality": {"accepted": not reason, "reason": reason, "max_view_rms_px": max_rms},
    }


def solve_pose(observation: dict, board_config: dict, intrinsics: dict) -> dict:
    """求 p_camera = T_camera_board @ p_board，禁止套用腕部相机的内参。"""
    image = intrinsics.get("image", {})
    if (not intrinsics.get("quality", {}).get("accepted")
            or intrinsics.get("camera") != "cam_top"
            or (image.get("width"), image.get("height")) != IMAGE_SIZE
            or image.get("channel") != 0 or image.get("rotate_180")):
        raise ValueError("请先完成 640×480 俯视相机内参标定并通过质量检查。")
    obj, img = _points(observation, _board_points(board_config))
    K = np.asarray(intrinsics["camera_matrix"], dtype=np.float64)
    dist = np.asarray(intrinsics["dist_coeffs"], dtype=np.float64)
    if (K.shape != (3, 3) or dist.shape != (5,) or not np.isfinite(K).all()
            or not np.isfinite(dist).all() or min(K[0, 0], K[1, 1]) <= 0):
        raise ValueError("俯视相机内参格式异常，请重新求解。")
    try:
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    except cv2.error as exc:
        raise ValueError("位姿求解失败，请平放标定板，减少遮挡后重拍。") from exc
    if not ok or not np.isfinite([rvec, tvec]).all():
        raise ValueError("未得到有效板位姿，请确保板面清晰并减少遮挡。")
    transform = np.eye(4)
    transform[:3, :3] = cv2.Rodrigues(rvec)[0]
    transform[:3, 3] = tvec.ravel()
    projected, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
    errors = np.linalg.norm(projected.reshape(-1, 2) - img, axis=1)
    rms = float(np.sqrt(np.mean(errors**2)))
    if not np.isfinite(rms):
        raise ValueError("重投影结果无效，请核对镜头与标定板。")
    reason = ""
    if (obj @ transform[2, :3] + transform[2, 3]).min() <= 0 or transform[2, 2] <= 0:
        reason = "板位姿朝向异常，请确认标定板正面朝向镜头且画面未镜像。"
    elif rms > 1.5 or np.mean(errors <= 2.0) < 0.8:
        reason = "位姿重投影误差过大，请核对内参、展平标定板并保持静止重拍。"
    return {"T_camera_board": transform.tolist(), "length_unit": "mm", "rms_px": rms,
            "quality": {"accepted": not reason, "reason": reason}}
