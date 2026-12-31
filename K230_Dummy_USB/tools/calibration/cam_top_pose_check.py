"""固定俯视相机相对 AprilTag 板的多帧位姿复核，输入已转换为像素中心坐标。"""

from __future__ import annotations

import cv2
import numpy as np

from .cam_top_intrinsics import _board_points, _points, solve_pose


# 沿用 estimate_board_pose 的重投影和静止位姿阈值。
LIMITS = {"rms_px": 1.5, "inlier_px": 2.0, "min_inlier_ratio": 0.8,
          "max_frame_translation_delta_mm": 2.0, "max_frame_rotation_delta_deg": 0.5}


def solve_checked_pose(fit: list[dict], verify: list[dict], board_config: dict,
                       intrinsics: dict) -> dict:
    """只用拟合组的角点中位数求位姿，留出组以固定的同一矩阵复核。"""
    if not fit or not verify or len(fit) < 8 or len(verify) < 4:
        raise ValueError("板位姿至少需要 8 帧拟合和 4 帧独立验证，请重新采集。")
    if (not isinstance(intrinsics, dict)
            or not isinstance(intrinsics.get("image"), dict)
            or intrinsics["image"].get("rotate_180") is not False
            or not isinstance(intrinsics.get("quality"), dict)
            or intrinsics["quality"].get("accepted") is not True
            or intrinsics.get("model") != "opencv_pinhole_k1_k2"
            or intrinsics.get("camera_matrix") is None or intrinsics.get("dist_coeffs") is None):
        raise ValueError("内参缺失或镜头模型不符，请使用已通过核验的俯视相机内参。")
    board = _board_points(board_config)
    frames = [*fit, *verify]
    observations = []
    for obs in frames:
        if not isinstance(obs, dict):
            raise ValueError("缺少标签角点，请保持板面清晰并重新采集。")
        obj, px = _points(obs, board)
        if any(cv2.contourArea(tag, oriented=True) <= 0 for tag in px.reshape(-1, 4, 2)):
            raise ValueError("标签角点方向异常，请检查镜像、翻转和标签角点顺序。")
        observations.append((obj, px))

    medians = {}
    for marker in board:
        samples = [obs[marker] for obs in fit if marker in obs]
        if len(samples) > len(fit) / 2:
            medians[marker] = np.median(samples, axis=0)
    pose = solve_pose(medians, board_config, intrinsics)
    T = np.asarray(pose["T_camera_board"])
    rvec = cv2.Rodrigues(T[:3, :3])[0]
    K = np.asarray(intrinsics["camera_matrix"], dtype=float)
    dist = np.asarray(intrinsics["dist_coeffs"], dtype=float)

    # 每帧各自的 PnP 仅量化漂移，绝不用于替换验证时的固定外参。
    holdout, per_frame = [], []
    reason = pose["quality"]["reason"]
    for i, (obs, (obj, px)) in enumerate(zip(frames, observations)):
        own = solve_pose(obs, board_config, intrinsics)
        sample = np.asarray(own["T_camera_board"])
        dt = float(np.linalg.norm(sample[:3, 3] - T[:3, 3]))
        cosine = (np.trace(sample[:3, :3].T @ T[:3, :3]) - 1) / 2
        angle = float(np.degrees(np.arccos(np.clip(cosine, -1, 1))))
        predicted, _ = cv2.projectPoints(obj, rvec, T[:3, 3], K, dist)
        errors = np.linalg.norm(predicted.reshape(-1, 2) - px, axis=1)
        if not np.isfinite(errors).all():
            raise ValueError("外参投影异常，请检查镜头和标定板朝向。")
        if i >= len(fit):
            holdout.append(errors)
        per_frame.append({"group": "fit" if i < len(fit) else "verify",
                          "translation_delta_mm": dt, "rotation_delta_deg": angle,
                          "fixed_pose_rms_px": float(np.sqrt(np.mean(errors.astype(float)**2)))})
        if not own["quality"]["accepted"] and not reason:
            reason = f"第 {i+1} 帧未通过检查，" + own["quality"]["reason"]

    residuals = np.concatenate(holdout).astype(float)
    verify_rms = float(np.sqrt(np.mean(residuals**2)))
    ratio = float(np.mean(residuals <= LIMITS["inlier_px"]))
    worst = max(frame["fixed_pose_rms_px"] for frame in per_frame)
    max_t = max(frame["translation_delta_mm"] for frame in per_frame)
    max_r = max(frame["rotation_delta_deg"] for frame in per_frame)
    if not reason and (worst > LIMITS["rms_px"] or ratio < LIMITS["min_inlier_ratio"]):
        reason = "固定外参重投影误差超限，请检查内参并保持相机与板静止重拍。"
    if not reason and (max_t > LIMITS["max_frame_translation_delta_mm"]
                       or max_r > LIMITS["max_frame_rotation_delta_deg"]):
        reason = "各帧板位姿不稳定，请固定相机和标定板并避免遮挡。"
    return {
        **pose, "T_board_camera": np.linalg.inv(T).tolist(),
        "transform_convention": "p_camera = T_camera_board @ p_board",
        "fit_frames": len(fit), "verify_frames": len(verify),
        "marker_count": len(medians), "per_frame": per_frame,
        "quality": {"accepted": not reason, "reason": reason,
                    "verify_rms_px": verify_rms, "verify_inlier_ratio": ratio,
                    "max_frame_rms_px": worst, "max_frame_translation_delta_mm": max_t,
                    "max_frame_rotation_delta_deg": max_r, "thresholds": dict(LIMITS)},
    }
