"""Fit a 25 mm cube on the board-referenced plane using the camera model.

The detector centroid includes visible side faces.  Fitting the projected
eight cube corners instead estimates the center of the top face used by IK.
This module is pure math and never sends a hardware command.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from tools.calibration.dummy_fk import forward_kinematics


ROOT = Path(__file__).resolve().parents[2]
from tools.active_calibration import VISION_MODEL_PATH  # noqa: E402
MODEL_PATH = VISION_MODEL_PATH
BOARD_SIZE_MM = (182.0, 220.0)
CUBE_SIZE_MM = 25.0
# The operator confirmed the paper lies flat on the same tabletop. The
# calibrated plane is extended only near the paper; the +Y edge receives a
# larger strip because the four live observation poses see that side.
OUTSIDE_BOARD_MARGIN_MM = 30.0
TABLETOP_Y_PLUS_MARGIN_MM = 50.0
TABLETOP_BOUNDS_BOARD_MM = (
    -OUTSIDE_BOARD_MARGIN_MM,
    BOARD_SIZE_MM[0] + OUTSIDE_BOARD_MARGIN_MM,
    -OUTSIDE_BOARD_MARGIN_MM,
    BOARD_SIZE_MM[1] + TABLETOP_Y_PLUS_MARGIN_MM,
)
MAX_BBOX_RESIDUAL_PX = 3.0
# LAB color masks can sit inside the physical cube edges. Three stable red
# observations on 2026-10-06 need about a 23 mm visible outline; the physical
# collision and board envelope remains 25 mm, and the final 3 px gate remains.
VISIBLE_SIDE_FALLBACK_MM = {"YELLOW": 24.0, "RED": 23.0}
MAX_VISIBLE_SIDE_FALLBACK_NOMINAL_RESIDUAL_PX = {"YELLOW": 6.0, "RED": 5.0}


class CubeLocalizationError(ValueError):
    pass


def _red_fallback_has_strict_evidence(target: dict) -> bool:
    """Only compensate a red LAB silhouette after independent stability checks.

    Scene obstacles carry the observer's ``strict`` flag instead of a complete
    six-frame target window.  The selected target carries that window.
    """
    if target.get("strict") is True:
        return True
    window = target.get("strict_window") or {}
    try:
        spans = list(window.get("pixel_span", [])) + list(window.get("bbox_span", []))
        return (target.get("source") == "lab_blob" and
                target.get("stable_state") == "TRACK" and
                target.get("fresh") is True and
                target.get("is_partial") is False and
                target.get("quality_verified") is True and
                target.get("eligible_for_selection") is True and
                int(window.get("accepted_frames", 0)) >= 6 and
                len(spans) == 6 and np.isfinite(spans).all() and
                max(spans) <= 3.0 and
                float(window.get("joint_span_deg", 999)) <= .1)
    except (TypeError, ValueError):
        return False


def _box(target: dict) -> np.ndarray:
    raw = target.get("bounding_box")
    if raw is None:
        raw = [target.get(name) for name in ("x", "y", "w", "h")]
    try:
        x, y, w, h = [float(value) for value in raw]
    except (TypeError, ValueError) as error:
        raise CubeLocalizationError("目标缺少有效外接框") from error
    if (not np.isfinite([x, y, w, h]).all() or w < 15 or h < 15 or
            x < 4 or y < 4 or x + w > 396 or y + h > 236):
        raise CubeLocalizationError("目标外接框太小或靠近画面边缘")
    return np.array([x, x + w, y, y + h], dtype=float)


def _camera_transform(joints: np.ndarray, model: dict) -> np.ndarray:
    wrist = np.asarray(forward_kinematics(joints)["T_base_wrist_before_j6"], float)
    mount = np.asarray(model["T_wrist_camera_at_j5_60"], float)
    fraction = ((joints[4] - float(model["j5_pivot_deg"])) /
                float(model["j5_scale_deg"]))
    rotvec = np.radians(model["delta_rotation_slope_rotvec_deg"]) * fraction
    delta = np.eye(4)
    delta[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    delta[:3, 3] = np.asarray(model["delta_translation_slope_mm"], float) * fraction
    return wrist @ mount @ delta


def fit_cube(target: dict, joints_deg, *, model_path: Path = MODEL_PATH,
             allow_adjacent_tabletop: bool = False) -> dict:
    """Return the board-frame top center; reject a poor silhouette fit."""

    observed = _box(target)
    joints = np.asarray(joints_deg, float)
    if joints.shape != (6,) or not np.isfinite(joints).all():
        raise CubeLocalizationError("关节反馈无效")
    model = json.loads(Path(model_path).read_text(encoding="utf-8"))
    if (model.get("status") != "accepted_for_read_only_projection" or
            model.get("model") != "effective_camera_mount_pose_linear_in_j5" or
            model.get("image", {}).get("width") != 400 or
            model.get("image", {}).get("height") != 240):
        raise CubeLocalizationError("相机模型未通过当前尺寸和状态检查")
    board = np.asarray(model["T_base_board"], float)
    # The ray intersection can lie on the paper while a rotated 25 mm cube
    # extends beyond it. The caller may explicitly fit the same-height tabletop
    # band; execution still needs the separate outside-board override gate.
    allow_adjacent = (allow_adjacent_tabletop or
                      (target.get("geometry") or {}).get("inside_board") is False)
    x_min, x_max, y_min, y_max = (TABLETOP_BOUNDS_BOARD_MM if allow_adjacent
                                   else (0.0, BOARD_SIZE_MM[0], 0.0, BOARD_SIZE_MM[1]))
    camera_inverse = np.linalg.inv(_camera_transform(joints, model))
    k = np.asarray(model["camera_matrix"], float)
    distortion = np.asarray(model["dist_coeffs"], float)
    if len(distortion) < 5 or np.any(np.abs(distortion[2:]) > 1e-12):
        raise CubeLocalizationError("当前轮廓拟合仅支持已验收的 k1/k2 径向畸变模型")
    def project(board_points: np.ndarray) -> np.ndarray:
        homogeneous = np.column_stack((board_points, np.ones(len(board_points))))
        camera = (camera_inverse @ board @ homogeneous.T).T[:, :3]
        if np.any(camera[:, 2] <= 1.0):
            raise CubeLocalizationError("目标位于相机后方")
        normalized = camera[:, :2] / camera[:, 2, None]
        radius2 = np.sum(normalized ** 2, axis=1)
        scale = 1 + distortion[0] * radius2 + distortion[1] * radius2 ** 2
        return normalized * scale[:, None] * [k[0, 0], k[1, 1]] + [k[0, 2], k[1, 2]]

    def fit_visible_side(visible_side_mm):
        half_visible = visible_side_mm / 2
        local_corners = np.array([
            [x, y, z] for x in (-half_visible, half_visible)
            for y in (-half_visible, half_visible) for z in (-25.0, 0.0)
        ])

        def predicted(parameters: np.ndarray) -> np.ndarray:
            x, y, yaw = parameters
            cosine, sine = np.cos(yaw), np.sin(yaw)
            corners = local_corners.copy()
            corners[:, :2] = corners[:, :2] @ np.array([
                [cosine, sine], [-sine, cosine]]) + [x, y]
            pixels = project(corners)
            return np.array([pixels[:, 0].min(), pixels[:, 0].max(),
                             pixels[:, 1].min(), pixels[:, 1].max()])

        # Four box edges constrain XY and cube yaw.  Multiple yaw seeds avoid
        # a local minimum; quarter-turn symmetry is harmless for a cube.
        candidates = []
        for yaw in np.linspace(0, np.pi / 2, 5):
            result = least_squares(
                lambda parameters: predicted(parameters) - observed,
                [BOARD_SIZE_MM[0] / 2, BOARD_SIZE_MM[1] / 2, yaw],
                bounds=([x_min + CUBE_SIZE_MM / 2,
                         y_min + CUBE_SIZE_MM / 2, -np.pi],
                        [x_max - CUBE_SIZE_MM / 2,
                         y_max - CUBE_SIZE_MM / 2, np.pi]),
                max_nfev=250)
            candidates.append(result)
        result = min(candidates, key=lambda item: np.linalg.norm(item.fun))
        return result, predicted, float(np.linalg.norm(result.fun))

    result, predicted, residual = fit_visible_side(CUBE_SIZE_MM)
    nominal_residual = residual
    visible_side_mm = CUBE_SIZE_MM
    fallback_side = VISIBLE_SIDE_FALLBACK_MM.get(target.get("color"))
    if (target.get("color") == "RED" and
            not _red_fallback_has_strict_evidence(target)):
        fallback_side = None
    if (fallback_side is not None and
            result.success and
            MAX_BBOX_RESIDUAL_PX < residual <=
            MAX_VISIBLE_SIDE_FALLBACK_NOMINAL_RESIDUAL_PX[target["color"]]):
        alternative, alternative_predicted, alternative_residual = fit_visible_side(
            fallback_side)
        if alternative.success and alternative_residual < residual:
            result, predicted, residual = (
                alternative, alternative_predicted, alternative_residual)
            visible_side_mm = fallback_side
    if not result.success or residual > MAX_BBOX_RESIDUAL_PX:
        detail = ("；%.1f mm 可见轮廓补偿后仍为 %.2f px" %
                  (visible_side_mm, residual)
                  if visible_side_mm != CUBE_SIZE_MM else "")
        raise CubeLocalizationError(
            "25 mm 立方体轮廓拟合误差 %.2f px%s，拒绝抓取" %
            (nominal_residual, detail))
    center = np.array([result.x[0], result.x[1], -25.0])
    # The colored silhouette may be inset; board clearance still uses the
    # complete physical 25 mm cube.
    half_extent = (CUBE_SIZE_MM / 2) * (
        abs(np.cos(result.x[2])) + abs(np.sin(result.x[2])))
    if (center[0] - half_extent < x_min or center[0] + half_extent > x_max or
            center[1] - half_extent < y_min or center[1] + half_extent > y_max):
        raise CubeLocalizationError(
            "旋转后的物块超出桌面扩展工作区" if allow_adjacent else
            "旋转后的物块角点超出标定板范围")
    footprint_inside_board = bool(
        np.all(center[:2] - half_extent >= 0) and
        np.all(center[:2] + half_extent <= BOARD_SIZE_MM))
    center_base = (board @ np.r_[center, 1.0])[:3]
    center_camera = (camera_inverse @ np.r_[center_base, 1.0])[:3]
    top_pixel = project(center.reshape(1, 3))[0]
    return {
        "board_top_center_mm": center.tolist(),
        "base_top_center_mm": center_base.tolist(),
        "camera_top_center_mm": center_camera.tolist(),
        "top_center_pixel": top_pixel.tolist(),
        "observed_bbox_xyxy": observed.tolist(),
        "fitted_bbox_xyxy": predicted(result.x).tolist(),
        "bbox_residual_px": residual,
        "nominal_bbox_residual_px": nominal_residual,
        "visible_silhouette_side_mm": visible_side_mm,
        "cube_yaw_deg": float(np.degrees(result.x[2])),
        "cube_size_mm": CUBE_SIZE_MM,
        "footprint_inside_board": footprint_inside_board,
        "outside_board_margin_mm": OUTSIDE_BOARD_MARGIN_MM,
        "tabletop_y_plus_margin_mm": TABLETOP_Y_PLUS_MARGIN_MM,
        "tabletop_bounds_board_mm": list(TABLETOP_BOUNDS_BOARD_MM),
        "method": "projected_25mm_cuboid_bbox_fit",
    }
