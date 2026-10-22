"""Read-only visual evidence for source clearance and placement occupancy.

No servo command or gripper feedback in this module proves a physical transfer.
The caller must collect distinct live frames at a preflighted camera pose.
"""

from __future__ import annotations

import json
import runpy
from pathlib import Path

import numpy as np

from tools.calibration.dummy_fk import forward_kinematics
from tools.grasp.cube_localization import (
    MODEL_PATH, TABLETOP_BOUNDS_BOARD_MM, _camera_transform, fit_cube,
    CubeLocalizationError,
)


ROOT = Path(__file__).resolve().parents[2]
DETECTOR_CONFIG = ROOT.parent / "K230/_Color_Blocks/config.py"
POSITION_TOLERANCE_MM = 10.0
REQUIRED_FRAMES = 6


def _project(points_base, joints, model):
    camera = (np.linalg.inv(_camera_transform(np.asarray(joints, float), model)) @
              np.column_stack((points_base, np.ones(len(points_base)))).T).T[:, :3]
    if np.any(camera[:, 2] <= 1):
        return None
    xy = camera[:, :2] / camera[:, 2, None]
    radius2 = np.sum(xy * xy, axis=1)
    distortion = model["dist_coeffs"]
    scale = 1 + distortion[0] * radius2 + distortion[1] * radius2 ** 2
    k = np.asarray(model["camera_matrix"], float)
    return xy * scale[:, None] * [k[0, 0], k[1, 1]] + [k[0, 2], k[1, 2]]


def projected_cube_bbox(center_xy, joints, *, yaw_deg=0.0,
                        model_path=MODEL_PATH, carried_component=None):
    model = json.loads(Path(model_path).read_text(encoding="utf-8"))
    if carried_component is None:
        x, y = np.asarray(center_xy, float)
        angle = np.radians(yaw_deg)
        rotation = np.array([[np.cos(angle), -np.sin(angle)],
                             [np.sin(angle), np.cos(angle)]])
        board_points = np.array([
            [*(rotation @ [dx, dy] + [x, y]), z]
            for dx in (-12.5, 12.5) for dy in (-12.5, 12.5)
            for z in (-25.0, 0.0)])
        board = np.asarray(model["T_base_board"], float)
        points_base = (board @ np.column_stack((board_points, np.ones(8))).T).T[:, :3]
    else:
        component = carried_component
        center = np.asarray(component["center_mm"], float)
        rotation = np.asarray(component.get("rotation_matrix", np.eye(3)), float)
        half = np.asarray(component["half_size_mm"], float)
        points_tcp = np.array([
            center + rotation @ np.array([x, y, z])
            for x in (-half[0], half[0]) for y in (-half[1], half[1])
            for z in (-half[2], half[2])])
        tcp = np.asarray(forward_kinematics(joints)["T_base_tcp"], float)
        points_base = (tcp @ np.column_stack((points_tcp, np.ones(8))).T).T[:, :3]
    pixels = _project(points_base, joints, model)
    if pixels is None or not np.isfinite(pixels).all():
        return None
    low, high = pixels.min(axis=0), pixels.max(axis=0)
    return [float(low[0]), float(low[1]), float(high[0]), float(high[1])]


def view_evidence(center_xy, color, joints, *, yaw_deg=0.0,
                  carried_component=None, occluding_components=(),
                  obstructing_centers=()):
    """Require the entire expected cube to be away from ROI and robot masks."""
    bounds = TABLETOP_BOUNDS_BOARD_MM
    x, y = np.asarray(center_xy, float)
    if not (bounds[0] + 18 <= x <= bounds[1] - 18 and
            bounds[2] + 18 <= y <= bounds[3] - 18):
        return {"usable": False, "reason": "目标太靠近桌面扩展边界"}
    bbox = projected_cube_bbox(center_xy, joints, yaw_deg=yaw_deg)
    if bbox is None:
        return {"usable": False, "reason": "目标位于相机后方"}
    try:
        config = runpy.run_path(str(DETECTOR_CONFIG))
    except (OSError, KeyError, ValueError) as error:
        return {"usable": False, "reason": "检测 ROI 配置不可用：%s" % error}
    skin = color == "SKIN"
    region = config["SKIN_DETECTION_ROI" if skin else "DETECTION_ROI"]
    border = config["SKIN_ROI_BORDER_MARGIN" if skin else "ROI_BORDER_MARGIN"]
    inset = border + 7
    left, top = region[0] + inset, region[1] + inset
    right, bottom = region[0] + region[2] - inset, region[1] + region[3] - inset
    margin = min(bbox[0] - left, bbox[1] - top, right - bbox[2], bottom - bbox[3])
    if margin < 0:
        return {"usable": False, "reason": "预计轮廓未完整进入检测区域",
                "projected_bbox_xyxy": bbox, "roi_margin_px": float(margin)}
    masks = list(config["ROBOT_EXCLUDE_REGIONS"])
    if skin:
        masks += list(config["SKIN_EXCLUDE_REGIONS"])
    for mx, my, mw, mh in masks:
        if min(bbox[2], mx + mw) > max(bbox[0], mx) and \
                min(bbox[3], my + mh) > max(bbox[1], my):
            return {"usable": False, "reason": "目标与机械臂视觉遮挡区重叠",
                    "projected_bbox_xyxy": bbox}
    if carried_component is not None:
        carried = projected_cube_bbox(center_xy, joints,
                                      carried_component=carried_component)
        if carried is None or (min(bbox[2], carried[2]) > max(bbox[0], carried[0]) and
                               min(bbox[3], carried[3]) > max(bbox[1], carried[1])):
            return {"usable": False, "reason": "夹持区可能遮挡目标位置",
                    "projected_bbox_xyxy": bbox, "carried_bbox_xyxy": carried}
    for component in occluding_components:
        projected = projected_cube_bbox(center_xy, joints,
                                        carried_component=component)
        if projected is None or (
                min(bbox[2] + 8, projected[2]) > max(bbox[0] - 8, projected[0]) and
                min(bbox[3] + 8, projected[3]) > max(bbox[1] - 8, projected[1])):
            return {"usable": False, "reason": "夹爪指可能遮挡原位置",
                    "projected_bbox_xyxy": bbox}
    for other_xy in obstructing_centers:
        other = projected_cube_bbox(other_xy, joints)
        if other is None or (min(bbox[2], other[2]) > max(bbox[0], other[0]) and
                             min(bbox[3], other[3]) > max(bbox[1], other[1])):
            return {"usable": False, "reason": "其他物块可能遮挡复查区域",
                    "projected_bbox_xyxy": bbox}
    return {"usable": True, "projected_bbox_xyxy": bbox,
            "roi_margin_px": float(margin)}


def _overlaps_expected_region(box, projected_bbox, margin_px=8.0):
    """Whether an xywh detector box could belong to the projected target."""
    if not isinstance(box, (list, tuple)) or len(box) != 4:
        return None
    try:
        x, y, width, height = (float(value) for value in box)
    except (TypeError, ValueError):
        return None
    if not np.isfinite([x, y, width, height]).all() or width <= 0 or height <= 0:
        return None
    left, top, right, bottom = projected_bbox
    return bool(x + width >= left - margin_px and x <= right + margin_px and
                y + height >= top - margin_px and y <= bottom + margin_px)


def _overlap_fraction(box, region):
    """Fraction of a detector xywh box inside a projected xyxy region."""
    if not isinstance(box, (list, tuple)) or len(box) != 4 or region is None:
        return 0.0
    try:
        x, y, width, height = (float(value) for value in box)
        left, top, right, bottom = (float(value) for value in region)
    except (TypeError, ValueError):
        return 0.0
    if (not np.isfinite([x, y, width, height, left, top, right, bottom]).all()
            or width <= 0 or height <= 0 or right <= left or bottom <= top):
        return 0.0
    overlap_w = max(0.0, min(x + width, right) - max(x, left))
    overlap_h = max(0.0, min(y + height, bottom) - max(y, top))
    return overlap_w * overlap_h / (width * height)


def classify_region_samples(samples, color, expected_xy, joints, *,
                            projected_bbox_xyxy=None, held_bbox_xyxy=None):
    """Return present/absent/unknown from distinct fresh frames and cube fits.

    ``held_bbox_xyxy`` is where a cube held in the closed gripper projects in
    this view.  A same-color blob there and away from the expected source
    region is counted as held, not as a cube left elsewhere.
    """
    if len(samples) < REQUIRED_FRAMES:
        return {"state": "unknown", "reason": "有效新帧不足", "frames": len(samples)}
    sequences = [frame.get("frame_seq") for frame in samples]
    if any(sequence is None for sequence in sequences) or len(set(sequences)) != len(samples):
        return {"state": "unknown", "reason": "复查画面帧序号缺失或重复",
                "frames": len(samples)}
    present = 0
    ambiguous = 0
    ignored_elsewhere = 0
    held_frames = 0
    stale_only = 0          # 只有夹持区沿用旧框的帧：夹稳（下面 held_stable）才忽略，否则算不确定
    held_streak = 0
    max_held_streak = 0
    held_centers = []
    held_track_ids = set()
    positions = []
    seen_detection_frames = set()
    for frame in samples:
        if frame.get("state") != "RUNNING":
            return {"state": "unknown", "reason": "视觉服务未持续运行",
                    "frames": len(samples)}
        found = False
        uncertain = False
        elsewhere = False
        held = False
        stale_held = False
        for item in frame.get("detections", ()):
            if item.get("color") != color:
                continue
            box = item.get("bounding_box")
            if projected_bbox_xyxy is not None:
                # The gripped cube can touch the projected source box by a
                # few pixels. A boolean intersection mislabels that cube as
                # an uncertain source observation. Require strong evidence
                # in the held region and negligible source overlap instead.
                source_fraction = _overlap_fraction(box, projected_bbox_xyxy)
                held_fraction = _overlap_fraction(box, held_bbox_xyxy)
                held_area_ratio = 0.0
                if held_fraction and held_bbox_xyxy is not None:
                    held_area_ratio = (float(box[2]) * float(box[3]) /
                                       ((held_bbox_xyxy[2] - held_bbox_xyxy[0]) *
                                        (held_bbox_xyxy[3] - held_bbox_xyxy[1])))
                # A cube clipped by the image bottom can expose only about
                # one third of its projected silhouette; accept that smaller
                # area only when it is completely clear of the source and
                # almost entirely inside the held region.
                held_size_ok = (.45 <= held_area_ratio <= 1.8 or
                                (source_fraction == 0 and held_fraction >= .9
                                 and .25 <= held_area_ratio <= 1.8))
                in_held_region = (held_bbox_xyxy is not None and source_fraction <= .08 and
                                  held_fraction >= .60 and held_size_ok)
                # 夹住的方块下沿常贴着画面底边：检测器标为不完整，跟踪在 RECOVER（看到）与 LOST（沿用旧框）
                # 之间来回跳、进不了 TRACK（10-22 实机 20 号格：6 帧都在夹持区、位置差 ±1 px，却判“同色物体
                # 在别处”而停止搬运）。夹持区里新鲜的 RECOVER 也算夹住；沿用旧框的帧既不算夹住也不算别处。
                if (in_held_region and item.get("fresh") is True and
                        item.get("quality_verified") is True and
                        item.get("stable_state") in ("TRACK", "OCCLUDED", "RECOVER")):
                    x, y, width, height = (float(value) for value in box)
                    held_centers.append((x + width / 2, y + height / 2))
                    if item.get("track_id") is not None:
                        held_track_ids.add(item["track_id"])
                    held = True
                    continue
                if in_held_region and item.get("fresh") is not True:
                    stale_held = True
                    continue
                overlaps = _overlaps_expected_region(box, projected_bbox_xyxy)
                if overlaps is False:
                    elsewhere = True
                    continue
            if not isinstance(box, (list, tuple)) or len(box) != 4:
                uncertain = True
                continue
            if (item.get("fresh") is not True or
                    item.get("is_partial") is True or
                    item.get("stable_state") != "TRACK" or
                    item.get("quality_verified") is not True):
                uncertain = True
                continue
            try:
                fit = fit_cube(item, joints, allow_adjacent_tabletop=True)
            except (CubeLocalizationError, ValueError):
                uncertain = True
                continue
            xy = np.asarray(fit["board_top_center_mm"][:2], float)
            if np.linalg.norm(xy - expected_xy) <= POSITION_TOLERANCE_MM:
                detection_frame = item.get("frame_seq")
                if detection_frame is None:
                    detection_frame = frame.get("frame_seq")
                if detection_frame not in seen_detection_frames:
                    seen_detection_frames.add(detection_frame)
                    found = True
                    positions.append(xy.tolist())
            elif projected_bbox_xyxy is not None:
                # A blob inside the expected image region with inconsistent
                # board geometry cannot establish that the region is empty.
                uncertain = True
        present += int(found)
        ambiguous += int(uncertain and not found)
        ignored_elsewhere += int(elsewhere and not found and not uncertain)
        held_frames += int(held)
        stale_only += int(stale_held and not (held or found or uncertain or elsewhere))
        held_streak = held_streak + 1 if held else 0
        max_held_streak = max(max_held_streak, held_streak)
    # 夹持稳定：连续 4 帧新鲜检测；或每帧都在夹持区（新鲜或沿用旧框）且至少 3 帧新鲜。
    # 中间有一帧完全没看到方块就不算。另需同一条轨迹、中心变化 ≤ 8 px。
    held_stable = ((max_held_streak >= 4 or
                    (held_frames >= 3 and held_frames + stale_only == len(samples))) and
                   len(held_track_ids) <= 1 and
                   held_centers and
                   max(point[0] for point in held_centers) -
                   min(point[0] for point in held_centers) <= 8 and
                   max(point[1] for point in held_centers) -
                   min(point[1] for point in held_centers) <= 8)
    if not held_stable:
        ambiguous += stale_only
    if present >= 3:
        state, reason = "present", "至少三帧完整方块位于目标区域"
    elif present == 0 and ambiguous == 0 and ignored_elsewhere == 0 and (
            held_frames == 0 or held_stable):
        state, reason = "absent", "六帧中目标区域无对应完整方块"
        if held_frames:
            reason += "；夹持区 %d 帧可见同色物块" % held_frames
    elif present == 0 and ignored_elsewhere:
        state, reason = "unknown", "同色物体仍可见但与预测位置不符，无法确认原位已空"
    elif held_frames and not held_stable:
        state, reason = "unknown", "夹持区观测帧数、轨迹或位置不连续"
    else:
        state, reason = "unknown", "检测不连续或轮廓不完整"
    return {"state": state, "reason": reason, "frames": len(samples),
            "present_frames": present, "ambiguous_frames": ambiguous,
            "same_color_elsewhere_frames": ignored_elsewhere,
            "held_cube_frames": held_frames,
            "held_consecutive_frames": max_held_streak,
            "held_track_ids": sorted(held_track_ids),
            "held_center_span_px": ([max(point[i] for point in held_centers) -
                                     min(point[i] for point in held_centers)
                                     for i in (0, 1)] if held_centers else []),
            "fitted_board_xy_mm": positions}


def classify_receiver_samples(samples, color, roi_xyxy, *, region_name="接收盒",
                              require_complete=False):
    """Detect color occupancy of a fixed image region at one camera pose.

    The receiver is outside the board model, so only image-space occupancy is
    checked. A caller must compare an empty baseline and a post-release view
    captured at the same stationary joints.
    """
    if len(samples) < REQUIRED_FRAMES:
        return {"state": "unknown", "reason": "%s有效新帧不足" % region_name,
                "frames": len(samples)}
    if len({frame.get("frame_seq") for frame in samples}) != len(samples):
        return {"state": "unknown", "reason": "%s画面帧序号重复" % region_name,
                "frames": len(samples)}
    roi = np.asarray(roi_xyxy, float)
    if (roi.shape != (4,) or not np.isfinite(roi).all() or
            roi[0] >= roi[2] or roi[1] >= roi[3]):
        raise ValueError("%s图像区域无效" % region_name)
    present, ambiguous, centers = 0, 0, []
    seen_detection_frames = set()
    for frame in samples:
        if frame.get("state") != "RUNNING":
            return {"state": "unknown", "reason": "%s复查时视觉未持续运行" % region_name,
                    "frames": len(samples)}
        seen = False
        uncertain = False
        for item in frame.get("detections", ()):
            if item.get("color") != color:
                continue
            box = item.get("bounding_box")
            overlaps = _overlaps_expected_region(box, roi, margin_px=0)
            if overlaps is False:
                continue
            if overlaps is None:
                uncertain = True
                continue
            x, y, width, height = (float(value) for value in box)
            cx, cy = x + width / 2, y + height / 2
            if not (roi[0] <= cx <= roi[2] and roi[1] <= cy <= roi[3]):
                uncertain = True
                continue
            if require_complete and (
                    item.get("is_partial") is not False or
                    item.get("stable_state") != "TRACK" or
                    item.get("quality_verified") is not True or
                    x <= 0 or y <= 0 or x + width >= 400 or y + height >= 240):
                uncertain = True
                continue
            detection_frame = item.get("frame_seq")
            if detection_frame is None:
                detection_frame = frame.get("frame_seq")
            if (item.get("fresh") is not True or width * height < 100 or
                    detection_frame in seen_detection_frames):
                uncertain = True
                continue
            seen_detection_frames.add(detection_frame)
            seen = True
            if not any(center[0] == frame.get("frame_seq") for center in centers):
                centers.append([frame.get("frame_seq"), cx, cy])
        present += int(seen)
        ambiguous += int(uncertain and not seen)
    stable_present = 0
    if centers:
        points = np.asarray([center[1:] for center in centers], float)
        stable_present = int(np.sum(np.linalg.norm(
            points - np.median(points, axis=0), axis=1) <= 20.0))
    if stable_present >= 3:
        # A static colored mark in the box may be stable, but the empty
        # baseline rules that out before a release is credited.
        state, reason = "present", "%s至少三帧出现目标颜色" % region_name
    elif present == 0 and ambiguous == 0:
        state, reason = "absent", "%s六帧未见目标颜色" % region_name
    else:
        state, reason = "unknown", "%s目标颜色不连续或检测不完整" % region_name
    return {"state": state, "reason": reason, "frames": len(samples),
            "present_frames": present, "ambiguous_frames": ambiguous,
            "stable_present_frames": stable_present,
            "centers_px": [center[1:] for center in centers]}


def classify_release_transition(before, after, color):
    """Confirm that the observed cube left its pre-release image position.

    A dropped cube may remain visible inside the broad gripper ROI, especially
    near the lower image edge. Compare its actual pre-release position and
    apparent size against all detections after opening the gripper.
    """
    if before.get("state") != "present":
        return {"state": "unknown", "reason": "松爪前未确认夹持区有物块"}
    if after.get("state") == "absent":
        return {"state": "success", "reason": "松爪后夹持区目标颜色消失"}
    samples = after.get("sample_detections") or []
    centers = np.asarray(before.get("centers_px", []), float)
    previous = before.get("sample_detections") or []
    if (len(samples) < REQUIRED_FRAMES or
            len({item.get("frame_seq") for item in samples}) != len(samples) or
            centers.ndim != 2 or centers.shape[1] != 2 or
            len(centers) < 3 or not previous):
        return {"state": "unknown", "reason": "缺少连续的松爪前后视觉轨迹"}
    anchor = np.median(centers, axis=0)
    prior_sizes = []
    for sample in previous:
        for item in sample.get("detections", []):
            if item.get("color") != color:
                continue
            box = item.get("bounding_box")
            if not isinstance(box, (list, tuple)) or len(box) != 4:
                continue
            try:
                x, y, width, height = (float(value) for value in box)
            except (TypeError, ValueError):
                continue
            if (width > 0 and height > 0 and
                    np.linalg.norm([x + width / 2 - anchor[0],
                                    y + height / 2 - anchor[1]]) <= 20):
                prior_sizes.append([width, height])
    if len(prior_sizes) < 3:
        return {"state": "unknown", "reason": "松爪前物块尺寸证据不足"}
    size = np.median(np.asarray(prior_sizes, float), axis=0)
    held_like_frames = 0
    for sample in samples:
        held_like = False
        for item in sample.get("detections", []):
            if item.get("color") != color:
                continue
            box = item.get("bounding_box")
            if not isinstance(box, (list, tuple)) or len(box) != 4:
                return {"state": "unknown", "reason": "松爪后存在无法定位的同色检测"}
            try:
                x, y, width, height = (float(value) for value in box)
            except (TypeError, ValueError):
                return {"state": "unknown", "reason": "松爪后检测框无效"}
            if width <= 0 or height <= 0:
                return {"state": "unknown", "reason": "松爪后检测框无效"}
            displacement = np.linalg.norm([x + width / 2 - anchor[0],
                                           y + height / 2 - anchor[1]])
            scale = np.asarray([width, height]) / size
            if displacement <= 35 and np.all((scale >= .7) & (scale <= 1.5)):
                held_like = True
        held_like_frames += int(held_like)
    if held_like_frames:
        return {"state": "unknown", "reason": "松爪后仍有物块位于原夹持位置",
                "held_like_frames": held_like_frames}
    return {"state": "success", "reason": "物块已离开松爪前的图像位置",
            "held_like_frames": 0, "prior_center_px": anchor.tolist(),
            "prior_size_px": size.tolist()}
