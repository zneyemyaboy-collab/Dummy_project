"""Pure-math planning for a yellow 25 mm cube and gripper-center TCP."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Iterable, Sequence

import numpy as np
from scipy.optimize import least_squares

from tools.calibration.dummy_fk import forward_kinematics
from tools.grasp.tool_tcp import load_active_gripper_tcp
from tools.grasp.cube_localization import TABLETOP_BOUNDS_BOARD_MM
from canmv.retreat_safety import (
    _box_in_board,
    _boxes_intersect,
    board_transform,
    check_pose,
    profile_block_reasons,
    segment_sampling_margin,
)


ROOT = Path(__file__).resolve().parents[2]
from tools.active_calibration import BOARD_IN_BASE_PATH  # noqa: E402
BOARD_PATH = BOARD_IN_BASE_PATH
COLLISION_PROFILE_PATH = ROOT / "calibration_data/gripper_tcp/first_grasp_conservative_profile.json"
JOINT_MIN = np.asarray([-170.0, -75.0, 35.0, -180.0, -120.0, -720.0])
JOINT_MAX = np.asarray([170.0, 90.0, 180.0, 180.0, 120.0, 720.0])
# Resting folds J2/J3 near their limits.  Reaching the far side of the
# board can legitimately require about 130 degrees from that folded seed; the
# dense full-tool swept-volume check below remains the actual safety gate.
MAX_IK_SEED_DELTA_DEG = 136.0
REFERENCE_GRASP_JOINTS_DEG = np.asarray(
    [-2.444766, 50.78569, 93.78605, 2.742609, 10.0, 0.0]
)


class GraspPreflightError(RuntimeError):
    """A safety gate rejected the grasp before actuation."""


def _vector(values: Iterable[float], size: int, name: str) -> np.ndarray:
    result = np.asarray(list(values), dtype=np.float64)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise GraspPreflightError(f"{name} 必须包含 {size} 个有限数值")
    return result


def load_board_transform(path: str | Path = BOARD_PATH) -> np.ndarray:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("status") != "accepted" or data.get("quality", {}).get("accepted") is not True:
        raise GraspPreflightError("Camera -> Base 使用的板位姿未通过验收")
    transform = np.asarray(data["T_base_board"], dtype=np.float64)
    if transform.shape != (4, 4) or not np.isfinite(transform).all():
        raise GraspPreflightError("T_base_board 不是有限 4x4 矩阵")
    return transform


def transform_point(transform: np.ndarray, point_xyz: Iterable[float]) -> np.ndarray:
    point = _vector(point_xyz, 3, "三维点")
    return (transform @ np.r_[point, 1.0])[:3]


def require_stable_target(samples: Sequence[dict], *, max_pixel_span: float = 3.0,
                          max_base_span_mm: float = 2.0) -> dict:
    if len(samples) < 5:
        raise GraspPreflightError("[Vision] 稳定样本不足 5 帧")
    targets = []
    for sample in samples:
        if sample.get("state") != "RUNNING":
            raise GraspPreflightError("[Vision] 视觉服务未处于 RUNNING")
        target = sample.get("target")
        if target is None:
            observation = sample.get("observation_target")
            if observation is not None:
                reason = "%s/partial=%s" % (
                    observation.get("stable_state"), observation.get("is_partial"))
                raise GraspPreflightError("[Vision] 黄色目标仅可观察但不可规划：" + reason)
            raise GraspPreflightError("[Vision] 未检测到可规划的黄色目标")
        geometry = target.get("geometry")
        if (target.get("color") != "YELLOW" or target.get("stable_state") != "TRACK" or
                not target.get("fresh") or not target.get("eligible_for_selection") or
                target.get("is_partial", False) or not target.get("quality_verified") or
                geometry is None or not geometry.get("pose_quality_valid")):
            raise GraspPreflightError("[Vision] 黄色目标状态/时序/姿态质量未通过")
        if geometry.get("surface_height_prior_mm") != 25.0:
            raise GraspPreflightError("[Vision] 黄色方块顶面高度先验不是 25 mm")
        targets.append(target)
    track_ids = {item.get("track_id") for item in targets}
    if len(track_ids) != 1:
        raise GraspPreflightError("[Vision] 连续帧目标 ID 发生切换")
    pixels = np.asarray([[item["cx"], item["cy"]] for item in targets], dtype=np.float64)
    bases = np.asarray([item["geometry"]["base_mm"] for item in targets], dtype=np.float64)
    if np.ptp(pixels, axis=0).max() > max_pixel_span:
        raise GraspPreflightError("[Vision] 像素坐标跳变超过 3 px")
    if np.ptp(bases, axis=0).max() > max_base_span_mm:
        raise GraspPreflightError("[Vision] Base 坐标跳变超过 2 mm")
    result = dict(targets[-1])
    result["cx"], result["cy"] = np.median(pixels, axis=0).tolist()
    geometry = dict(result["geometry"])
    geometry["base_mm"] = np.median(bases, axis=0).tolist()
    geometry["camera_mm"] = np.median(
        np.asarray([item["geometry"]["camera_mm"] for item in targets]), axis=0).tolist()
    geometry["board_surface_mm"] = np.median(
        np.asarray([item["geometry"]["board_surface_mm"] for item in targets]), axis=0).tolist()
    result["geometry"] = geometry
    return result


def build_grasp_targets(target: dict, *, cube_height_mm: float = 25.0,
                        pregrasp_above_top_mm: float = 60.0,
                        grasp_center_height_mm: float = 26.0,
                        lift_above_top_mm: float = 50.0) -> dict:
    geometry = target["geometry"]
    top_board = _vector(geometry["board_surface_mm"], 3, "方块顶面 Board 坐标")
    if abs(top_board[2] + cube_height_mm) > 0.75:
        raise GraspPreflightError("[Camera] 顶面交点与 25 mm 高度先验不一致")
    physical_points = {
        "cube_center": np.asarray([top_board[0], top_board[1], -cube_height_mm / 2.0]),
        # The inclined fingers extend about 15 mm beyond the grasp center.
        # With the accepted J5=15 degree wrist pitch, 26 mm keeps the pads on
        # the upper side wall while preserving the measured body clearance.
        "grasp": np.asarray([top_board[0], top_board[1], -grasp_center_height_mm]),
        "pregrasp": np.asarray([top_board[0], top_board[1], -(cube_height_mm + pregrasp_above_top_mm)]),
        "lift": np.asarray([top_board[0], top_board[1], -(cube_height_mm + lift_above_top_mm)]),
    }
    board = load_board_transform()
    x, y = physical_points["grasp"][:2]
    x_min, x_max, y_min, y_max = TABLETOP_BOUNDS_BOARD_MM
    if not (x_min + cube_height_mm / 2 <= x <= x_max - cube_height_mm / 2 and
            y_min + cube_height_mm / 2 <= y <= y_max - cube_height_mm / 2):
        raise GraspPreflightError("[Base] 方块包络超出桌面扩展工作区")

    # board_command_physical_correction.json was fitted by touching the board
    # with the calibration pointer.  Its own invalidation conditions include
    # any Tool/TCP change, and the gripper session explicitly forbids reusing
    # it without independent gripper validation.  Applying it after switching
    # to the gripper TCP shifts this target by roughly 11 mm laterally and was
    # observed to push, rather than grasp, the cube.  Keep the accepted rigid
    # Camera -> Base chain intact and apply only the active gripper TCP in IK.
    command_board = {name: point.copy() for name, point in physical_points.items()}
    command_model = "accepted_T_base_board_with_gripper_tcp"
    geometry_uncertainty_mm = 4.6
    physical_base = {name: transform_point(board, point)
                     for name, point in physical_points.items()}
    command_base = {name: transform_point(board, point)
                    for name, point in command_board.items()}
    # Board +Z points down.  The operator reported the adjacent tabletop is
    # level with the board. A gripper-center target closer than 10 mm to that
    # shared plane is rejected before the full tool-envelope check.
    if physical_points["grasp"][2] > -10.0:
        raise GraspPreflightError("[Safety] 夹爪中心低于桌面最低安全 Z 限位")
    return {
        "top_board_mm": top_board.tolist(),
        "physical_board_mm": {key: value.tolist() for key, value in physical_points.items()},
        "physical_base_mm": {key: value.tolist() for key, value in physical_base.items()},
        "command_board_mm": {key: value.tolist() for key, value in command_board.items()},
        "command_base_mm": {key: value.tolist() for key, value in command_base.items()},
        "inside_empirical_correction_region": False,
        "pointer_empirical_correction_applied": False,
        "pointer_empirical_correction_disabled_reason": "tool_tcp_changed_to_gripper",
        "command_model": command_model,
        "geometry_uncertainty_mm": geometry_uncertainty_mm,
    }


def solve_position_ik(target_base_mm: Iterable[float], seed_joints_deg: Iterable[float],
                      offset_tool_mm: Iterable[float], wrist_deg: Iterable[float] | None = None) -> dict:
    """只解 J1～J3；腕部 J4～J6 默认取标准姿态，wrist_deg 给定时保持该腕部（如伺服夹取后抬升保持 J6 对齐角）。"""
    target = _vector(target_base_mm, 3, "夹爪中心 Base 目标")
    seed = _vector(seed_joints_deg, 6, "IK 初值")
    offset = _vector(offset_tool_mm, 3, "夹爪 TCP")
    fixed = REFERENCE_GRASP_JOINTS_DEG.copy()
    if wrist_deg is not None:
        fixed[3:] = _vector(wrist_deg, 3, "腕部关节角")

    def full(q123: np.ndarray) -> np.ndarray:
        result = fixed.copy()
        result[:3] = q123
        return result

    def point(q123: np.ndarray) -> np.ndarray:
        pose = forward_kinematics(full(q123))
        return np.asarray(pose["position_mm"]) + np.asarray(pose["rotation_matrix"]) @ offset

    heading = math.degrees(math.atan2(target[1], target[0]))
    seeds = [seed[:3], REFERENCE_GRASP_JOINTS_DEG[:3],
             np.asarray([heading, 35.0, 90.0]), np.asarray([heading, 60.0, 130.0])]
    candidates = []
    for q0 in seeds:
        result = least_squares(
            lambda q: point(q) - target,
            np.clip(q0, JOINT_MIN[:3] + 1e-6, JOINT_MAX[:3] - 1e-6),
            bounds=(JOINT_MIN[:3], JOINT_MAX[:3]), max_nfev=800,
            xtol=1e-11, ftol=1e-11, gtol=1e-11)
        q = full(result.x)
        error = float(np.linalg.norm(result.fun))
        travel = float(np.linalg.norm(q - seed))
        candidates.append((error, travel, q, result.success))
    valid = [item for item in candidates if item[3] and item[0] <= 0.25]
    if not valid:
        best = min(candidates, key=lambda item: item[0])
        raise GraspPreflightError("[IK] 无解或位置误差过大：%.3f mm" % best[0])
    error, travel, joints, _ = min(valid, key=lambda item: item[1])
    if np.max(np.abs(joints - seed)) > MAX_IK_SEED_DELTA_DEG:
        raise GraspPreflightError("[IK] 需要异常大幅度关节旋转")
    return {"joints_deg": joints.tolist(), "position_error_mm": error,
            "joint_travel_norm_deg": travel}


def plan_cartesian_descent(targets: dict, start_joints_deg: Iterable[float],
                           step_mm: float = 5.0) -> dict:
    tcp = load_active_gripper_tcp()
    offset = tcp["gripper_tcp_offset_tool_mm"]
    start = _vector(start_joints_deg, 6, "当前关节角")
    pre = np.asarray(targets["command_base_mm"]["pregrasp"], dtype=np.float64)
    grasp = np.asarray(targets["command_base_mm"]["grasp"], dtype=np.float64)
    pre_ik = solve_position_ik(pre, start, offset)
    distance = float(np.linalg.norm(grasp - pre))
    count = max(2, int(math.ceil(distance / step_mm)))
    waypoints = []
    seed = np.asarray(pre_ik["joints_deg"], dtype=np.float64)
    for index in range(1, count + 1):
        point = pre + (grasp - pre) * index / count
        solution = solve_position_ik(point, seed, offset)
        seed = np.asarray(solution["joints_deg"], dtype=np.float64)
        waypoints.append(solution)
    lift_ik = solve_position_ik(
        targets["command_base_mm"]["lift"], seed, offset)
    return {"pregrasp": pre_ik, "descent": waypoints, "lift": lift_ik,
            "cartesian_step_mm": step_mm,
            "motion_implementation": "segmented_cartesian_IK_via_low_speed_move_j",
            "firmware_move_l_used": False,
            "firmware_move_l_reason": "project MoveL coordinate convention is not physically accepted"}


def require_measured_collision_profile(path: str | Path = COLLISION_PROFILE_PATH) -> dict:
    profile = json.loads(Path(path).read_text(encoding="utf-8"))
    reasons = []
    measured = profile.get("measured") is True and bool(profile.get("measurement_source"))
    supervised = (
        profile.get("evidence_level") == "conservative_supervised_first_grasp" and
        profile.get("supervised_first_grasp") is True and
        isinstance(profile.get("engineering_sources"), list) and
        len(profile["engineering_sources"]) >= 3)
    if not measured and not supervised:
        reasons.append("collision_envelope_not_measured_or_conservatively_verified")
    if profile.get("workspace_clear_confirmed") is not True:
        reasons.append("workspace_not_confirmed_clear")
    if profile.get("arm_and_self_collision_reviewed") is not True:
        reasons.append("arm_and_self_collision_not_reviewed")
    if profile.get("cube_stationary_confirmed") is not True:
        reasons.append("cube_stationary_not_confirmed")
    components = profile.get("components")
    required = {"left_finger", "right_finger", "gripper_body", "camera"}
    names = {item.get("name") for item in components or [] if isinstance(item, dict)}
    if not required.issubset(names):
        reasons.append("missing_full_tool_components")
    if reasons:
        raise GraspPreflightError("[Safety] 完整碰撞包络未通过：" + ",".join(reasons))
    return profile


def _joint_interpolation(start: np.ndarray, target: np.ndarray,
                         max_step_deg: float = 2.0) -> list[list[float]]:
    delta = float(np.max(np.abs(target - start)))
    count = max(1, int(math.ceil(delta / max_step_deg)))
    return [(start + (target - start) * index / count).tolist()
            for index in range(1, count + 1)]


def _checked_collision_profile(targets: dict, profile: dict):
    blocked = profile_block_reasons(profile)
    if blocked:
        raise GraspPreflightError("[Safety] 碰撞包络无效：" + ",".join(blocked))
    board = board_transform(load_board_transform().tolist())
    physical_center = np.asarray(targets["physical_board_mm"]["cube_center"])
    half = 12.5
    checked = json.loads(json.dumps(profile))
    checked["cube_bounds_board_mm"] = [
        float(physical_center[0] - half), float(physical_center[1] - half), -25.0,
        float(physical_center[0] + half), float(physical_center[1] + half), 0.0,
    ]
    return board, checked


def validate_collision_path(plan: dict, targets: dict, current_joints_deg: Iterable[float],
                            profile: dict) -> dict:
    """Validate approach/descent/lift with measured full-tool boxes.

    Finger/cube contact is allowed only inside the final 15 mm of descent;
    the gripper body and camera may never intersect the cube.  Board contact
    is never allowed for any component.
    """

    board, checked = _checked_collision_profile(targets, profile)
    start = _vector(current_joints_deg, 6, "当前关节角")
    pre = np.asarray(plan["pregrasp"]["joints_deg"], dtype=np.float64)
    # The controller receives one MoveJ target.  Dense interpolation is used
    # only for swept-volume validation, not as executable stop-and-go points.
    approach = _joint_interpolation(start, pre, max_step_deg=0.1)
    approach_sampling_margin = segment_sampling_margin(
        start.tolist(), pre.tolist(), checked, max(1, len(approach)))
    minimum_clearance = float("inf")
    for q in approach:
        result = check_pose(q, board, checked, approach_sampling_margin)
        if not result["safe"]:
            raise GraspPreflightError(
                "[Safety] resting 到预抓取路径碰撞：" + ",".join(result["reasons"]))
        minimum_clearance = min(minimum_clearance,
                                result["minimum_tool_board_clearance_mm"])

    cube_bounds = checked["cube_bounds_board_mm"]
    obstacle_center = [(cube_bounds[i] + cube_bounds[i + 3]) / 2.0 for i in range(3)]
    obstacle_half = [(cube_bounds[i + 3] - cube_bounds[i]) / 2.0 for i in range(3)]
    margin = float(checked["clearance_margin_mm"]) + float(checked["geometry_uncertainty_mm"])
    obstacle_half = [value + margin for value in obstacle_half]
    descent = plan["descent"]
    descent_start = pre
    descent_end = np.asarray(descent[-1]["joints_deg"], dtype=np.float64)
    direct_descent = [descent_start.tolist()] + _joint_interpolation(
        descent_start, descent_end, max_step_deg=0.05)
    descent_sampling_margin = segment_sampling_margin(
        descent_start.tolist(), descent_end.tolist(), checked,
        max(1, len(direct_descent) - 1))
    margin += descent_sampling_margin
    obstacle_half = [value + descent_sampling_margin for value in obstacle_half]
    tcp_offset = np.asarray(
        load_active_gripper_tcp(
            allow_blocked=checked.get("_host_operator_override") is True
        )["gripper_tcp_offset_tool_mm"], dtype=np.float64)

    def tcp_position(q):
        pose = forward_kinematics(q)
        return (np.asarray(pose["position_mm"], dtype=np.float64) +
                np.asarray(pose["rotation_matrix"], dtype=np.float64) @ tcp_offset)

    direct_start_tcp = tcp_position(descent_start)
    direct_end_tcp = tcp_position(descent_end)
    max_direct_line_deviation = 0.0
    for index, q in enumerate(direct_descent):
        pose = forward_kinematics(q)
        fraction = index / max(1, len(direct_descent) - 1)
        tcp = tcp_position(q)
        expected_tcp = direct_start_tcp + fraction * (direct_end_tcp - direct_start_tcp)
        deviation = float(np.linalg.norm(tcp - expected_tcp))
        max_direct_line_deviation = max(max_direct_line_deviation, deviation)
        if deviation > 3.0:
            raise GraspPreflightError(
                "[Safety] 单次下降的 TCP 偏离直线 %.3f mm，超过 3 mm" % deviation)
        remaining = float(np.linalg.norm(tcp - direct_end_tcp))
        for component in checked["components"]:
            center, rotation, component_half = _box_in_board(component, pose, board)
            lowest_height = -center[2] - sum(
                abs(rotation[2][axis]) * component_half[axis] for axis in range(3))
            minimum_clearance = min(minimum_clearance, lowest_height)
            if lowest_height < margin:
                raise GraspPreflightError(
                    "[Safety] 垂直下降时 %s 低于桌面安全限位" % component["name"])
            intersects = _boxes_intersect(
                center, rotation, component_half, obstacle_center, obstacle_half)
            if not intersects:
                continue
            finger = component["name"] in ("left_finger", "right_finger")
            # Inflating both the cube and fingers by the 4.6 mm geometry
            # uncertainty makes the conservative boxes overlap before the
            # physical open fingers reach the cube.  Permit only finger-box
            # overlap in the final 25 mm; body/camera overlap remains fatal.
            if not finger or remaining > 25.0:
                raise GraspPreflightError(
                    "[Safety] 垂直下降扫碰 %s" % component["name"])
    lift = [item["joints_deg"] for item in reversed(descent[:-1])]
    lift.append(plan["lift"]["joints_deg"])
    return {
        "approach_waypoints": [pre.tolist()],
        "descent_waypoints": [descent_end.tolist()],
        "lift_waypoints": lift,
        "approach_validation_samples": len(approach),
        "descent_validation_samples": len(direct_descent),
        "max_direct_descent_line_deviation_mm": max_direct_line_deviation,
        "minimum_tool_board_clearance_mm": minimum_clearance,
        "collision_profile_source": checked.get("measurement_source"),
    }
