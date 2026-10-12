"""Color-selectable host workflow. Import/status/preview never actuate.

Every motion phase is one MoveJ; interpolation only checks the swept volume.
Normal execution requires accepted evidence; explicit operator override is logged.
"""
from __future__ import annotations

import ast
import copy
import hashlib
import json
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

from cli.task_logger import TaskLogger, grasp_stages

from canmv.retreat_safety import (
    _box_in_board, _boxes_intersect, board_transform, check_pose,
    segment_sampling_margin,
)
from tools.calibration.dummy_fk import forward_kinematics
from tools.calibration.execute_joint_path import _remote
from tools.grasp.cube_localization import fit_cube, MODEL_PATH
from tools.grasp.grasp_planner import (
    GraspPreflightError, build_grasp_targets, solve_position_ik,
    require_measured_collision_profile, validate_collision_path,
)
from tools.grasp.tool_tcp import DEFAULT_CONFIG, load_active_gripper_tcp
from tools.upload_canmv_files import enter_friendly_repl

ROOT = Path(__file__).resolve().parents[2]
BOARD_PATH = ROOT / "calibration_data/results/board_in_base_vision_active.json"
PROFILE_PATH = ROOT / "calibration_data/gripper_tcp/first_grasp_conservative_profile.json"
OVERRIDE_PROFILE_PATH = ROOT / "calibration_data/gripper_tcp/operator_override_profile_20261006.json"
RUN_DIR = ROOT / "calibration_data/grasp_runs/cli"
COLORS = ("RED", "BLUE", "SKIN", "YELLOW", "GREEN")
OBSERVATION_POSES = ((-8., -35., 150., 1., 12., 0.), (0., -25., 140., 2.742609, 10., 0.))
JOINT_MIN = np.array([-170., -75., 35., -180., -120., -720.])
JOINT_MAX = np.array([170., 90., 180., 180., 120., 720.])
LARGE_MOVE_LIMITS_DEG = np.array([110., 140., 140., 110., 110., 110.])
RESTING_JOINTS_DEG = np.array([0., -75., 180., 0., 0., 0.])
RESTING_FEEDBACK_TOLERANCE_DEG = .6
RESTING_LIMIT_OVERSHOOT_TOLERANCE_DEG = .25
GRASP_MOTION_SPEED_DEG_S = 25.0
MOVE_ACCEL_PERCENT = 3.0
GRIP_CLOSE_SETTLE_S = 1.0
GRIP_OPEN_SETTLE_S = .5


def require_execution_evidence():
    data = json.loads(DEFAULT_CONFIG.read_text(encoding="utf-8"))
    if (data.get("status") != "active" or
            data.get("safety", {}).get("automatic_motion_forbidden") is not False):
        raise GraspPreflightError("夹爪 TCP 仍标记为碰板后失效，自动抓取未解锁")
    tcp = load_active_gripper_tcp()
    if not np.allclose(tcp["gripper_tcp_offset_tool_mm"], [0, 0, 125], atol=1e-9):
        raise GraspPreflightError("当前流程仅验证过 125 mm 夹爪中心")
    profile = require_measured_collision_profile(PROFILE_PATH)
    if profile.get("measured") is not True:
        raise GraspPreflightError("自动抓取需要实测碰撞包络")
    _require_board_alignment()
    return profile


def _require_board_alignment():
    board = json.loads(BOARD_PATH.read_text(encoding="utf-8"))
    model = json.loads(MODEL_PATH.read_text(encoding="utf-8"))
    if (board.get("status") != "accepted" or
            board.get("quality", {}).get("accepted") is not True or
            not np.allclose(board["T_base_board"], model["T_base_board"], atol=1e-8)):
        raise GraspPreflightError("板坐标和相机模型不一致或未通过验收")


def require_operator_override_evidence():
    """Release only the evidence gate; retain all geometric/runtime checks.

    The copy is marked as mathematically eligible because the generic checker
    requires measured=True. The file on disk remains explicitly unverified.
    """
    tcp = load_active_gripper_tcp(allow_blocked=True)
    if not np.allclose(tcp["gripper_tcp_offset_tool_mm"], [0, 0, 125], atol=1e-9):
        raise GraspPreflightError("操作者放行仅适用于 125 mm 夹爪中心")
    _require_board_alignment()
    profile = json.loads(OVERRIDE_PROFILE_PATH.read_text(encoding="utf-8"))
    if (profile.get("measured") is not False or
            profile.get("evidence_level") != "operator_override_unverified_full_envelope" or
            profile.get("override_scope") !=
            "dummy_cli grasp override <color> <j1> <j2> <j3> <j4> <j5> <j6> only"):
        raise GraspPreflightError("操作者放行配置无效")
    checked = json.loads(json.dumps(profile))
    checked.update(measured=True, measurement_source="operator_override_math_only_unverified",
                   _host_operator_override=True)
    # Reuse the full profile schema validator; no geometry or margin is skipped.
    from canmv.retreat_safety import profile_block_reasons
    reasons = profile_block_reasons(checked)
    if reasons:
        raise GraspPreflightError("操作者放行包络无效：" + ",".join(reasons))
    return checked


def execution_status():
    reasons = []
    try:
        require_execution_evidence()
    except (ValueError, RuntimeError, OSError, KeyError, TypeError) as error:
        reasons.append(str(error))
    try:
        profile = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        if profile.get("measured") is not True:
            reasons.append("碰撞包络尚未实测；两次监督抓取成功不等于全工作区验收")
    except (OSError, ValueError) as error:
        reasons.append("碰撞配置读取失败：%s" % error)
    try:
        require_operator_override_evidence()
        override_allowed, override_reason = True, None
    except (ValueError, RuntimeError, OSError, KeyError, TypeError) as error:
        override_allowed, override_reason = False, str(error)
    return {"execution_allowed": not reasons, "block_reasons": reasons,
            "operator_override_available": override_allowed,
            "operator_override_note": ("全域实物包络尚未验收；仅显式 "
                                       "grasp override <颜色> <J1> <J2> <J3> <J4> <J5> <J6> 可用"),
            "operator_override_block_reason": override_reason,
            "colors": list(COLORS), "cube_size_mm": 25,
            "tcp_config": str(DEFAULT_CONFIG), "collision_profile": str(PROFILE_PATH)}


def _value(port, expression, timeout=20):
    response = _remote(port, "repr(%s)" % expression, "__AUTO_GRASP__", timeout=timeout)
    return ast.literal_eval(response)


def _joints(port):
    raw = _value(port, "__import__('dummy_controller').joint_angles(True,60)")
    try:
        values = np.asarray(raw, float)
    except (TypeError, ValueError) as error:
        raise GraspPreflightError("关节反馈无法转换为六轴数值：%r" % (raw,)) from error
    if values.shape != (6,):
        raise GraspPreflightError(
            "关节反馈维度无效：期望 6 轴，实际形状=%s，原始值=%r" %
            (values.shape, raw))
    invalid = np.flatnonzero(~np.isfinite(values))
    if invalid.size:
        axes = "、".join(
            "J%d=%s" % (index + 1, str(float(values[index]))) for index in invalid)
        raise GraspPreflightError("关节反馈包含非有限值：%s" % axes)
    violations = []
    for index, value in enumerate(values):
        if value < JOINT_MIN[index]:
            violations.append(
                "J%d=%.3f° < 下限 %.3f°" % (index + 1, value, JOINT_MIN[index]))
        elif value > JOINT_MAX[index]:
            violations.append(
                "J%d=%.3f° > 上限 %.3f°" % (index + 1, value, JOINT_MAX[index]))
    overshoot = np.maximum(np.maximum(JOINT_MIN - values, values - JOINT_MAX), 0)
    if (violations and
            np.max(np.abs(values - RESTING_JOINTS_DEG)) <= RESTING_FEEDBACK_TOLERANCE_DEG and
            np.max(overshoot) <= RESTING_LIMIT_OVERSHOOT_TOLERANCE_DEG):
        # The servo can report a tiny overshoot at resting's hard joint
        # boundary. Clamp only this known resting pose for host planning;
        # larger excursions and all non-resting poses still fail closed.
        return np.clip(values, JOINT_MIN, JOINT_MAX)
    if violations:
        snapshot = ", ".join("%.3f" % value for value in values)
        raise GraspPreflightError(
            "关节反馈超限：%s；六轴角度=[%s]°" % ("；".join(violations), snapshot))
    return values


def _stable_joints(port):
    readings = np.array([_joints(port) for _ in range(3)])
    if np.ptp(readings, axis=0).max() > .1:
        raise GraspPreflightError("机械臂尚未静止")
    return readings[-1]


def _collect(port, color):
    target = _value(port, "__import__('grasp_observer').collect(6,4000,color=%r)" % color, 12)
    if target is None:
        return None
    geometry, window = target.get("geometry") or {}, target.get("strict_window") or {}
    spans = list(window.get("pixel_span", [999, 999])) + list(window.get("bbox_span", [999] * 4))
    if (target.get("color") != color or target.get("stable_state") != "TRACK" or
            target.get("fresh") is not True or target.get("eligible_for_selection") is not True or
            target.get("is_partial") is not False or target.get("quality_verified") is not True or
            not geometry.get("pose_quality_valid") or not geometry.get("inside_board") or
            int(window.get("accepted_frames", 0)) < 6 or
            not np.isfinite(spans).all() or max(spans) > 3 or
            not 0 <= float(window.get("joint_span_deg", 999)) <= .1):
        raise GraspPreflightError("多帧目标锁未通过颜色、完整性和静止检查")
    return target


def make_plan(target, current):
    """Preview uses the measured offset without activating a blocked TCP."""
    targets = build_grasp_targets(target, pregrasp_above_top_mm=65,
                                  grasp_center_height_mm=28, lift_above_top_mm=65)
    pre = solve_position_ik(targets["command_base_mm"]["pregrasp"], current, [0, 0, 125])
    low = solve_position_ik(targets["command_base_mm"]["grasp"], pre["joints_deg"], [0, 0, 125])
    return targets, {"pregrasp": pre, "descent": [low], "lift": pre,
                     "motion_implementation": "one_direct_MoveJ_per_phase"}


def make_place_plan(place_board_xy, grasp_plan, targets):
    """Plan a board-relative destination for a 25 mm cube."""
    xy = np.asarray(place_board_xy, dtype=float)
    if xy.shape != (2,) or not np.isfinite(xy).all():
        raise GraspPreflightError("放置位置必须包含两个有限的 Board 毫米坐标")
    x, y = xy
    if not (12.5 <= x <= 169.5 and 12.5 <= y <= 207.5):
        raise GraspPreflightError(
            "放置方块会超出 182x220 mm 标定板；中心范围 X=12.5~169.5、Y=12.5~207.5")
    board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
    hover_z = float(targets["command_board_mm"]["pregrasp"][2])
    # Release with the carried cube about 5 mm above the board. This avoids
    # driving the cube into the surface while keeping the placement drop small.
    release_clearance_mm = 5.0
    place_z = float(targets["command_board_mm"]["grasp"][2]) - release_clearance_mm

    def base(point):
        return (board @ np.r_[point, 1.0])[:3]

    source_hover = grasp_plan["pregrasp"]["joints_deg"]
    carry = solve_position_ik(base([x, y, hover_z]), source_hover, [0, 0, 125])
    place = solve_position_ik(base([x, y, place_z]), carry["joints_deg"], [0, 0, 125])
    carry_delta = np.abs(np.asarray(carry["joints_deg"]) - source_hover)
    exceeded = np.flatnonzero(carry_delta > LARGE_MOVE_LIMITS_DEG)
    if exceeded.size:
        axis = int(exceeded[np.argmax(carry_delta[exceeded] - LARGE_MOVE_LIMITS_DEG[exceeded])])
        raise GraspPreflightError(
            "搬运目标 J%d 变化 %.3f°，超过阈值 %.1f°" %
            (axis + 1, carry_delta[axis], LARGE_MOVE_LIMITS_DEG[axis]))
    if np.max(np.abs(np.asarray(place["joints_deg"]) - carry["joints_deg"])) > 50.0:
        raise GraspPreflightError("放置下降需要单轴变化超过 50°")
    return {
        "destination_board_xy_mm": [float(x), float(y)],
        "destination_cube_center_board_mm": [float(x), float(y), -12.5],
        "carry_hover": carry,
        "place": place,
        "retreat": carry,
        "release_pulse_us": 2000,
        "release_clearance_above_board_mm": release_clearance_mm,
    }


def _carrying_profile(profile, targets, grasp_joints):
    checked = copy.deepcopy(profile)
    board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
    pose = np.asarray(forward_kinematics(grasp_joints)["T_base_tcp"], dtype=float)
    cube_board = np.r_[targets["physical_board_mm"]["cube_center"], 1.0]
    cube_base = (board @ cube_board)[:3]
    center_tcp = pose[:3, :3].T @ (cube_base - pose[:3, 3])
    rotation_tcp_cube = pose[:3, :3].T @ board[:3, :3]
    checked["cube_bounds_board_mm"] = [10000, 10000, 10000, 10025, 10025, 10025]
    checked["components"].append({
        "name": "carried_cube",
        "role": "carried_object",
        "frame": "tcp",
        "center_mm": center_tcp.tolist(),
        "half_size_mm": [12.5, 12.5, 12.5],
        "rotation_matrix": rotation_tcp_cube.tolist(),
    })
    return checked


def _validate_swept_path(start, end, profile, board, label):
    start, end = np.asarray(start, float), np.asarray(end, float)
    count = max(1, int(np.ceil(np.max(np.abs(end - start)) / .1)))
    sampling = segment_sampling_margin(start.tolist(), end.tolist(), profile, count)
    minimum = float("inf")
    for q in np.linspace(start, end, count + 1):
        result = check_pose(q.tolist(), board.tolist(), profile, sampling)
        if not result["safe"]:
            raise GraspPreflightError("[Safety] %s路径碰撞：%s" %
                                      (label, ",".join(result["reasons"])))
        minimum = min(minimum, result["minimum_tool_board_clearance_mm"])
    return {"samples": count + 1, "minimum_clearance_mm": minimum}


def _validate_obstacle_path(start, end, profile, board, obstacles, label):
    if not obstacles:
        return
    start, end = np.asarray(start, float), np.asarray(end, float)
    transform = board_transform(board.tolist())
    count = max(1, int(np.ceil(np.max(np.abs(end - start)) / .1)))
    margin = (profile["clearance_margin_mm"] + profile["geometry_uncertainty_mm"] +
              segment_sampling_margin(start.tolist(), end.tolist(), profile, count))
    obstacle_half = [12.5 * np.sqrt(2) + margin] * 2 + [12.5 + margin]
    for q in np.linspace(start, end, count + 1):
        pose = forward_kinematics(q)
        for component in profile["components"]:
            center, rotation, half = _box_in_board(component, pose, transform)
            for key, obstacle in obstacles.items():
                if _boxes_intersect(center, rotation, half, obstacle, obstacle_half):
                    raise GraspPreflightError(
                        "%s时 %s 可能碰到其他 %s 物块" %
                        (label, component["name"], key[0]))


def _validate_placed_cube_departure(route_start, route, profile, board,
                                    cube_center_board, cube_half_board):
    """Allow the opening gripper's initial overlap, then forbid re-entry."""
    transform = board_transform(board.tolist())
    center = [float(cube_center_board[0]), float(cube_center_board[1]), -12.5]
    half = [float(cube_half_board[0]) + 2.0,
            float(cube_half_board[1]) + 2.0, 14.5]
    clear = False
    previous = np.asarray(route_start, float)
    for endpoint in route:
        endpoint = np.asarray(endpoint, float)
        count = max(1, int(np.ceil(np.max(np.abs(endpoint - previous)) / .1)))
        for q in np.linspace(previous, endpoint, count + 1):
            pose = forward_kinematics(q)
            intersecting = any(
                _boxes_intersect(*_box_in_board(component, pose, transform), center, half)
                for component in profile["components"])
            if clear and intersecting:
                raise GraspPreflightError("[Safety] 回位路径再次扫入刚放下的方块")
            if not intersecting:
                clear = True
        previous = endpoint
    if not clear:
        raise GraspPreflightError("[Safety] 回位终点仍与刚放下的方块重叠")


def validate_place_plan(place_plan, grasp_plan, targets, profile, obstacles):
    board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
    source_low = grasp_plan["descent"][-1]["joints_deg"]
    source_hover = grasp_plan["pregrasp"]["joints_deg"]
    destination_hover = place_plan["carry_hover"]["joints_deg"]
    destination_low = place_plan["place"]["joints_deg"]
    carrying = _carrying_profile(profile, targets, source_low)
    checks = {
        "carry": _validate_swept_path(
            source_hover, destination_hover, carrying, board, "带物搬运"),
        "place_descent": _validate_swept_path(
            destination_hover, destination_low, carrying, board, "带物放置下降"),
    }
    released = copy.deepcopy(profile)
    released["cube_bounds_board_mm"] = [10000, 10000, 10000, 10025, 10025, 10025]
    checks["post_release_retreat"] = _validate_swept_path(
        destination_low, destination_hover, released, board, "松爪后抬升")
    _validate_obstacle_path(source_hover, destination_hover, carrying, board, obstacles, "带物搬运")
    _validate_obstacle_path(destination_hover, destination_low, carrying, board, obstacles, "带物放置")
    _validate_obstacle_path(destination_low, destination_hover, released, board, obstacles, "松爪后抬升")
    return checks


def make_joint_place_plan(place_joints_deg, grasp_plan, targets, profile, obstacles):
    """Use the six MoveJ angles as the release pose, then plan return to rest."""
    goal = np.asarray(place_joints_deg, dtype=float)
    if (goal.shape != (6,) or not np.isfinite(goal).all() or
            np.any(goal < JOINT_MIN) or np.any(goal > JOINT_MAX)):
        raise GraspPreflightError("放置 MoveJ 六轴角度无效或超出关节限位")
    source_low = np.asarray(grasp_plan["descent"][-1]["joints_deg"], float)
    source_hover = np.asarray(grasp_plan["pregrasp"]["joints_deg"], float)
    board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
    board_frame = board_transform(board.tolist())
    carrying = _carrying_profile(profile, targets, source_low)
    cube = carrying["components"][-1]
    center, rotation, half = _box_in_board(cube, forward_kinematics(goal), board_frame)
    extents = [sum(abs(rotation[axis][i]) * half[i] for i in range(3))
               for axis in range(3)]
    bottom_gap = -center[2] - extents[2]
    inside_board = (0 <= center[0] - extents[0] and
                    center[0] + extents[0] <= 182 and
                    0 <= center[1] - extents[1] and
                    center[1] + extents[1] <= 220)
    # MoveJ coordinates may deliberately place the cube in a receptacle
    # outside the calibration board.  The board is still a collision obstacle,
    # but its footprint is not a restriction on the destination pose.
    if inside_board and not 2.0 <= bottom_gap <= 20.0:
        raise GraspPreflightError(
            "板内放置位方块底面距板 %.2f mm，需在 2～20 mm 内" % bottom_gap)
    if not inside_board and bottom_gap < 2.0:
        raise GraspPreflightError(
            "板外放置位低于板面安全高度：预测净空 %.2f mm" % bottom_gap)

    delta = np.abs(goal - source_hover)
    exceeded = np.flatnonzero(delta > LARGE_MOVE_LIMITS_DEG)
    if exceeded.size:
        axis = int(exceeded[0])
        raise GraspPreflightError(
            "搬运到放置位 J%d 变化 %.2f°，超过 %.0f°" %
            (axis + 1, delta[axis], LARGE_MOVE_LIMITS_DEG[axis]))
    validation = {"carry_to_release": _validate_swept_path(
        source_hover, goal, carrying, board, "带物搬运到松爪位")}
    _validate_obstacle_path(source_hover, goal, carrying, board, obstacles, "带物搬运")

    released = copy.deepcopy(profile)
    released["cube_bounds_board_mm"] = [10000, 10000, 10000, 10025, 10025, 10025]
    # One direct return if allowed, otherwise a distinct retreat via the
    # already checked source hover before the final resting move.
    route = ([RESTING_JOINTS_DEG] if np.all(
        np.abs(RESTING_JOINTS_DEG - goal) <= LARGE_MOVE_LIMITS_DEG)
        else [source_hover, RESTING_JOINTS_DEG])
    previous = goal
    for index, waypoint in enumerate(route):
        change = np.abs(waypoint - previous)
        if np.any(change > LARGE_MOVE_LIMITS_DEG):
            axis = int(np.argmax(change - LARGE_MOVE_LIMITS_DEG))
            raise GraspPreflightError(
                "回 resting 第 %d 段 J%d 变化 %.2f°，超过 %.0f°" %
                (index + 1, axis + 1, change[axis], LARGE_MOVE_LIMITS_DEG[axis]))
        key = "return_to_rest_%d" % (index + 1)
        validation[key] = _validate_swept_path(
            previous, waypoint, released, board, "松爪后回 resting")
        _validate_obstacle_path(previous, waypoint, released, board, obstacles,
                                "松爪后回 resting")
        previous = waypoint
    if inside_board:
        _validate_placed_cube_departure(
            goal, route, released, board, center, extents)
    return {
        "release_joints_deg": goal.tolist(),
        "predicted_cube_center_board_mm": [float(value) for value in center],
        "predicted_cube_bottom_gap_mm": float(bottom_gap),
        "destination_inside_board": bool(inside_board),
        "return_waypoints_deg": [waypoint.tolist() for waypoint in route],
        "validation": validation,
        "release_pulse_us": 2000,
    }


def _board_clear_path(start, end, profile, board, minimum_mm):
    start, end = np.asarray(start), np.asarray(end)
    if (np.any(end < JOINT_MIN) or np.any(end > JOINT_MAX) or
            np.abs(end - start).max() > 50):
        raise GraspPreflightError("直接运动超出关节范围或单轴变化超过 50 度")
    transform = board_transform(board.tolist())
    minimum = float("inf")
    for q in np.linspace(start, end, 501):
        pose = forward_kinematics(q)
        for component in profile["components"]:
            center, rotation, half = _box_in_board(component, pose, transform)
            height = -center[2] - sum(abs(rotation[2][i]) * half[i] for i in range(3))
            minimum = min(minimum, height)
    sampling = segment_sampling_margin(start.tolist(), end.tolist(), profile, 500)
    margin = profile["clearance_margin_mm"] + profile["geometry_uncertainty_mm"] + sampling
    if minimum < max(minimum_mm, margin):
        raise GraspPreflightError("路径工具离板净空 %.2f mm 不足" % minimum)
    return minimum


def _lift_check(start, end, profile, board):
    minimum = _board_clear_path(start, end, profile, board, 0)
    initial = np.asarray(forward_kinematics(start)["T_base_tcp"])
    inverse = np.linalg.inv(board)
    center = (inverse @ initial @ [0, 0, 125, 1])[:3]
    # Follow the carried cube's eight corners, including wrist rotation.
    radius = 12.5 * np.sqrt(2)  # Covers every in-plane cube rotation.
    corners = np.array([[center[0] + x, center[1] + y, z, 1]
                        for x in (-radius, radius) for y in (-radius, radius) for z in (-25, 0)])
    local = np.linalg.inv(initial) @ board @ corners.T
    previous = 0.0
    for q in np.linspace(start, end, 501):
        pose = np.asarray(forward_kinematics(q)["T_base_tcp"])
        height = -float(np.max((inverse @ pose @ local)[2]))
        if height < -1e-6 or height < previous - .05:
            raise GraspPreflightError("带物抬升路径存在角点下降或穿板")
        previous = height
    return {"samples": 501, "minimum_tool_board_clearance_mm": minimum}


def _scene_obstacles(target, joints):
    scene = target.get("scene_objects")
    if not isinstance(scene, list):
        raise GraspPreflightError("观察器没有返回其他物块信息")
    obstacles = {}
    chosen = (target["color"], target["track_id"])
    for item in scene:
        key = (item.get("color"), item.get("track_id"))
        if key == chosen:
            continue
        if item.get("strict") is not True:
            raise GraspPreflightError("其他物块被遮挡或定位不可靠，无法检查扫碰")
        fit = fit_cube(item, joints)
        obstacles[key] = np.array(fit["board_top_center_mm"]) + [0, 0, 12.5]
    return obstacles


def _check_other_blocks(current, plan, profile, board, obstacles):
    if not obstacles:
        return
    transform = board_transform(board.tolist())
    hover = np.array(plan["pregrasp"]["joints_deg"])
    low = np.array(plan["descent"][-1]["joints_deg"])
    for phase, start, end in (("接近", current, hover), ("下降", hover, low), ("抬升", low, hover)):
        margin = (profile["clearance_margin_mm"] + profile["geometry_uncertainty_mm"] +
                  segment_sampling_margin(list(start), list(end), profile, 500))
        half = [12.5 * np.sqrt(2) + margin, 12.5 * np.sqrt(2) + margin, 12.5 + margin]
        for q in np.linspace(start, end, 501):
            pose = forward_kinematics(q)
            for component in profile["components"]:
                center, rotation, dimensions = _box_in_board(component, pose, transform)
                for key, other in obstacles.items():
                    if _boxes_intersect(center, rotation, dimensions, other, half):
                        raise GraspPreflightError("%s时 %s 可能碰到其他 %s 物块" %
                                                  (phase, component["name"], key[0]))
            if phase == "抬升":
                # Circumscribed sphere covers the carried cube at every orientation.
                center = (np.linalg.inv(board) @ np.array(pose["T_base_tcp"]) @ [0, 0, 125, 1])[:3]
                carried_radius = np.linalg.norm([12.5, 12.5, 28 - 12.5])
                for key, other in obstacles.items():
                    if np.linalg.norm(center - other) <= carried_radius + np.linalg.norm(half):
                        raise GraspPreflightError("抬升物块可能碰到其他 %s 物块" % key[0])


class GraspRunner:
    def __init__(self, port, emit=print):
        self.port, self.emit = port, emit
        self.log = emit if isinstance(emit, TaskLogger) else TaskLogger(sink=emit)
        self.armed = False
        self.motion_may_be_active = False
        self.motion_count = 0
        self.phase = "preflight"
        self.vision_stopped = False
        self.last_vision_target = None
        self.vision_error_px = None
        self.started_at = time.monotonic()
        self.timeline_s = []
        self._commanded_speed = None
        self._commanded_accel = None
        self.robot_state = "UNKNOWN"

    def mark(self, event):
        self.timeline_s.append([event, round(time.monotonic() - self.started_at, 3)])

    def stop_vision(self):
        if self.vision_stopped:
            return True
        self.mark("vision_stop_start")
        if self.value("__import__('vision_service').stop()", 15) is not True:
            raise GraspPreflightError("vision stop 未确认完成")
        self.vision_stopped = True
        self.mark("vision_stop_done")
        self.log.success("SYSTEM", "视觉服务已确认停止")
        return True

    def value(self, expression, timeout=20):
        return _value(self.port, expression, timeout)

    def arm(self):
        self.armed = True  # A lost response may still have granted authorization.
        if self.value("__import__('dummy_controller').arm_motion('I_UNDERSTAND_MOTION',300)") is not True:
            raise GraspPreflightError("运动授权失败")

    def lock(self):
        if self.armed:
            if self.value("__import__('dummy_controller').disarm()") is not True:
                raise GraspPreflightError("运动授权锁回未确认")
            self.armed = False

    def move(self, goal, speed, label, *, max_joint_delta_deg=50.0,
             max_j2_delta_deg=None, max_j3_delta_deg=None):
        self.phase = label
        start, goal = _joints(self.port), np.asarray(goal, float)
        if (goal.shape != (6,) or not np.isfinite(goal).all() or
                np.any(goal < JOINT_MIN) or np.any(goal > JOINT_MAX)):
            raise GraspPreflightError("%s：运动目标无效或关节超限" % label)
        delta = np.abs(goal - start)
        limits = np.full(6, float(max_joint_delta_deg))
        if max_j2_delta_deg is not None:
            limits[1] = float(max_j2_delta_deg)
        if max_j3_delta_deg is not None:
            limits[2] = float(max_j3_delta_deg)
        exceeded = np.flatnonzero(delta > limits)
        if exceeded.size:
            axis = int(exceeded[np.argmax(delta[exceeded] - limits[exceeded])])
            raise GraspPreflightError(
                "%s：J%d 从 %.3f° 到 %.3f°，单次变化 %.3f° 超过 %.1f°" %
                (label, axis + 1, start[axis], goal[axis], delta[axis], limits[axis]))
        if speed != self._commanded_speed:
            self.value("__import__('dummy_controller').set_joint_speed(%s)" % speed)
            self._commanded_speed = speed
        if self._commanded_accel != MOVE_ACCEL_PERCENT:
            self.value("__import__('dummy_controller').set_joint_acc(%s)" % MOVE_ACCEL_PERCENT)
            self._commanded_accel = MOVE_ACCEL_PERCENT
        self.log.debug("%s | 起点关节=%s | 目标关节=%s | 速度=%.1f°/s" %
                       (label, start.tolist(), goal.tolist(), speed))
        self.log.motion("%s | MoveJ 指令待发送" % label, essential=True)
        self.mark("move_start:" + label)
        self.motion_may_be_active = True  # A lost ACK can still deliver motion.
        if self.value("__import__('dummy_controller').move_j(%s)" %
                      ",".join("%.9f" % x for x in goal)) is not True:
            raise GraspPreflightError("MoveJ 被拒绝")
        self.motion_count += 1
        # The firmware's 3% acceleration ramp can take much longer than the
        # nominal angle/speed quotient, especially on a long MoveJ.
        deadline = time.monotonic() + max(60, 3 * float(np.abs(goal - start).max()) / speed + 10)
        best, progress_at, hits = float("inf"), time.monotonic(), 0
        while time.monotonic() < deadline:
            actual = _joints(self.port)
            error = float(np.abs(actual - goal).max())
            hits = hits + 1 if error <= .3 else 0
            if hits >= 3:
                self.motion_may_be_active = False
                self.mark("move_done:" + label)
                self.log.debug("%s | 到位反馈=%s | 最大误差=%.3f°" %
                               (label, actual.tolist(), error))
                self.log.success("MOTION", "%s 已到达，关节反馈连续 3 次在 0.3° 内" % label)
                return actual
            if error < best - .03 or error <= .3:
                best, progress_at = min(best, error), time.monotonic()
            elif time.monotonic() - progress_at > 5:
                raise GraspPreflightError("%s 连续 5 秒无进展" % label)
            time.sleep(.15)
        raise GraspPreflightError("%s 等待到位超时" % label)

    def recover(self):
        # Removing torque can drop the held cube or arm. Hold the measured
        # position and lock; never release the gripper on an exception.
        try:
            enter_friendly_repl(self.port)
            if self.motion_may_be_active:
                actual = _joints(self.port)
                accepted = self.value("__import__('dummy_controller').move_j(%s)" %
                                      ",".join("%.9f" % x for x in actual))
                if accepted is not True:
                    raise RuntimeError("保持当前位置指令被拒绝")
                self.log.action("当前位置保持指令已被控制器接受；停止状态未复核",
                                level="WARNING")
        except Exception as error:
            self.log.critical("ACTION", "无法确认机械臂已停止，请现场处理：%s" % error)
        finally:
            try:
                self.lock()
            except Exception as error:
                self.log.error("ACTION", "授权锁回失败：%s" % error)

    def start_vision(self, color):
        for name in ("grasp_observer.py", "vision_geometry.py"):
            expected = hashlib.sha256((ROOT / "canmv" / name).read_bytes()).hexdigest()
            digest = self.value("(lambda f: (__import__('ubinascii').hexlify("
                                "__import__('hashlib').sha256(f.read()).digest()).decode(),"
                                "f.close())[0])(open('/sdcard/%s','rb'))" % name)
            if digest != expected:
                raise GraspPreflightError("K230 的 %s 与主机不同，请部署后重试" % name)
        state = self.value("__import__('vision_service').get_service().status(log=False)")["state"]
        if state not in ("RUNNING", "STARTING"):
            if state not in ("STOPPED", "FAULT"):
                raise GraspPreflightError("视觉服务无法启动：%s" % state)
            if self.value("__import__('vision_service').start()", 60) is not True:
                raise GraspPreflightError("视觉服务启动失败")
        if self.value("__import__('vision_main').set_target_color(%r)" % color) != color:
            raise GraspPreflightError("视觉颜色切换失败")

    def find_target(self, color, execute, profile):
        self.phase = "相机搜索目标"
        target = _collect(self.port, color)
        if target is not None or not execute:
            return target
        board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
        for goal in OBSERVATION_POSES:
            current = _stable_joints(self.port)
            if np.abs(current - goal).max() < .3:
                continue
            try:
                clearance = _board_clear_path(current, goal, profile, board, 50)
            except GraspPreflightError as error:
                self.log.warning("CHECK", "跳过相机观察位：%s" % error)
                continue
            self.log.check("调整相机观察位，预测净空 %.1f mm" % clearance)
            self.arm()
            self.value("__import__('dummy_controller').robot_enable(True)")
            self.move(goal, GRASP_MOTION_SPEED_DEG_S, "相机观察位")
            self.lock()
            self.phase = "观察位目标锁定"
            # _collect requires six fresh, stable frames after the arm stops.
            target = _collect(self.port, color)
            if target is not None:
                return target
        return None

    def workflow(self, color, execute, profile, place_joints_deg=None):
        self.log.stage("DETECT")
        if self.value("__import__('dummy_controller').get_controller().state") != "READY":
            raise GraspPreflightError("Dummy 未就绪")
        flags = self.value("[x for x in __import__('os').listdir('/sdcard') if x in "
                           "('offline_motion_test.running','offline_motion_test.enable')]")
        if flags:
            raise GraspPreflightError("脱机动作标志存在，禁止并发使用")
        _stable_joints(self.port)
        if execute:
            grip = self.value("__import__('local_gripper').status()")
            if grip.get("last_cli_pulse_us") != 2000 or not grip.get("pwm_active"):
                raise GraspPreflightError("夹爪必须已张开；当前可能夹着物体，不会自动松开")
        self.start_vision(color)
        self.phase = "相机搜索目标"
        target = self.find_target(color, execute, profile)
        if target is None:
            raise GraspPreflightError("未找到完整稳定的 %s 物块；预览不会移动相机" % color)
        self.log.stage("PLAN")
        self.last_vision_target = target
        image_joints = np.asarray(target["geometry"]["joints_deg"], float)
        current = _stable_joints(self.port)
        if np.abs(current - image_joints).max() > .3:
            raise GraspPreflightError("目标采集后机械臂已移动")
        fit = fit_cube(target, image_joints)
        geometry = dict(target["geometry"], board_surface_mm=fit["board_top_center_mm"],
                        base_mm=fit["base_top_center_mm"], camera_mm=fit["camera_top_center_mm"],
                        pixel_source=fit["method"])
        target = dict(target, geometry=geometry, cube_fit=fit)
        self.vision_error_px = float(fit["bbox_residual_px"])
        self.log.debug("原始像素=(%s,%s) | 相机坐标=%s | Base 坐标=%s" %
                       (target.get("cx"), target.get("cy"),
                        fit.get("camera_top_center_mm"), fit.get("base_top_center_mm")))
        self.log.success("VISION", "%s 已锁定 | XYZ=[%s] mm | 轮廓误差=%.2f px" %
                         (color, ", ".join("%.2f" % x for x in fit["board_top_center_mm"]),
                          fit["bbox_residual_px"]))
        targets, plan = make_plan(target, current)
        self.log.debug("抓取规划目标=%s | IK=%s" % (targets, plan))
        result = {"target": target, "plan": plan, "targets": targets,
                  "execution_evidence": execution_status(), "physical_grasp_verified": False}
        if not execute:
            return result
        self.log.stage("CHECK")
        path = validate_collision_path(plan, targets, current, profile)
        board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
        path["direct_lift_validation"] = _lift_check(
            plan["descent"][-1]["joints_deg"], plan["pregrasp"]["joints_deg"], profile, board)
        path["lift_waypoints"] = [plan["pregrasp"]["joints_deg"]]
        obstacles = _scene_obstacles(target, current)
        _check_other_blocks(current, plan, profile, board, obstacles)
        result["collision_check"] = path
        self.log.debug("路径检查=%s" % path)
        place_plan = None
        if place_joints_deg is not None:
            self.phase = "MoveJ 放置位与回位路径预检"
            place_plan = make_joint_place_plan(
                place_joints_deg, plan, targets, profile, obstacles)
            result["place_plan"] = place_plan
            if not place_plan["destination_inside_board"]:
                self.log.warning("SAFETY", "放置位位于已标定区域之外",
                                 details=("已校验：机械臂与已知板面的净空",
                                          "未校验：外部接收区域；需现场确认"))
        self.phase = "运动前目标复核"
        self.log.stage("VERIFY")
        fresh = _collect(self.port, color)
        if fresh is None or fresh.get("track_id") != target.get("track_id"):
            raise GraspPreflightError("接近前目标已丢失或发生身份切换")
        self.last_vision_target = fresh
        fresh_fit = fit_cube(fresh, current)
        if np.abs(_stable_joints(self.port) - current).max() > .1:
            raise GraspPreflightError("规划期间机械臂被移动")
        if np.linalg.norm(np.array(fresh_fit["board_top_center_mm"]) - fit["board_top_center_mm"]) > 2:
            raise GraspPreflightError("接近前目标移动超过 2 mm")
        fresh_obstacles = _scene_obstacles(fresh, current)
        if (set(fresh_obstacles) != set(obstacles) or any(
                np.linalg.norm(fresh_obstacles[key] - obstacles[key]) > 2 for key in obstacles)):
            raise GraspPreflightError("接近前其他物块移动或可见性改变")
        self.log.vision("目标已在运动前复核；靠近后离开画面不会取消已校验路径",
                        level="NOTE")
        self.arm()
        self.value("__import__('dummy_controller').robot_enable(True)")
        # This one direct MoveJ has already passed dense swept-volume checks.
        # The old 50° per-command cap interrupted a verified observation-to-
        # pregrasp transition (J2 about -35° to +29°) after one camera move.
        self.log.stage("APPROACH")
        self.move(plan["pregrasp"]["joints_deg"], GRASP_MOTION_SPEED_DEG_S, "接近悬停位",
                  max_joint_delta_deg=110.0, max_j2_delta_deg=140.0,
                  max_j3_delta_deg=140.0)
        self.log.stage("DESCEND")
        self.move(plan["descent"][-1]["joints_deg"], GRASP_MOTION_SPEED_DEG_S, "下降到抓取位")
        self.log.stage("CLOSE")
        self.log.gripper("闭合指令待发送", essential=True)
        self.mark("gripper_close_start")
        grip = self.value("__import__('local_gripper').set_pulse_us(1300)")
        if grip.get("last_cli_pulse_us") != 1300 or not grip.get("pwm_active"):
            raise GraspPreflightError("夹爪 1300 us 保持未确认")
        self.mark("gripper_close_commanded")
        self.log.success("GRIPPER", "1300 μs 闭合指令已确认，未验证物体是否夹持",
                         essential=True)
        time.sleep(GRIP_CLOSE_SETTLE_S)
        self.mark("gripper_close_settled")
        self.log.stage("LIFT")
        self.move(plan["pregrasp"]["joints_deg"], GRASP_MOTION_SPEED_DEG_S, "抓取后抬升")
        if place_plan is not None:
            self.log.stage("CARRY")
            self.move(place_plan["release_joints_deg"], GRASP_MOTION_SPEED_DEG_S, "带物搬运到 MoveJ 放置位",
                      max_joint_delta_deg=110.0, max_j2_delta_deg=140.0,
                      max_j3_delta_deg=140.0)
            self.phase = "放置松爪"
            self.log.stage("RELEASE")
            self.log.gripper("张开指令待发送", essential=True)
            self.mark("gripper_open_start")
            released = self.value("__import__('local_gripper').set_pulse_us(2000)")
            if released.get("last_cli_pulse_us") != 2000 or not released.get("pwm_active"):
                raise GraspPreflightError("夹爪 2000 us 松爪未确认")
            self.mark("gripper_open_commanded")
            self.log.success("GRIPPER", "2000 μs 张开指令已确认，物体落位未复核",
                             essential=True)
            time.sleep(GRIP_OPEN_SETTLE_S)
            self.mark("gripper_open_settled")
            self.phase = "停止视觉"
            self.log.stage("VISION_STOP")
            self.stop_vision()
            self.log.stage("RETURN")
            for waypoint in place_plan["return_waypoints_deg"]:
                self.move(waypoint, GRASP_MOTION_SPEED_DEG_S, "松爪后返回 resting",
                          max_joint_delta_deg=110.0, max_j2_delta_deg=140.0,
                          max_j3_delta_deg=140.0)
            self.phase = "确认 resting"
            actual = _stable_joints(self.port)
            if np.max(np.abs(actual - RESTING_JOINTS_DEG)) > .5:
                raise GraspPreflightError("返回 resting 后关节反馈未到位")
        self.lock()
        result["final_joints_deg"] = _stable_joints(self.port).tolist()
        if place_plan is not None and np.max(np.abs(
                np.asarray(result["final_joints_deg"]) - RESTING_JOINTS_DEG)) <= .5:
            self.robot_state = "RESTING"
        else:
            self.robot_state = "STATIONARY"
        result["result"] = ("placed_released_vision_stopped_resting" if place_plan is not None else
                            "motion_complete_physical_grasp_unverified")
        return result


def run(port_name, color, *, execute=False, operator_override=False,
        place_joints_deg=None,
        port=None, emit=print, output_dir=RUN_DIR, log_mode="NORMAL",
        log_color=False, log_stream=None):
    """Use an exclusive CLI port, or open without toggling DTR/RTS reset."""
    color = color.strip().upper()
    if color not in COLORS:
        raise ValueError("颜色必须为 RED/BLUE/SKIN/YELLOW/GREEN")
    if operator_override and not execute:
        raise ValueError("操作者放行仅适用于执行模式")
    if operator_override and place_joints_deg is None:
        raise ValueError("grasp override 必须提供六轴 MoveJ 放置角度")
    if place_joints_deg is not None and not operator_override:
        raise ValueError("放置 MoveJ 角度目前仅适用于 grasp override")
    profile = (require_operator_override_evidence() if operator_override else
               require_execution_evidence() if execute else None)
    owns_port = port is None
    if owns_port:
        import serial
        port = serial.Serial(port=None, baudrate=115200, timeout=.1, write_timeout=2)
        port.dtr, port.rts, port.port = False, False, port_name
        port.open()
    log = TaskLogger(emit, mode=log_mode, color=log_color, stream=log_stream,
                     file_path=Path(output_dir) / "grasp.log",
                     stages=grasp_stages(execute, place_joints_deg is not None),
                     compact=True)
    runner = GraspRunner(port, log)
    log.start(color, "抓取" if execute else "预览")
    if operator_override:
        log.warning("SAFETY", "%s 尚未完成全工作空间实测，当前为操作者临时放行" % color,
                    details=("执行期间 Ctrl+C 可中止后续动作",))
    record = {"schema_version": 1, "time_utc": datetime.now(timezone.utc).isoformat(),
              "color": color,
              "mode": "operator_override_unverified" if operator_override else
                      "execute" if execute else "preview",
              "requested_place_joints_deg": (list(place_joints_deg)
                                             if place_joints_deg is not None else None),
              "full_physical_envelope_accepted": False if operator_override else None,
              "status": "started"}
    destination = Path(output_dir) / ("grasp_" + uuid.uuid4().hex + ".json")
    outcome, failure = "aborted", ""
    failed_stage = None
    completed_at_failure = None
    saved_path = None
    try:
        enter_friendly_repl(port)
        record.update(runner.workflow(color, execute, profile, place_joints_deg))
        if not execute:
            log.success("SYSTEM", "预览已生成；未发送运动和夹爪命令")
            for reason in record.get("execution_evidence", {}).get("block_reasons", ()):
                log.warning("SAFETY", "执行条件：" + reason)
        if not runner.vision_stopped:
            log.stage("VISION_STOP")
        runner.stop_vision()
        record["status"] = "completed"
        outcome = "completed"
        return record
    except BaseException as error:
        outcome = "cancelled" if isinstance(error, KeyboardInterrupt) else "aborted"
        failure = str(error)
        failed_stage = log.current
        completed_at_failure = tuple(log.completed)
        log.debug_exception(error)
        if "关节反馈超限：" in str(error):
            log.joint_limit_error(str(error))
        else:
            log.error("ACTION", "抓取任务停止：%s" % error)
        log.action("剩余动作已中止", level="WARNING")
        record.update(status="aborted", failed_phase=runner.phase,
                      error="%s: %s" % (type(error).__name__, error))
        if runner.last_vision_target is not None:
            record["vision_target_at_failure"] = runner.last_vision_target
        runner.recover()
        try:
            error._grasp_logged = True
        except Exception:
            pass
        raise
    finally:
        try:
            if not runner.vision_stopped:
                log.stage("VISION_STOP")
            runner.stop_vision()
        except Exception as stop_error:
            record["vision_stop_error"] = "%s: %s" % (
                type(stop_error).__name__, stop_error)
            log.error("SYSTEM", "vision stop 未完成：%s" % stop_error)
        record["vision_stop_confirmed"] = runner.vision_stopped
        record["motion_commands_sent"] = runner.motion_count
        record["timeline_s"] = runner.timeline_s
        log.stage("RECORD")
        try:
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")
            saved_path = destination
            log.record("抓取记录：%s" % destination.name)
            log.debug("完整记录路径：%s" % destination)
        except OSError as error:
            log.error("RECORD", "测试记录保存失败：%s" % error)
        log.summary(outcome, reason=failure, robot_state=runner.robot_state,
                    record_path=saved_path, failed_stage=failed_stage, target=color,
                    task_label="GRASP" if execute else "PREVIEW",
                    vision_stopped=runner.vision_stopped,
                    vision_error_px=runner.vision_error_px,
                    physical_grasp_verified=record.get("physical_grasp_verified"),
                    completed=tuple(
                        name + " ✓" for code, name in log.stages
                        if code in (completed_at_failure if completed_at_failure is not None
                                    else log.completed) and code not in (
                                        "DETECT", "PLAN", "CHECK", "VERIFY", "RECORD")))
        log.close()
        if owns_port:
            port.close()
