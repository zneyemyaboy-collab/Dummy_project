"""电脑端批量版的扫掠碰撞检查：与 canmv/retreat_safety.check_pose / _boxes_intersect 逐点结果一致，只是一次算整段。

10-22 实机一次抓取的运动前规划约 10 s，其中大半是 0.1° 间隔逐点调用纯 Python 的 check_pose
（板端 MicroPython 也要用，所以那边不能用 NumPy）。这里用 NumPy 一次算完一整段的正运动学、
包络位置与分离轴检查，判定口径（余量、采样余量、分离轴、关节限位、报错顺序）不变；
tests/test_fast_safety.py 用随机路径逐点对照原实现。
"""

from __future__ import annotations

import math

import numpy as np

from canmv.retreat_safety import JOINT_MAX, JOINT_MIN, profile_block_reasons
from tools.calibration.dummy_fk import ALPHA_RAD, HOME_OFFSETS_RAD, LINKS_M

_JOINT_MIN = np.asarray(JOINT_MIN, float)
_JOINT_MAX = np.asarray(JOINT_MAX, float)
_LINKS = (
    np.array([LINKS_M["D_BASE"], -LINKS_M["L_BASE"], 0.0]) * 1000.0,
    np.array([LINKS_M["L_ARM"], 0.0, 0.0]) * 1000.0,
    np.array([-LINKS_M["D_ELBOW"], 0.0, LINKS_M["L_FOREARM"]]) * 1000.0,
    np.array([0.0, 0.0, LINKS_M["L_WRIST"]]) * 1000.0,
)


def fk_batch(joints_deg):
    """N×6 关节角 → (位置 N×3 mm, TCP 姿态 N×3×3, J6 前腕部姿态 N×3×3)，与 dummy_fk.forward_kinematics 相同。"""
    q = np.radians(np.asarray(joints_deg, float)) + HOME_OFFSETS_RAD
    n = len(q)
    current = np.broadcast_to(np.eye(3), (n, 3, 3)).copy()
    cumulative = []
    for i in range(6):
        cq, sq = np.cos(q[:, i]), np.sin(q[:, i])
        ca, sa = math.cos(ALPHA_RAD[i]), math.sin(ALPHA_RAD[i])
        rotation = np.zeros((n, 3, 3))
        rotation[:, 0, 0], rotation[:, 0, 1], rotation[:, 0, 2] = cq, -ca * sq, sa * sq
        rotation[:, 1, 0], rotation[:, 1, 1], rotation[:, 1, 2] = sq, ca * cq, -sa * cq
        rotation[:, 2, 1], rotation[:, 2, 2] = sa, ca
        current = current @ rotation
        cumulative.append(current)
    position = (cumulative[0] @ _LINKS[0] + cumulative[1] @ _LINKS[1] +
                cumulative[2] @ _LINKS[2] + cumulative[5] @ _LINKS[3])
    return position, cumulative[5], cumulative[4]


def components_in_board(joints_deg, profile, board):
    """每个包络部件在纸面坐标下的 (中心 N×3, 姿态 N×3×3, 半尺寸 3)，与 retreat_safety._box_in_board 相同。"""
    board = np.asarray(board, float)
    rb, tb = board[:3, :3], board[:3, 3]
    position, tcp, wrist = fk_batch(joints_deg)
    out = []
    for component in profile["components"]:
        frame = tcp if component["frame"] == "tcp" else wrist
        local = component.get("rotation_matrix")
        local = np.eye(3) if local is None else np.asarray(local, float)
        center = position + frame @ np.asarray(component["center_mm"], float)
        out.append((component, (center - tb) @ rb, rb.T @ frame @ local,
                    np.asarray(component["half_size_mm"], float)))
    return out


def boxes_intersect(center, rotation, half, obstacle_center, obstacle_half):
    """N 个 OBB 与一个纸面 AABB 的分离轴检查（15 条轴），返回 N 个布尔值；口径同 retreat_safety._boxes_intersect。"""
    delta = np.asarray(obstacle_center, float) - center
    obstacle_half = np.asarray(obstacle_half, float)
    box_axes = np.swapaxes(rotation, 1, 2)                 # box_axes[:, j] = rotation[:, :, j]
    n = len(center)
    axes = [np.broadcast_to(np.eye(3)[k], (n, 3)) for k in range(3)]
    axes += [box_axes[:, j] for j in range(3)]
    for j in range(3):
        for k in range(3):
            axes.append(np.cross(box_axes[:, j], np.eye(3)[k]))
    separated = np.zeros(n, bool)
    for axis in axes:
        valid = np.einsum("ni,ni->n", axis, axis) >= 1e-12
        distance = np.abs(np.einsum("ni,ni->n", delta, axis))
        radius = np.einsum("j,nj->n", half, np.abs(np.einsum("nji,ni->nj", box_axes, axis)))
        obstacle_radius = np.abs(axis) @ obstacle_half
        separated |= valid & (distance > radius + obstacle_radius + 1e-7)
    return ~separated


def check_poses(joints_deg, board, profile, sampling_margin_mm=0.0):
    """整段逐点的 check_pose。返回 (第一个不安全点的序号或 None, 该点原因列表, 全段最小净空)。

    与逐点调用一致：包络模板不合格直接返回原因；第一个超限 / 非有限关节角之前的点都安全时抛 ValueError（同 joints()）。"""
    reasons = profile_block_reasons(profile)
    if reasons:
        return 0, reasons, None
    q = np.asarray(joints_deg, float)
    sampling = float(sampling_margin_mm)
    if not math.isfinite(sampling):
        raise ValueError("采样余量必须为有限数值")
    if sampling < 0.0:
        raise ValueError("采样余量不能为负")
    bad_joint = ~np.isfinite(q).all(axis=1) | np.any((q < _JOINT_MIN) | (q > _JOINT_MAX), axis=1)
    first_bad_joint = int(np.argmax(bad_joint)) if bad_joint.any() else None
    if first_bad_joint is not None:
        q = q[:first_bad_joint]
    bounds = profile["cube_bounds_board_mm"]
    margin = profile["clearance_margin_mm"] + profile["geometry_uncertainty_mm"] + sampling
    obstacle_center = [(bounds[i + 3] + bounds[i]) / 2.0 for i in range(3)]
    obstacle_half = [(bounds[i + 3] - bounds[i]) / 2.0 + margin for i in range(3)]
    per_component = []
    minimum = np.full(len(q), np.inf)
    if len(q):
        for component, center, rotation, half in components_in_board(q, profile, board):
            lowest = -center[:, 2] - np.abs(rotation[:, 2, :]) @ half
            minimum = np.minimum(minimum, lowest)
            carried = component.get("role") == "carried_object"
            low = lowest < (0.0 if carried else margin)
            hit = (np.zeros(len(q), bool) if carried else
                   boxes_intersect(center, rotation, half, obstacle_center, obstacle_half))
            per_component.append((component["name"], low, hit))
    unsafe = np.zeros(len(q), bool)
    for _, low, hit in per_component:
        unsafe |= low | hit
    if unsafe.any():
        index = int(np.argmax(unsafe))
        found = []
        for name, low, hit in per_component:
            if low[index]:
                found.append("board_clearance:" + name)
            if hit[index]:
                found.append("cube_sweep:" + name)
        return index, found, float(minimum[:index + 1].min())
    if first_bad_joint is not None:
        if not np.isfinite(np.asarray(joints_deg, float)[first_bad_joint]).all():
            raise ValueError("关节角必须为有限数值")
        raise ValueError("关节角超限")
    return None, [], float(minimum.min()) if len(minimum) else float("inf")


def first_obstacle_hit(joints_deg, profile, board, obstacles, obstacle_half):
    """整段 × 每个部件 × 每个其他物块（纸面 AABB 中心）：返回第一处相交的 (样本序号, 部件名, 物块键) 或 None。

    遍历顺序同 auto_grasp._validate_obstacle_path：先样本，再部件，再物块。"""
    if not obstacles or not len(joints_deg):
        return None
    best = None
    for c_index, (component, center, rotation, half) in enumerate(components_in_board(joints_deg, profile, board)):
        for o_index, (key, obstacle) in enumerate(obstacles.items()):
            hit = boxes_intersect(center, rotation, half, np.asarray(obstacle, float)[:3], obstacle_half)
            if hit.any():
                order = (int(np.argmax(hit)), c_index, o_index)
                if best is None or order < best[0]:
                    best = (order, component["name"], key)
    if best is None:
        return None
    return best[0][0], best[1], best[2]
