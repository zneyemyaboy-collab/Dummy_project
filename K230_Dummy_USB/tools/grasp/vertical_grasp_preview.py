"""Read-only, assumption-labelled preview of a nearly vertical cube approach.

The gripper TCP and its closing axis are not physically accepted.  This tool
never opens a serial port, changes an active route, or authorizes motion.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import runpy

import numpy as np
from scipy.optimize import minimize

from tools.calibration.dummy_fk import forward_kinematics
from tools.grasp import auto_grasp as grasp
from tools.grasp.grasp_planner import JOINT_MAX, JOINT_MIN
from tools.grasp.plan_observation_views import DETECTOR_CONFIG, _view_quality


ROOT = Path(__file__).resolve().parents[2]
from tools.active_calibration import BOARD_IN_BASE_PATH  # noqa: E402
BOARD = BOARD_IN_BASE_PATH
TCP = ROOT / "calibration_data/results/gripper_tcp_active.json"
OBSERVATION = ROOT / "calibration_data/grasp_runs/pose6d/front_observation_yellow_20261011.json"
CAPTURES = [
    ROOT / "calibration_data/cube_pose/height_diagnosis_clear_cube_20261009/board_grasp_preview.json",
    ROOT / "calibration_data/grasp_runs/pose6d/20261010T175744Z_711db076/board_preview.json",
    ROOT / "calibration_data/grasp_runs/pose6d/20261010T181021Z_e5e1f4ca/board_preview.json",
]
JOINT_MARGIN_DEG = 5.0
POSITION_TOLERANCE_MM = 0.25


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _kinematics(q5: np.ndarray, offset: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    fk = forward_kinematics([*q5, 0.0])
    rotation = np.asarray(fk["rotation_matrix"], dtype=float)
    point = np.asarray(fk["position_mm"], dtype=float) + rotation @ offset
    return point, rotation[:, 2]


def solve_min_tilt(target_base_mm, board_down_base, assumed_offset_mm,
                   seeds=None, joint_margin_deg=JOINT_MARGIN_DEG):
    """Minimize tool-axis tilt subject to the physical center reaching XYZ."""
    target = np.asarray(target_base_mm, dtype=float)
    down = np.asarray(board_down_base, dtype=float)
    offset = np.asarray(assumed_offset_mm, dtype=float)
    if (target.shape != (3,) or down.shape != (3,) or offset.shape != (3,) or
            not np.isfinite(np.r_[target, down, offset]).all() or
            not 0.99 < np.linalg.norm(down) < 1.01):
        raise ValueError("输入位姿无效")
    down /= np.linalg.norm(down)
    lower = JOINT_MIN[:5] + joint_margin_deg
    upper = JOINT_MAX[:5] - joint_margin_deg
    initial = [np.asarray(q, dtype=float) for q in (seeds or [
        (0., 55., 40., 0., 70.),
        (0., 60., 65., 0., 60.),
        (0., 50., 100., 0., 10.),
        (0., 0., 150., 0., 60.),
    ])]

    def location(q):
        return _kinematics(q, offset)[0] - target

    def tilt_objective(q):
        return 1.0 - float(_kinematics(q, offset)[1] @ down)

    answers = []
    for seed in initial:
        result = minimize(
            tilt_objective, np.clip(seed, lower, upper), method="SLSQP",
            bounds=list(zip(lower, upper)),
            constraints=[{"type": "eq", "fun": location}],
            options={"maxiter": 220, "ftol": 1e-10},
        )
        point, direction = _kinematics(result.x, offset)
        error = float(np.linalg.norm(point - target))
        angle = math.degrees(math.acos(float(np.clip(direction @ down, -1., 1.))))
        answers.append((error, angle, result.x, bool(result.success)))
    feasible = [row for row in answers if row[0] <= POSITION_TOLERANCE_MM]
    best = min(feasible, key=lambda row: row[1]) if feasible else min(answers, key=lambda row: row[0])
    error, angle, q5, success = best
    return {
        "xyz_reached_under_assumption": bool(error <= POSITION_TOLERANCE_MM),
        "solver_success": success,
        "position_error_mm": error,
        "tilt_from_paper_normal_deg": angle,
        "joints_deg": [*q5.tolist(), 0.],
        "joint_margin_requested_deg": joint_margin_deg,
        "minimum_joint_margin_deg": float(np.min(np.r_[q5 - JOINT_MIN[:5], JOINT_MAX[:5] - q5])),
    }


def _board_point(transform, xy, height_above_paper_mm):
    return (transform @ np.array([xy[0], xy[1], -height_above_paper_mm, 1.]))[:3]


def preview():
    board = json.loads(BOARD.read_text(encoding="utf-8"))
    tcp = json.loads(TCP.read_text(encoding="utf-8"))
    observation = json.loads(OBSERVATION.read_text(encoding="utf-8"))
    camera_model = json.loads(grasp.MODEL_PATH.read_text(encoding="utf-8"))
    detector = runpy.run_path(str(DETECTOR_CONFIG))
    transform = np.asarray(board["T_base_board"], dtype=float)
    if (board.get("status") != "accepted" or transform.shape != (4, 4) or
            not np.isfinite(transform).all() or
            tcp.get("status") != "blocked_after_second_table_contact" or
            observation.get("execution_allowed") is not False):
        raise ValueError("只读预览输入状态与已审查的基线不一致")
    offset = np.asarray(tcp["gripper_tcp_offset_tool_mm"], dtype=float)
    down = transform[:3, 2]
    captures = []
    for path in CAPTURES:
        data = json.loads(path.read_text(encoding="utf-8"))
        if data.get("preview_valid") is not True or data.get("execution_allowed") is not False:
            raise ValueError("历史 6D 预览无效: " + str(path))
        geometry = data["geometry"]
        points = {
            name: solve_min_tilt(geometry[key], down, offset)
            for name, key in (("pregrasp", "pregrasp_base_mm"),
                              ("grasp_center", "proposed_grasp_center_base_mm"))
        }
        captures.append({"source": str(path), "board_xy_mm": geometry["top_board_mm"][:2],
                         "points": points})

    candidates = []
    for xy in ((40., 110.), (40., 120.), (40., 130.),
               (50., 110.), (50., 120.), (50., 130.)):
        points = {
            label: solve_min_tilt(_board_point(transform, xy, height), down, offset)
            for label, height in (("pregrasp_60mm_above_top", 85.),
                                  ("intermediate_30mm_above_top", 55.),
                                  ("grasp_center_1mm_above_top", 26.))
        }
        visibility = _view_quality(observation["primary"]["joints_deg"],
                                   [xy], camera_model, detector, "YELLOW")
        candidates.append({"board_xy_mm": list(xy), "points": points,
                           "primary_observation_projected_visible": bool(visibility["visible"][0]),
                           "primary_observation_margin_px": visibility["minimum_margin_px"],
                           "primary_observation_tag_edge_px": visibility["minimum_tag_edge_px"]})

    # A 5 mm point sequence is a geometric interpolation check only.  MoveJ
    # trajectories and the real tool/body envelope are not validated here.
    xy = (40., 120.)
    preferred_start = next(item for item in candidates if item["board_xy_mm"] == [40., 120.])
    waypoints = []
    prior = None
    maximum_joint_change = 0.
    maximum_midpoint_deviation = 0.
    for above_top in np.linspace(60., 1., 13):
        target = _board_point(transform, xy, 25. + above_top)
        seed = (preferred_start["points"]["pregrasp_60mm_above_top"]["joints_deg"][:5]
                if prior is None else prior["joints_deg"][:5])
        solved = solve_min_tilt(target, down, offset, seeds=[seed])
        if prior is not None:
            previous_q = np.asarray(prior["joints_deg"][:5], float)
            current_q = np.asarray(solved["joints_deg"][:5], float)
            maximum_joint_change = max(maximum_joint_change,
                                       float(np.max(np.abs(current_q - previous_q))))
            middle, _ = _kinematics((previous_q + current_q) / 2., offset)
            maximum_midpoint_deviation = max(maximum_midpoint_deviation, float(np.linalg.norm(
                middle - (np.asarray(prior["target_base_mm"]) + target) / 2.)))
        waypoint = {"above_top_mm": float(above_top),
                    "target_base_mm": target.tolist(), **solved}
        waypoints.append(waypoint)
        prior = waypoint

    return {
        "schema_version": 1,
        "mode": "vertical_grasp_geometry_preview_only",
        "execution_allowed": False,
        "actuation_enabled": False,
        "active_grasp_or_observation_route_changed": False,
        "physical_motion_tested": False,
        "tcp_status": tcp["status"],
        "assumed_gripper_offset_tool_mm": offset.tolist(),
        "board_normal_definition": "tool +Z aligned with paper +Z, toward tabletop",
        "joint_margin_deg": JOINT_MARGIN_DEG,
        "historical_cube_positions": captures,
        "nominal_25mm_cube_candidate_positions": candidates,
        "candidate_40_120_straight_descent_geometry": {
            "waypoints": waypoints,
            "maximum_joint_change_per_approximately_5mm_deg": maximum_joint_change,
            "maximum_joint_interpolation_midpoint_deviation_mm": maximum_midpoint_deviation,
            "movej_or_collision_path_accepted": False,
        },
        "source_sha256": {str(path): _sha(path)
                          for path in [BOARD, TCP, OBSERVATION, grasp.MODEL_PATH,
                                       DETECTOR_CONFIG, *CAPTURES]},
        "limitations": [
            "125 mm TCP 仅为碰板后失效的旧假设；本报告不是运动参数",
            "夹爪闭合轴、指尖接触高度及相机/支架完整碰撞包络未验收",
            "候选区域只有相机投影可见性预估，未实拍验证",
            "13 个关节端点的数学插值不能证明固件 MoveJ 轨迹或避障安全",
            "现有基座绝对定位精度与关节反馈仍未通过抓取放行",
        ],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = preview()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print("read-only preview:", args.output)
    print("execution_allowed=False")


if __name__ == "__main__":
    main()
