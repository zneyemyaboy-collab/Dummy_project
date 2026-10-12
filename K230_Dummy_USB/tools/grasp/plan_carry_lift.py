#!/usr/bin/env python3
"""Generate a fixed-J2/J4/J6 lift plan for an already closed gripper."""

from __future__ import annotations

import argparse
import copy
import json
import sys
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402
from tools.calibration.plan_gripper_retreat import plan_retreat  # noqa: E402
from tools.grasp.grasp_planner import (  # noqa: E402
    build_grasp_targets,
    plan_cartesian_descent,
    require_measured_collision_profile,
)
from tools.grasp.first_yellow_grasp import load_target_lock  # noqa: E402
from tools.grasp.tool_tcp import load_active_gripper_tcp  # noqa: E402


def build_carry_plan(start, target_lock: Path, lift_mm: float) -> dict:
    target = load_target_lock(target_lock)
    targets = build_grasp_targets(target)
    nominal = plan_cartesian_descent(targets, start)
    grasp_joints = nominal["descent"][-1]["joints_deg"]
    grasp_pose = forward_kinematics(grasp_joints)
    flange = np.asarray(grasp_pose["T_base_tcp"], dtype=float)
    board_data = json.loads(
        (ROOT / "calibration_data/results/board_in_base.json").read_text(encoding="utf-8"))
    board = np.asarray(board_data["T_base_board"], dtype=float)
    cube_board = np.asarray(
        targets["physical_board_mm"]["cube_center"] + [1.0], dtype=float)
    cube_base = (board @ cube_board)[:3]
    center_flange = flange[:3, :3].T @ (cube_base - flange[:3, 3])
    rotation_flange_cube = flange[:3, :3].T @ board[:3, :3]

    profile = copy.deepcopy(require_measured_collision_profile())
    profile["carrying_object"] = True
    profile["carry_model"] = "25mm cube rigidly attached at accepted grasp pose"
    # The original static obstacle has been picked up.  Keep a remote valid
    # AABB so generic tool checks remain fail-closed without double-counting it.
    profile["cube_bounds_board_mm"] = [
        10000.0, 10000.0, 10000.0, 10025.0, 10025.0, 10025.0]
    profile["components"].append({
        "name": "carried_yellow_cube",
        "role": "carried_object",
        "frame": "tcp",
        "center_mm": center_flange.tolist(),
        "half_size_mm": [12.5, 12.5, 12.5],
        "rotation_matrix": rotation_flange_cube.tolist(),
    })
    tcp = load_active_gripper_tcp()
    plan = plan_retreat(
        start, tcp["gripper_tcp_offset_tool_mm"], board.tolist(), lift_mm, profile)
    plan["gripper_must_remain_closed"] = True
    plan["source_target_lock"] = str(target_lock.resolve())
    plan["nominal_grasp_joints_deg"] = grasp_joints
    return plan


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start", nargs=6, type=float, required=True)
    parser.add_argument("--target-lock", type=Path, required=True)
    parser.add_argument("--lift", type=float, default=35.0)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    plan = build_carry_plan(args.start, args.target_lock, args.lift)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(plan, indent=2, ensure_ascii=False), encoding="utf-8")
    checks = plan["safety_checks"]
    print("CARRY_LIFT_PLAN_OK waypoints=%d lift=%.3fmm min_clearance=%.3fmm" %
          (len(plan["waypoints"]), checks["actual_lift_mm"],
           checks["minimum_tool_board_clearance_mm"]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
