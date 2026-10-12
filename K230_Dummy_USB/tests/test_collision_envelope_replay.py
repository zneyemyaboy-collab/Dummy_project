"""Replay observed grasp geometry without connecting to the robot."""

import copy
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from canmv.dummy_interface import JOINT_LIMITS_DEG
from canmv.retreat_safety import (
    JOINT_MIN as RETREAT_JOINT_MIN, check_pose, profile_block_reasons,
)
from cli.command import CommandParser, INVALID, SEND
from tools.calibration.execute_joint_path import JOINT_MIN as CALIBRATION_JOINT_MIN
from tools.calibration.plan_pivot_joint import JOINT_MIN as PIVOT_JOINT_MIN
from tools.calibration.preview_gripper_approach import JOINT_MIN as PREVIEW_JOINT_MIN
from tools.grasp.auto_grasp import (JOINT_MIN as AUTO_GRASP_JOINT_MIN,
                                   require_operator_override_evidence)
from tools.grasp.grasp_planner import (
    GraspPreflightError, JOINT_MIN as PLANNER_JOINT_MIN,
    validate_collision_path,
)


PROFILE = ROOT / "calibration_data/gripper_tcp/first_grasp_conservative_profile.json"
SECOND_GRASP = ROOT / "calibration_data/recalibration_20261005/resume_20261005/second_grasp/second_grasp_plan.json"
CURRENT_BOARD = ROOT / "calibration_data/results/board_in_base_vision_active.json"


class CollisionEnvelopeReplayTests(unittest.TestCase):
    def test_j2_lower_limit_is_minus_75_across_all_entry_points(self):
        self.assertEqual(JOINT_LIMITS_DEG[1][0], -75.0)
        for lower_limits in (
                RETREAT_JOINT_MIN, CALIBRATION_JOINT_MIN,
                PIVOT_JOINT_MIN, PREVIEW_JOINT_MIN,
                AUTO_GRASP_JOINT_MIN, PLANNER_JOINT_MIN):
            self.assertEqual(float(lower_limits[1]), -75.0)
        parser = CommandParser()
        self.assertEqual(parser.parse("movej 0 -75 90 0 0 0").action, SEND)
        self.assertEqual(parser.parse("movej 0 -75.01 90 0 0 0").action, INVALID)

    def test_invalidated_physical_profile_fails_closed(self):
        profile = json.loads(PROFILE.read_text(encoding="utf-8"))
        self.assertIn(
            "collision_envelope_not_measured_or_conservatively_verified",
            profile_block_reasons(profile))

    def test_historical_grasp_passes_model_but_larger_finger_is_blocked(self):
        record = json.loads(SECOND_GRASP.read_text(encoding="utf-8"))
        profile = json.loads(PROFILE.read_text(encoding="utf-8"))
        # Mathematical sensitivity probe only; this copy is never saved as an
        # accepted physical measurement or uploaded to the controller.
        profile.update(measured=True, measurement_source="offline_sensitivity_probe")
        x, y = record["cube_top_center_board_mm"][:2]
        targets = {"physical_board_mm": {"cube_center": [x, y, -12.5]}}
        plan = {
            "pregrasp": {"joints_deg": record["hover_joints_deg"]},
            "descent": [{"joints_deg": record["grasp_joints_deg"]}],
            "lift": {"joints_deg": record["hover_joints_deg"]},
        }
        tcp = {"gripper_tcp_offset_tool_mm": [0, 0, 125]}
        with patch("tools.grasp.grasp_planner.load_active_gripper_tcp", return_value=tcp):
            result = validate_collision_path(
                plan, targets, record["image_joints_deg"], profile)
            self.assertGreater(result["minimum_tool_board_clearance_mm"], 12.0)
            self.assertLess(result["minimum_tool_board_clearance_mm"], 13.0)

            larger_finger = copy.deepcopy(profile)
            larger_finger["components"][0]["half_size_mm"][2] += 10.0
            with self.assertRaisesRegex(GraspPreflightError, "left_finger"):
                validate_collision_path(
                    plan, targets, record["image_joints_deg"], larger_finger)

    def test_previous_physical_contact_pose_is_rejected_by_current_board(self):
        # This pose physically touched the table under the superseded board
        # transform.  The replacement board transform must not clear it.
        contact_joints = [
            0.5063906, 51.68316, 83.86158,
            2.739094, 9.370546, -7.832813,
        ]
        profile = json.loads(PROFILE.read_text(encoding="utf-8"))
        profile.update(measured=True, measurement_source="offline_contact_replay_only")
        board = json.loads(CURRENT_BOARD.read_text(encoding="utf-8"))
        result = check_pose(contact_joints, board["T_base_board"], profile)
        self.assertFalse(result["safe"])
        self.assertIn("board_clearance:left_finger", result["reasons"])
        self.assertIn("board_clearance:right_finger", result["reasons"])

    def test_operator_override_keeps_sweep_guard_and_rejects_contact_replay(self):
        profile = require_operator_override_evidence()
        board = json.loads(CURRENT_BOARD.read_text(encoding="utf-8"))
        contact_joints = [0.5063906, 51.68316, 83.86158,
                          2.739094, 9.370546, -7.832813]
        result = check_pose(contact_joints, board["T_base_board"], profile)
        self.assertFalse(result["safe"])
        self.assertIn("board_clearance:left_finger", result["reasons"])
        record = json.loads(SECOND_GRASP.read_text(encoding="utf-8"))
        x, y = record["cube_top_center_board_mm"][:2]
        targets = {"physical_board_mm": {"cube_center": [x, y, -12.5]}}
        plan = {
            "pregrasp": {"joints_deg": record["hover_joints_deg"]},
            "descent": [{"joints_deg": record["grasp_joints_deg"]}],
            "lift": {"joints_deg": record["hover_joints_deg"]},
        }
        valid = validate_collision_path(plan, targets, record["image_joints_deg"], profile)
        self.assertGreater(valid["minimum_tool_board_clearance_mm"], 10.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
