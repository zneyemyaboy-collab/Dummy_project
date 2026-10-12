"""自动退避离线回归：所有控制对象均为桩，不连接串口。"""

import copy
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from canmv import retreat_runner
from canmv.retreat_safety import (
    board_transform, check_pose, profile_block_reasons, validate_path, _boxes_intersect,
)
from tools.calibration.plan_gripper_retreat import plan_retreat


Q = [9.572624, 53.43886, 90.44536, 2.751609, -.1672031, 1.188281]
OFFSET = [3.697264258921656, 7.749483563036762, 133.5363088167602]
# 虚拟板放到机器人下方500mm；虚拟方块远离路径。这不是现场安全证明。
BOARD = [[1., 0., 0., 0.], [0., -1., 0., 0.],
         [0., 0., -1., -500.], [0., 0., 0., 1.]]


def profile():
    components = []
    for name, center in (("left_finger", [-30., 0., 80.]),
                         ("right_finger", [30., 0., 80.]),
                         ("gripper_body", [0., 0., 30.]),
                         ("camera", [0., 20., 0.])):
        components.append({"name": name,
                           "frame": "wrist_before_j6" if name == "camera" else "tcp",
                           "center_mm": center, "half_size_mm": [5., 5., 5.]})
    return {"measured": True, "measurement_source": "synthetic_offline_fixture_only",
            "workspace_clear_confirmed": True, "arm_and_self_collision_reviewed": True,
            "cube_stationary_confirmed": True, "components": components,
            "cube_bounds_board_mm": [1000., 1000., -25., 1025., 1025., 0.],
            "clearance_margin_mm": 1., "geometry_uncertainty_mm": 1.}


class FakeClock:
    def __init__(self):
        self.now = 0

    def __call__(self):
        return self.now

    def sleep(self, delay):
        self.now += delay


class FakeRobot:
    def __init__(self, mode="normal"):
        self.feedback = list(Q)
        self.commands = []
        self.parameters = []
        self.mode = mode

    def joint_angles(self, *args):
        return list(self.feedback)

    def move_j(self, *target):
        self.commands.append(list(target))
        if self.mode != "stall":
            self.feedback = list(target)
        if self.mode == "held_drift" and len(self.commands) == 1:
            self.feedback[1] += .3
        return True

    def set_joint_speed(self, value):
        self.parameters.append(("speed", value))
        return None

    def set_joint_acc(self, value):
        self.parameters.append(("acc", value))
        return None


class FakeController:
    state = "READY"

    def __init__(self, mode="normal"):
        self.robot = FakeRobot(mode)
        self.armed = False
        self.disarmed = False

    def authorization_status(self, **kwargs):
        return {"motion_armed": self.armed, "maintenance_armed": False}

    def robot_api(self):
        return self.robot

    def arm_motion(self, token, timeout):
        assert token == "I_UNDERSTAND_MOTION"
        self.armed = True

    def disarm(self):
        self.armed, self.disarmed = False, True


class SafeRetreatTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.short_plan = plan_retreat(Q, OFFSET, BOARD, 1., profile())

    def execute(self, plan=None, fake=None, **kwargs):
        fake = fake or FakeController()
        clock = FakeClock()
        result = retreat_runner.execute(
            plan or copy.deepcopy(self.short_plan),
            confirm=retreat_runner.CONFIRM_TOKEN, controller=fake,
            hold_state="HOLD_CURRENT_ALL_AXES", clock=clock,
            sleep_ms=clock.sleep, offline_active=kwargs.pop("offline_active", lambda: False), **kwargs)
        return result, fake

    def test_numerical_lift_keeps_j2_j4_and_accepted_j6_not_zero(self):
        plan = plan_retreat(Q, OFFSET, BOARD, 40., None)
        self.assertAlmostEqual(plan["safety_checks"]["actual_lift_mm"], 40., places=5)
        self.assertLess(plan["safety_checks"]["maximum_center_lateral_sweep_mm"], .25)
        self.assertFalse(plan["execution_allowed"])
        for q in plan["waypoints"]:
            for axis in (1, 3, 5):
                self.assertEqual(q[axis], Q[axis])
        self.assertGreater(abs(plan["target_joints_deg"][4] - Q[4]), 20.)

    def test_missing_profile_cannot_arm_or_move(self):
        fake = FakeController()
        plan = copy.deepcopy(self.short_plan)
        plan["collision_profile"] = None
        plan["execution_allowed"] = True  # 伪造JSON布尔值不能绕过重算。
        with self.assertRaises(ValueError):
            self.execute(plan, fake)
        self.assertEqual(fake.robot.commands, [])
        self.assertFalse(fake.armed)
        self.assertEqual(fake.robot.parameters, [])

    def test_profile_requires_all_tool_parts_and_real_measurement(self):
        p = profile()
        p["measured"] = False
        self.assertIn(
            "collision_envelope_not_measured_or_conservatively_verified",
            profile_block_reasons(p))
        p = profile()
        p["components"][3] = dict(p["components"][0])
        self.assertIn("missing_or_duplicate_tool_components", profile_block_reasons(p))

    def test_negative_size_nan_and_mirror_board_rejected(self):
        p = profile()
        p["components"][0]["half_size_mm"] = [-1., 1., 1.]
        self.assertIn("invalid_collision_profile_dimensions", profile_block_reasons(p))
        bad = copy.deepcopy(self.short_plan)
        bad["waypoints"][0][0] = float("nan")
        with self.assertRaises(ValueError):
            validate_path(bad)
        with self.assertRaises(ValueError):
            board_transform([[1., 0., 0., 0.], [0., 1., 0., 0.],
                             [0., 0., -1., 0.], [0., 0., 0., 1.]])

    def test_j2_or_j6_change_cannot_be_hidden_by_safety_flags(self):
        for axis in (1, 5):
            bad = copy.deepcopy(self.short_plan)
            bad["waypoints"][0][axis] += .01
            with self.assertRaises(ValueError):
                validate_path(bad)

    def test_tool_box_below_board_blocks_execution(self):
        p = profile()
        p["components"][0]["half_size_mm"] = [250., 250., 250.]
        close_board = copy.deepcopy(BOARD)
        close_board[2][3] = 0.
        check = check_pose(Q, close_board, p)
        self.assertFalse(check["safe"])
        self.assertIn("board_clearance:left_finger", check["reasons"])

    def test_rotated_box_cube_collision_uses_sat(self):
        c = 2 ** -.5
        rotation = [[c, -c, 0.], [c, c, 0.], [0., 0., 1.]]
        self.assertTrue(_boxes_intersect([0., 0., 0.], rotation, [2., .2, .2],
                                        [1.1, 1.1, 0.], [.1, .1, .1]))
        self.assertFalse(_boxes_intersect([0., 0., 0.], rotation, [2., .2, .2],
                                         [-1.1, 1.1, 0.], [.1, .1, .1]))

    def test_void_speed_and_acceleration_returns_are_not_failures(self):
        result, fake = self.execute()
        self.assertEqual(result["state"], "COMPLETE_LIFT_ONLY")
        self.assertEqual(result["completed_segments"], len(self.short_plan["waypoints"]))
        self.assertTrue(fake.disarmed)
        self.assertEqual(fake.robot.parameters, [("speed", 1.), ("acc", 3.)])
        self.assertFalse(result["motor_enable_changes_sent"])
        self.assertFalse(result["gripper_commands_sent"])

    def test_j2_drift_holds_feedback_without_disabling(self):
        result, fake = self.execute(fake=FakeController("held_drift"))
        self.assertEqual(result["state"], "FAILED_HOLD_REQUESTED")
        self.assertEqual(result["reason"], "held_axis_drift_J2_J4_J6")
        self.assertTrue(result["hold_command_accepted"])
        self.assertEqual(fake.robot.commands[-1], result["hold_joints_deg"])
        self.assertFalse(result["motor_enable_changes_sent"])

    def test_stall_holds_instead_of_continuing_to_next_segment(self):
        result, fake = self.execute(fake=FakeController("stall"))
        self.assertEqual(result["reason"], "segment_no_progress")
        self.assertEqual(result["completed_segments"], 0)
        self.assertEqual(len(fake.robot.commands), 2)
        self.assertEqual(fake.robot.commands[-1], Q)

    def test_stale_start_cannot_arm_or_move(self):
        fake = FakeController()
        fake.robot.feedback[0] += .2
        result, fake = self.execute(fake=fake)
        self.assertEqual(result["state"], "PRECHECK_BLOCKED")
        self.assertEqual(fake.robot.commands, [])
        self.assertFalse(fake.armed)

    def test_offline_marker_blocks_before_motion(self):
        fake = FakeController()
        with self.assertRaises(ValueError):
            self.execute(fake=fake, offline_active=lambda: True)
        self.assertEqual(fake.robot.commands, [])
        self.assertFalse(fake.armed)


if __name__ == "__main__":
    unittest.main()
