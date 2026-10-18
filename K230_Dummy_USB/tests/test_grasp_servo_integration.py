"""抓取流程里的视觉伺服斜向接近（离线：真实规划 + 模拟串口，不访问硬件）。"""
import pathlib
import sys
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402
from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.grasp.grasp_planner import GraspPreflightError, load_board_transform, solve_position_ik  # noqa: E402
from tools.servo import approach_servo as ap  # noqa: E402

BOARD = load_board_transform()
OBS = np.asarray(ag.BOARD_OBSERVATION_POSES[0], float)
_CACHE = {}


def fit(xy=(129.0, 91.0), yaw=0.0, inside=True):
    return {"board_top_center_mm": [xy[0], xy[1], -25.0], "cube_yaw_deg": yaw, "footprint_inside_board": inside}


def runner():
    r = ag.GraspRunner(port=None, emit=lambda *a, **k: None)
    r.approach_mode = "servo"
    for name in ("move", "lock", "arm", "stop_vision", "start_vision", "mark"):
        setattr(r, name, mock.Mock(name=name))
    return r


def servo_plan():
    if "plan" not in _CACHE:
        profile = ag.require_operator_override_evidence()
        _CACHE["plan"] = runner()._plan_servo_approach(fit(), OBS, profile, BOARD, {})
    return _CACHE["plan"]


class PlanTests(unittest.TestCase):
    def test_mid_board_plan_uses_reference_and_passes(self):
        plan = servo_plan()
        ref = ap.load_reference(ap.REFERENCE_PATH)
        np.testing.assert_allclose(plan["params"]["feature"][-1], ref)
        self.assertEqual(plan["summary"]["points"], len(plan["params"]["q"]))
        self.assertGreater(plan["params"]["arm_s"], 60)

    def test_rejects_large_yaw_outside_board_and_unreachable(self):
        profile = ag.require_operator_override_evidence()
        r = runner()
        with self.assertRaisesRegex(GraspPreflightError, "偏航"):
            r._plan_servo_approach(fit(yaw=30.0), OBS, profile, BOARD, {})
        with self.assertRaisesRegex(GraspPreflightError, "纸面内"):
            r._plan_servo_approach(fit(inside=False), OBS, profile, BOARD, {})
        with self.assertRaisesRegex(GraspPreflightError, "斜向接近"):
            r._plan_servo_approach(fit((169.5, 16.3)), OBS, profile, BOARD, {})

    def test_yaw_is_taken_modulo_ninety(self):
        profile = ag.require_operator_override_evidence()
        with mock.patch.object(ap, "choose_path", return_value=(None, None)) as choose:
            with self.assertRaises(GraspPreflightError):
                runner()._plan_servo_approach(fit(yaw=88.0), OBS, profile, BOARD, {})
        self.assertAlmostEqual(choose.call_args[0][1], -2.0)


class ApproachTests(unittest.TestCase):
    def run_approach(self, board_result, here=None):
        plan = servo_plan()
        params = plan["params"]
        off = board_result.get("offset_mm", [0.0, 0.0])
        commanded = np.asarray(params["q"][-1]) + np.asarray(params["jq"][-1]) @ np.asarray(off)
        calls = []
        self.full = []
        r = runner()
        result = {}

        def board_call(port, call, timeout_s):
            calls.append(call.split("(")[0])
            self.full.append(call)
            return board_result if call.startswith("_ap_run") else {"retreated": True}
        with mock.patch.object(ap, "_board_call", side_effect=board_call), \
             mock.patch.object(ag, "_stable_joints", return_value=commanded if here is None else here):
            try:
                out = r._servo_approach("RED", plan, result)
            except GraspPreflightError as error:
                return r, calls, result, error
        return r, calls, result, out

    def test_converged_returns_measured_joints_and_rearms(self):
        n = len(servo_plan()["params"]["q"])
        r, calls, result, out = self.run_approach(
            {"status": "converged", "last_step": n - 1, "offset_mm": [0.3, 5.2], "final_err_px": .4})
        self.assertEqual(calls, ["_ap_run"])
        self.assertIsInstance(out, np.ndarray)
        r.lock.assert_called()
        r.stop_vision.assert_called()
        r.arm.assert_called_once()
        self.assertEqual(result["servo"]["status"], "converged")
        # 板端闭环不做退回（retreat=False），夹爪在电脑端闭合
        self.assertTrue(self.full[0].endswith(", False)"))
        self.assertNotIn("gripper", self.full[0])

    def test_not_converged_retreats_and_never_rearms(self):
        n = len(servo_plan()["params"]["q"])
        r, calls, result, error = self.run_approach(
            {"status": "not_converged", "last_step": n - 1, "offset_mm": [1.0, 1.0], "final_err_px": 3.0})
        self.assertIsInstance(error, GraspPreflightError)
        self.assertEqual(calls, ["_ap_run", "_ap_back"])
        r.arm.assert_not_called()
        self.assertIn("未闭合夹爪", str(error))

    def test_lost_target_mid_path_retreats(self):
        r, calls, result, error = self.run_approach(
            {"status": "lost", "last_step": 5, "offset_mm": [0.0, 0.0], "final_err_px": None})
        self.assertIsInstance(error, GraspPreflightError)
        self.assertEqual(calls, ["_ap_run", "_ap_back"])

    def test_board_error_does_not_try_to_move(self):
        r, calls, result, error = self.run_approach({"status": "error", "error": "timeout"})
        self.assertIsInstance(error, GraspPreflightError)
        self.assertEqual(calls, ["_ap_run"])
        self.assertIn("停在原地", str(error))

    def test_joint_mismatch_after_convergence_refuses_close(self):
        n = len(servo_plan()["params"]["q"])
        far = np.asarray(servo_plan()["params"]["q"][-1]) + 2.0
        r, calls, result, error = self.run_approach(
            {"status": "converged", "last_step": n - 1, "offset_mm": [0, 0], "final_err_px": .2}, here=far)
        self.assertIsInstance(error, GraspPreflightError)
        r.arm.assert_not_called()


class LiftTests(unittest.TestCase):
    def test_lifts_straight_up_then_returns_to_hover_and_restarts_vision(self):
        profile = ag.require_operator_override_evidence()
        p = (BOARD @ [129.0, 96.0, -28.0, 1])[:3]          # 伺服位：比开环夹取位偏 5 mm
        grasp = np.asarray(solve_position_ik(p, OBS, [0, 0, 125])["joints_deg"], float)
        hover_p = (BOARD @ [129.0, 91.0, -90.0, 1])[:3]
        hover = solve_position_ik(hover_p, grasp, [0, 0, 125])["joints_deg"]
        targets = {"command_board_mm": {"pregrasp": [129.0, 91.0, -90.0]}}
        r = runner()
        r._servo_lift("RED", grasp, {"pregrasp": {"joints_deg": hover}}, targets, profile, BOARD, {})
        lift = r.move.call_args_list[0][0][0]
        tcp = np.linalg.inv(BOARD) @ (np.asarray(forward_kinematics(lift)["T_base_tcp"]) @ [0, 0, 125, 1])
        np.testing.assert_allclose(tcp[:3], [129.0, 96.0, -90.0], atol=1.1)
        np.testing.assert_allclose(r.move.call_args_list[1][0][0], hover)
        r.start_vision.assert_called_once_with("RED")
        self.assertFalse(r.vision_stopped)


class CliTests(unittest.TestCase):
    def test_no_separate_servo_command_and_help_describes_servo(self):
        from cli.command import GRASP, INVALID, CommandParser
        from cli.command_registry import help_text

        parser = CommandParser()
        self.assertEqual(parser.parse("grasp servo red -8 45 85 2.74 10 0").action, INVALID)
        self.assertEqual(parser.parse("grasp override red -8 45 85 2.74 10 0").action, GRASP)
        self.assertIn("视觉伺服斜向接近", help_text("grasp yellow"))
        self.assertIn("视觉伺服斜向接近", help_text("grasp override yellow -8 45 85 2.74 10 0"))

    def test_cli_and_workbench_rely_on_run_default(self):
        for rel in ("cli/main.py", "workbench/link.py"):
            source = (ROOT / rel).read_text(encoding="utf-8")
            self.assertNotIn("approach=", source)


class RunArgumentTests(unittest.TestCase):
    def test_execute_defaults_to_servo_preview_to_direct(self):
        self.assertEqual(ag.resolve_approach(True), "servo")
        self.assertEqual(ag.resolve_approach(False), "direct")
        self.assertEqual(ag.resolve_approach(True, "direct"), "direct")
        with self.assertRaises(ValueError):
            ag.resolve_approach(True, "fast")
        with self.assertRaises(ValueError):
            ag.run("COM0", "RED", approach="fast")

    def test_default_runner_is_direct_until_run_sets_it(self):
        self.assertEqual(ag.GraspRunner(None, emit=lambda *a, **k: None).approach_mode, "direct")

    def test_open_loop_bias_trial_keeps_direct(self):
        source = (ROOT / "tools/servo/grasp_bias_trial.py").read_text(encoding="utf-8")
        self.assertIn('approach="direct"', source)

    def test_descend_stage_label_is_servo(self):
        from cli.task_logger import STAGES_EXECUTE
        self.assertEqual(dict(STAGES_EXECUTE)["DESCEND"], "闭环到夹取位")


if __name__ == "__main__":
    unittest.main()
