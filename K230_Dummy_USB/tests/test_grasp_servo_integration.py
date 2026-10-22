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
        # 10-22 起末段目标 = 本次模型预测 + 参考帧处的模型偏差（不再一律对到参考帧像素）
        bias = ap.load_reference_bias(ap.REFERENCE_PATH)
        np.testing.assert_allclose(plan["params"]["feature"][-1],
                                   np.asarray(plan["params"]["feature_model"][-1]) + bias)
        self.assertEqual(plan["summary"]["reference_bias_px"], bias.tolist())
        self.assertEqual(plan["summary"]["points"], len(plan["params"]["q"]))
        self.assertGreater(plan["params"]["arm_s"], 60)

    def test_rejects_large_yaw_outside_board_and_unreachable(self):
        profile = ag.require_operator_override_evidence()
        r = runner()
        with self.assertRaisesRegex(GraspPreflightError, "偏航"):
            r._plan_servo_approach(fit(yaw=40.0), OBS, profile, BOARD, {})
        # 偏航 30° 不再被偏航上限拦，但方块外接宽度变大，±10 mm 修正范围内手指会碰到它：碰撞检查拦
        with self.assertRaisesRegex(GraspPreflightError, "碰到目标方块"):
            r._plan_servo_approach(fit(yaw=30.0), OBS, profile, BOARD, {})
        with self.assertRaisesRegex(GraspPreflightError, "纸面内"):
            r._plan_servo_approach(fit(inside=False), OBS, profile, BOARD, {})
        with self.assertRaisesRegex(GraspPreflightError, "斜向接近"):
            r._plan_servo_approach(fit((169.5, 16.3)), OBS, profile, BOARD, {})

    def test_yaw_is_taken_modulo_ninety(self):
        profile = ag.require_operator_override_evidence()
        with mock.patch.object(ap, "choose_path", return_value=(None, None)) as choose, \
                mock.patch.object(ap, "visible_paths", return_value=iter(())):      # 第二轮补查起点也没有
            with self.assertRaises(GraspPreflightError):
                runner()._plan_servo_approach(fit(yaw=88.0), OBS, profile, BOARD, {})
        self.assertAlmostEqual(choose.call_args[0][1], -2.0)

    def test_fallback_start_is_tried_only_after_first_pass_fails(self):
        # 10-23：靠底座一排第一轮（每档高度第一条可见路径）修正满幅超限，第二轮补查更短更低的起点；
        # 第一轮能过的格子不进第二轮，路径与 10-22 之前相同。check_plan 用桩，只验证选择顺序（与摆放无关）
        profile = ag.require_operator_override_evidence()
        fallback = [tuple(map(float, s)) for s in ap.FALLBACK_START_CANDIDATES]

        def only_fallback(steps, *a, **k):
            return [] if (steps[0]["back_mm"], steps[0]["height_mm"]) in fallback else ["修正满幅超限"]

        with mock.patch.object(ap, "check_plan", side_effect=only_fallback), \
                mock.patch.object(ap, "choose_final_roll"):
            steps, start, problems = ap.choose_checked_path(fit()["board_top_center_mm"][:2], 0.0, OBS, profile,
                                                            ag.SERVO_MAX_MM, board=BOARD, obstacles={}, start=OBS)
        self.assertEqual(problems, [])
        self.assertIn(start, ap.FALLBACK_START_CANDIDATES)
        with mock.patch.object(ap, "check_plan", return_value=[]), mock.patch.object(ap, "choose_final_roll"), \
                mock.patch.object(ap, "visible_paths", wraps=ap.visible_paths) as second:
            steps, start, problems = ap.choose_checked_path(fit()["board_top_center_mm"][:2], 0.0, OBS, profile,
                                                            ag.SERVO_MAX_MM, board=BOARD, obstacles={}, start=OBS)
        self.assertNotIn(start, ap.FALLBACK_START_CANDIDATES)
        self.assertFalse(any(call.kwargs.get("candidates") == ap.FALLBACK_START_CANDIDATES
                             for call in second.call_args_list))


class ApproachTests(unittest.TestCase):
    EVENTS = [{"t": 300, "k": 0, "s": "APPROACH", "q": [0.0] * 6, "why": "align", "v": None},
              {"t": 900, "k": 3, "s": "TRACK", "q": [0.0] * 6, "why": "moving", "v": 5.2}]

    def run_approach(self, board_result, here=None, reacquire=True):
        plan = dict(servo_plan())
        if reacquire:
            plan.update(return_joints=OBS.tolist(), board=BOARD, profile=ag.require_operator_override_evidence(),
                        obstacles={})
        params = plan["params"]
        off = board_result.get("offset_mm", [0.0, 0.0])
        commanded = np.asarray(params["q"][-1]) + np.asarray(params["jq"][-1]) @ np.asarray(off)
        calls = []
        self.full = []
        self.forwarded = []
        r = runner()
        r.on_servo_event = lambda event, text: self.forwarded.append((event, text))
        result = {}

        def board_call(port, call, timeout_s, on_event=None):
            calls.append(call.split("(")[0])
            self.full.append(call)
            if call.startswith("_ap_run"):
                for event in self.EVENTS:
                    on_event(dict(event))
                return board_result
            return {"retreated": True}
        if here is None:
            here = commanded if board_result.get("status") == "converged" else params["q"][0]
        with mock.patch.object(ap, "_board_call", side_effect=board_call), \
             mock.patch.object(ag, "_stable_joints", return_value=np.asarray(here, float)):
            try:
                out = r._servo_approach("RED", plan, result)
            except GraspPreflightError as error:
                return r, calls, result, error
        return r, calls, result, out

    def test_converged_returns_measured_joints_and_rearms(self):
        n = len(servo_plan()["params"]["q"])
        r, calls, result, out = self.run_approach(
            {"status": "converged", "last_step": n - 1, "offset_mm": [0.3, 5.2], "final_err_px": .4,
             "since_final_ms": 300})
        self.assertEqual(calls, ["_ap_run"])
        self.assertIsInstance(out, np.ndarray)
        r.lock.assert_called()
        r.stop_vision.assert_called()
        r.arm.assert_called_once()
        self.assertEqual(result["servo"]["status"], "converged")
        # 板端闭环不做退回（retreat=False），夹爪在电脑端闭合
        self.assertTrue(self.full[0].endswith(", False)"))
        self.assertNotIn("gripper", self.full[0])

    def test_board_events_are_forwarded_live_and_kept_in_record(self):
        n = len(servo_plan()["params"]["q"])
        r, calls, result, out = self.run_approach(
            {"status": "converged", "last_step": n - 1, "offset_mm": [0, 0], "final_err_px": .4, "log": [(0,)]})
        self.assertEqual([e["why"] for e, _ in self.forwarded], ["align", "moving"])
        self.assertIn("暂停接近", self.forwarded[1][1])
        self.assertEqual(len(result["servo"]["events"]), 2)
        self.assertEqual(r.outcome["servo"]["log"], [(0,)])

    def test_not_converged_retreats_returns_to_observation_and_requests_reacquire(self):
        n = len(servo_plan()["params"]["q"])
        r, calls, result, error = self.run_approach(
            {"status": "not_converged", "why": "not_converged", "why_value": 3.0, "state": "APPROACH",
             "last_step": n - 1, "offset_mm": [1.0, 1.0], "final_err_px": 3.0, "log": [(15, 3.0, 0.0, 1, 1)]})
        self.assertIsInstance(error, ag.ServoReacquire)
        self.assertEqual(calls, ["_ap_run", "_ap_back"])
        self.assertIn("未闭合夹爪", str(error))
        # 退回接近起点后回定位观察位（唯一一次 arm 就是这段回位移动）
        np.testing.assert_allclose(r.move.call_args_list[-1][0][0], OBS)
        r.arm.assert_called_once()
        # 失败时逐点日志与事件都保留在记录里
        self.assertEqual(r.outcome["servo"]["log"], [(15, 3.0, 0.0, 1, 1)])
        self.assertEqual(len(r.outcome["servo"]["events"]), 2)
        self.assertTrue(r.outcome["servo"]["returned_to_observation"])

    def test_target_moved_out_of_range_reacquires(self):
        r, calls, result, error = self.run_approach(
            {"status": "replan", "why": "replan", "why_value": 9.4, "state": "APPROACH",
             "last_step": 6, "offset_mm": [0.5, 4.0]})
        self.assertIsInstance(error, ag.ServoReacquire)
        self.assertIn("超出跟随范围", str(error))
        self.assertIn("_ap_back", self.full[1])
        self.assertIn("[0.5, 4.0], 6,", self.full[1])

    def test_lost_target_mid_path_retreats(self):
        r, calls, result, error = self.run_approach(
            {"status": "lost", "why": "lost", "why_value": 2600, "last_step": 5, "offset_mm": [0.0, 0.0]})
        self.assertIsInstance(error, ag.ServoReacquire)
        self.assertEqual(calls, ["_ap_run", "_ap_back"])

    def test_without_return_pose_stops_after_retreat(self):
        r, calls, result, error = self.run_approach(
            {"status": "lost", "why": "lost", "last_step": 5, "offset_mm": [0.0, 0.0]}, reacquire=False)
        self.assertIsInstance(error, GraspPreflightError)
        self.assertNotIsInstance(error, ag.ServoReacquire)
        self.assertEqual(calls, ["_ap_run", "_ap_back"])
        r.arm.assert_not_called()

    def test_retreat_not_reaching_start_stops_in_place(self):
        far = np.asarray(servo_plan()["params"]["q"][0]) + 5.0
        r, calls, result, error = self.run_approach(
            {"status": "replan", "why": "replan", "last_step": 6, "offset_mm": [0, 0]}, here=far)
        self.assertNotIsInstance(error, ag.ServoReacquire)
        self.assertIn("不在接近起点", str(error))
        r.arm.assert_not_called()

    def test_board_error_does_not_try_to_move(self):
        r, calls, result, error = self.run_approach({"status": "error", "error": "timeout"})
        self.assertIsInstance(error, GraspPreflightError)
        self.assertNotIsInstance(error, ag.ServoReacquire)
        self.assertEqual(calls, ["_ap_run"])
        self.assertIn("停在原地", str(error))

    def test_board_error_keeps_partial_log(self):
        r, calls, result, error = self.run_approach(
            {"status": "error", "error": "wait joints timeout", "partial": None})
        self.assertEqual(r.outcome["servo"]["error"], "wait joints timeout")
        self.assertEqual(len(r.outcome["servo"]["events"]), 2)

    def test_joint_mismatch_after_convergence_refuses_close(self):
        n = len(servo_plan()["params"]["q"])
        far = np.asarray(servo_plan()["params"]["q"][-1]) + 2.0
        r, calls, result, error = self.run_approach(
            {"status": "converged", "last_step": n - 1, "offset_mm": [0, 0], "final_err_px": .2}, here=far)
        self.assertIsInstance(error, GraspPreflightError)
        r.arm.assert_not_called()


class CloseGateTests(unittest.TestCase):
    def gate(self, done_ago_s, since_final_s=0.0):
        plan = dict(servo_plan(), return_joints=OBS.tolist(), board=BOARD,
                    profile=ag.require_operator_override_evidence(), obstacles={})
        r = runner()
        r._servo_done_at = None if done_ago_s is None else ag.time.monotonic() - done_ago_s
        r._servo_since_final_s = since_final_s
        r.servo_attempts = [{"status": "converged"}]
        calls = []
        last = plan["params"]["q"][-1]
        with mock.patch.object(ap, "_board_call", side_effect=lambda port, call, timeout_s, on_event=None:
                               calls.append(call) or {"retreated": True}), \
             mock.patch.object(ag, "_stable_joints", return_value=np.asarray(plan["params"]["q"][0])):
            try:
                r._servo_close_gate(plan, [0.0, 0.0])
            except GraspPreflightError as error:
                return r, calls, error, last
        return r, calls, None, last

    def test_fresh_convergence_allows_close(self):
        r, calls, error, _ = self.gate(.4, .3)
        self.assertIsNone(error)
        self.assertEqual(calls, [])
        self.assertAlmostEqual(r.outcome["servo_close_age_s"], .7, delta=.1)

    def test_stale_convergence_retreats_without_closing(self):
        r, calls, error, _ = self.gate(2.5, 1.0)
        self.assertIsInstance(error, ag.ServoReacquire)
        self.assertIn("可能已变", str(error))
        self.assertEqual(len(calls), 1)
        self.assertTrue(calls[0].startswith("_ap_back"))
        self.assertIn(", %d," % (len(servo_plan()["params"]["q"]) - 1), calls[0])

    def test_missing_convergence_record_refuses(self):
        r, calls, error, _ = self.gate(None)
        self.assertIsInstance(error, GraspPreflightError)


class ReacquireLoopTests(unittest.TestCase):
    def run_with(self, outcomes):
        import json
        import tempfile

        seen = []

        def workflow(runner, *args):
            seen.append(1)
            item = outcomes[len(seen) - 1]
            if isinstance(item, BaseException):
                raise item
            return item
        with tempfile.TemporaryDirectory() as directory, mock.patch.object(ag, "enter_friendly_repl"), \
                mock.patch.object(ag, "require_no_board_alignment_hold"), \
                mock.patch.object(ag, "require_execution_evidence", return_value={}), \
                mock.patch.object(ag, "recent_stable_observation_pose", return_value=None), \
                mock.patch.object(ag.GraspRunner, "workflow", autospec=True, side_effect=workflow), \
                mock.patch.object(ag.GraspRunner, "recover"), \
                mock.patch.object(ag.GraspRunner, "stop_vision", return_value=True):
            try:
                out = ag.run("unused", "RED", execute=True, port=object(), output_dir=directory,
                             emit=lambda *_: None)
            except GraspPreflightError as error:
                out = error
            record = json.loads(next(pathlib.Path(directory).glob("*.json")).read_text(encoding="utf-8"))
        return out, record, len(seen)

    def test_reacquire_then_success(self):
        out, record, count = self.run_with([ag.ServoReacquire("方块移动", "replan"), {"result": "ok"}])
        self.assertEqual(count, 2)
        self.assertEqual(record["status"], "completed")
        self.assertEqual(record["servo_reacquired"], 1)

    def test_reacquire_is_bounded(self):
        moved = [ag.ServoReacquire("方块移动", "replan") for _ in range(5)]
        out, record, count = self.run_with(moved)
        self.assertIsInstance(out, GraspPreflightError)
        self.assertEqual(count, ag.SERVO_REACQUIRE_MAX + 1)
        self.assertEqual(record["status"], "aborted")
        self.assertIn("仍未收敛", record["error"])

    def test_other_errors_are_not_retried(self):
        out, record, count = self.run_with([GraspPreflightError("夹爪未确认"), {"result": "ok"}])
        self.assertEqual(count, 1)
        self.assertEqual(record["status"], "aborted")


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
