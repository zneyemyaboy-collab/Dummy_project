"""10-22 伺服抓取共性问题的修正（不连设备）：
手指与方块面对齐（原地转 J6）、伺服目标用参考帧偏差、起点上沿截断时往前补、move 对实测起点的读数容差。"""
import json
import pathlib
import sys
import unittest
from unittest import mock

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402
from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.grasp.grasp_planner import GraspPreflightError, load_board_transform  # noqa: E402
from tools.servo import approach_servo as ap  # noqa: E402

SEED = ag.BOARD_OBSERVATION_POSES[0]
MID = (129.0, 91.0)


class FingerAlignmentTests(unittest.TestCase):
    def setUp(self):
        self.board = load_board_transform()
        self.steps = ap.plan_path(MID, 0.0, SEED, board=self.board, back0=50, h0=65)

    def closing_yaw(self, q):
        inv = np.linalg.inv(self.board)[:3, :3]
        y = inv @ (np.asarray(forward_kinematics(q)["T_base_tcp"], float)[:3, :3] @ ap.FINGER_AXIS_TOOL)
        return np.degrees(np.arctan2(y[1], y[0]))

    def test_j6_makes_closing_axis_parallel_to_a_cube_face(self):
        q = np.asarray(self.steps[-1]["q"], float)
        for cube_yaw in (-15.0, 0.0, 12.0):
            j6, residual, tilt = ap.finger_alignment_j6(q, cube_yaw, self.board)
            rolled = q.copy()
            rolled[5] = j6
            diff = (self.closing_yaw(rolled) - cube_yaw + 45.0) % 90.0 - 45.0
            self.assertLess(abs(diff), .3, cube_yaw)
            self.assertLess(abs(residual), .3)
            self.assertLessEqual(abs(j6), ap.MAX_FINGER_ROLL_DEG)

    def test_path_keeps_j6_and_only_records_the_roll(self):
        # 接近全程不转手指（转着走会斜扫到方块）；末点只记录对齐角
        self.assertTrue(all(s["q"][5] == self.steps[0]["q"][5] for s in self.steps))
        self.assertIn("finger_j6_deg", self.steps[-1])

    def test_final_roll_takes_the_largest_fraction_that_passes(self):
        steps = [dict(s) for s in self.steps]
        steps[-1] = dict(steps[-1], finger_j6_deg=20.0)
        calls = []

        def clearance(qs, *a, **k):
            calls.append(qs[1][5])
            return (abs(qs[1][5]) <= 10.0 + 1e-9), {"component": "left_finger", "step": 1}
        with mock.patch.object(ap, "check_target_clearance", side_effect=clearance), \
                mock.patch.object(ag, "_validate_swept_path"), mock.patch.object(ag, "_validate_obstacle_path"):
            j6 = ap.choose_final_roll(steps, ag.require_operator_override_evidence(), MID, 0.0, 10.0,
                                      board=self.board)
        self.assertEqual(j6, 10.0)                                  # 100%、75% 不过，50% 过
        self.assertEqual(len(steps[-1]["final_roll_problems"]), 2)
        steps[-1]["finger_j6_deg"] = 1.0
        self.assertIsNone(ap.choose_final_roll(steps, {}, MID, 0.0, 10.0, board=self.board))   # 太小不转


class ReferenceBiasTests(unittest.TestCase):
    def test_bias_in_reference_file(self):
        bias = ap.load_reference_bias(ap.REFERENCE_PATH)
        np.testing.assert_allclose(bias, [-10.8, -10.97], atol=.01)

    def test_target_is_model_prediction_plus_bias(self):
        steps = ap.plan_path(MID, 0.0, SEED, back0=50, h0=65)
        bias = np.array([-10.8, -11.0])
        p = ap.servo_params(steps, reference_feature=[186.5, 128.0], reference_bias=bias)
        np.testing.assert_allclose(p["feature"][-1], np.asarray(steps[-1]["feature"]) + bias, atol=1e-9)
        np.testing.assert_allclose(p["feature"][0], steps[0]["feature"], atol=1e-9)   # 起点不混入
        old = ap.servo_params(steps, reference_feature=[186.5, 128.0])
        np.testing.assert_allclose(old["feature"][-1], [186.5, 128.0], atol=1e-9)     # 旧口径保留

    def test_reference_model_bias_reproduces_the_stored_value(self):
        ref = json.loads(ap.REFERENCE_PATH.read_text(encoding="utf-8"))
        old_board = json.loads((ROOT / "tests/fixtures/calibration_layout_20261005/board_in_base_vision_active.json")
                               .read_text(encoding="utf-8"))["T_base_board"]
        np.testing.assert_allclose(ap.reference_model_bias(ref, old_board), ref["model_bias_px"], atol=.02)


class _ScriptIO:
    """按脚本返回检测结果的板端 IO：detect 依次取 frames 里的框（None = 没检测到）。"""

    def __init__(self, frames):
        self.frames, self.t, self.moves, self.events = list(frames), 0, [], []

    def now(self):
        return self.t

    def move(self, q):
        self.moves.append(list(q))

    def wait(self, ms):
        self.t += 300 + ms
        return list(self.moves[-1])

    def detect(self, roi):
        box = self.frames.pop(0) if self.frames else self.frames_default
        self.last_box = box
        if box is None:
            return None
        return (box[0] + box[2] / 2.0, box[1], box[0], box[1], box[2], box[3], 1000)

    def emit(self, ev):
        self.events.append(ev)


class BoardLoopTests(unittest.TestCase):
    def setUp(self):
        self.board = {}
        exec(compile(ap.ALIGN + ap.BOARD_IO.split("class _ApIO")[0], "board", "exec"), self.board)
        exec(compile(ap.BOARD_IO, "board_io", "exec"), self.board)
        steps = ap.plan_path(MID, 0.0, SEED, back0=50, h0=65)
        self.p = ap.servo_params(steps, max_mm=10.0, final_iters=3, settle=1)

    def test_clipped_top_nudges_forward_instead_of_only_advancing(self):
        clipped = [150, 0, 80, 60]                                   # 上沿截断（方块比预测更远）
        io = _ScriptIO([clipped] * 8)
        io.frames_default = None
        res = self.board["_ap_servo"](self.p, io)
        whys = [e["why"] for e in io.events]
        self.assertEqual(whys[:3], ["edge_adv"] * 3)
        self.assertIn("edge_nudge", whys)
        nudges = [e["off"][0] for e in io.events if e["why"] in ("edge_adv", "edge_nudge")]
        self.assertTrue(all(b > a for a, b in zip(nudges, nudges[1:])))        # 每帧往前补
        self.assertLessEqual(max(nudges), self.p["max_mm"] + 1e-9)            # 受限幅
        self.assertEqual(res["status"], "lost")                               # 补满仍截断：照常判丢失

    def test_roll_after_convergence_and_lost_after_roll(self):
        k = len(self.p["q"]) - 1
        fx, fy = self.p["feature"][k]
        box = [fx - 40, fy, 80, 90]
        res = {"status": "converged", "last_step": k, "offset_mm": [0.5, 0.2], "t0_ms": 0, "why": "converged"}
        io = _ScriptIO([box])
        self.board["_ap_roll"](self.p, io, res, 12.5)
        self.assertEqual(io.moves[-1][5], 12.5)
        self.assertEqual(res["status"], "converged")
        self.assertEqual(io.events[-1]["why"], "roll")
        res = {"status": "converged", "last_step": k, "offset_mm": [0.5, 0.2], "t0_ms": 0, "why": "converged"}
        io = _ScriptIO([None])
        self.board["_ap_roll"](self.p, io, res, 12.5)
        self.assertEqual((res["status"], res["why"]), ("lost", "roll_lost"))     # 交给电脑端退回重新定位
        self.assertIn("lost", ap.REACQUIRE_STATUSES)


class MoveToleranceTests(unittest.TestCase):
    def test_measured_start_within_half_degree_of_the_limit_is_accepted(self):
        runner = ag.GraspRunner(mock.Mock(), mock.Mock())
        goal = np.asarray(ag.RESTING_JOINTS_DEG, float)
        start = goal.copy()
        start[1] += 50.0002                                          # 10-21 23:56：实测 −24.9998° → −75°
        with mock.patch.object(ag, "_joints", return_value=start), \
                mock.patch.object(runner, "value", side_effect=RuntimeError("past the check")):
            with self.assertRaisesRegex(RuntimeError, "past the check"):
                runner.move(goal, 10.0, "放置复查后返回 resting")
        start[1] = goal[1] + 51.0
        with mock.patch.object(ag, "_joints", return_value=start):
            with self.assertRaisesRegex(GraspPreflightError, "单次变化"):
                runner.move(goal, 10.0, "放置复查后返回 resting")


if __name__ == "__main__":
    unittest.main()
