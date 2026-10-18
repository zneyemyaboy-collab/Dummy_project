"""后撤位闭环对准原型的离线测试（真实标定模型 + 仿真相机，不访问硬件）。"""
import pathlib
import sys
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.grasp.grasp_planner import GraspPreflightError, load_board_transform, solve_position_ik  # noqa: E402
from tools.grasp.outcome_verification import projected_cube_bbox  # noqa: E402
from tools.servo import align_prototype as al  # noqa: E402

BOARD = load_board_transform()


def pregrasp_seed(xy):
    p = (BOARD @ [xy[0], xy[1], -(25 + 65), 1])[:3]
    return solve_position_ik(p, ag.BOARD_OBSERVATION_POSES[0], [0, 0, 125])["joints_deg"]


def setup(xy=(129.0, 87.0), yaw=0.0):
    standoff = al.choose_standoff(xy, yaw, pregrasp_seed(xy), board=BOARD)
    jac = al.jacobians(xy, yaw, standoff, board=BOARD)
    return standoff, jac


class FakeIO:
    """仿真相机：方块真实位置 = 估计位置 + true_d；观测为“若干帧前”下发的关节姿态下的投影框中心。"""

    def __init__(self, xy, yaw, true_d, q_s, delay=3, noise=.3, lose=False, seed=0):
        self.xy, self.yaw = np.asarray(xy, float) + true_d, yaw
        self.history = [list(q_s)] * (delay + 1)
        self.now, self.lose, self.moves = 0, lose, []
        self.rng = np.random.default_rng(seed)
        self.noise = noise

    def ticks_ms(self):
        return self.now

    def ticks_diff(self, a, b):
        return a - b

    def detect(self, roi):
        self.now += 50
        if self.lose:
            return None
        box = projected_cube_bbox(self.xy, self.history[0], yaw_deg=self.yaw)
        c = al.bbox_center(box) + self.rng.normal(0, self.noise, 2)
        self.history = self.history[1:] + [self.history[-1]]
        return (c[0], c[1], box[0], box[1], box[2] - box[0], box[3] - box[1], 900)

    def track_roi(self, hit):
        return [hit[2] - hit[4], hit[3] - hit[5], 3 * hit[4], 3 * hit[5]]

    def move(self, q):
        self.moves.append(list(q))
        self.history[-1] = list(q)


def board_servo():
    ns = {}
    exec(al.ALIGN, ns)
    return ns["_al_servo"]


class StandoffTests(unittest.TestCase):
    def test_mid_board_cube_gets_visible_standoff(self):
        standoff, _ = setup()
        self.assertIsNotNone(standoff)
        self.assertTrue(al.inside_view(standoff["predicted_bbox"]))
        self.assertLess(standoff["offset_mm"][0], 0)
        self.assertEqual(standoff["height_mm"], 65)

    def test_gives_up_when_no_standoff_is_visible_or_reachable(self):
        with mock.patch.object(al, "solve_position_ik", side_effect=GraspPreflightError("unreachable")):
            self.assertIsNone(al.choose_standoff((11.0, 14.0), 0.0, [0] * 6, board=BOARD))
        with mock.patch.object(al, "inside_view", return_value=False):
            self.assertIsNone(al.choose_standoff((129.0, 87.0), 0.0, pregrasp_seed((129.0, 87.0)), board=BOARD))

    def test_every_returned_standoff_keeps_cube_in_view(self):
        for xy in ((11.0, 14.0), (167.0, 110.0), (166.0, 16.0), (12.0, 200.0)):
            standoff = al.choose_standoff(xy, 0.0, pregrasp_seed(xy), board=BOARD)
            if standoff is not None:
                self.assertTrue(al.inside_view(standoff["predicted_bbox"]), xy)

    def test_hovering_directly_above_is_not_observable(self):
        # 10-18 计算：正上方 65 mm 时方块落在画面下方夹爪之间/画面外
        xy = (129.0, 87.0)
        box = projected_cube_bbox(xy, pregrasp_seed(xy))
        self.assertFalse(al.inside_view(box))
        self.assertGreater(box[3], 240)

    def test_one_correction_step_restores_desired_pixel(self):
        xy = np.array([129.0, 87.0])
        standoff, jac = setup(tuple(xy))
        true_d = np.array([2.5, -1.5])
        q_s = np.asarray(standoff["q"])
        observed = al.bbox_center(projected_cube_bbox(xy + true_d, q_s))
        error = observed - standoff["desired_px"]
        # 报告用：按方块雅可比换算出方块偏差
        np.testing.assert_allclose(np.asarray(jac["kcube"]) @ error, true_d, atol=.1)
        # 闭环用：按 TCP 雅可比修正一步，像素误差明显缩小（位置 IK 的朝向变化留给积分收敛）
        step = np.asarray(jac["kinv"]) @ error
        after = al.bbox_center(projected_cube_bbox(xy + true_d, q_s + np.asarray(jac["jq"]) @ step))
        self.assertLess(np.linalg.norm(after - standoff["desired_px"]), .2 * np.linalg.norm(error))

    def test_about_two_pixels_per_mm(self):
        _, jac = setup()
        gain = np.mean(np.linalg.svd(np.asarray(jac["jimg"]), compute_uv=False))
        self.assertGreater(gain, 1.5)
        self.assertLess(gain, 3.0)


class ServoLoopTests(unittest.TestCase):
    def run_loop(self, true_d, **kw):
        xy = (129.0, 87.0)
        standoff, jac = setup(xy)
        params = al.servo_params(standoff, jac, **{k: v for k, v in kw.items() if k in (
            "gain", "max_mm", "tol_px", "timeout_ms")})
        io = FakeIO(xy, 0.0, np.asarray(true_d, float), standoff["q"],
                    lose=kw.get("lose", False), delay=kw.get("delay", 3))
        return board_servo()(params, io), io, jac, standoff

    def test_converges_with_160ms_latency_and_noise(self):
        result, io, jac, standoff = self.run_loop([3.0, -2.0])
        self.assertEqual(result["status"], "converged")
        self.assertLessEqual(result["final_err_px"], 1.5)
        self.assertFalse(result["saturated"])
        summary = al.summarize(result, jac, standoff)
        np.testing.assert_allclose(summary["initial_error_mm"], [3.0, -2.0], atol=.3)
        self.assertLess(summary["final_error_mm"], .8)

    def test_already_aligned_target_converges_without_large_motion(self):
        result, io, _, _ = self.run_loop([0.0, 0.0])
        self.assertEqual(result["status"], "converged")
        self.assertLess(np.hypot(*result["offset_mm"]), .5)

    def test_lost_target_never_moves(self):
        result, io, _, _ = self.run_loop([1.0, 1.0], lose=True)
        self.assertEqual(result["status"], "lost_initial")
        self.assertEqual(io.moves, [])

    def test_correction_is_clamped(self):
        result, io, _, _ = self.run_loop([15.0, 0.0], max_mm=8.0, timeout_ms=4000)
        self.assertTrue(result["saturated"])
        self.assertLessEqual(np.hypot(*result["offset_mm"]), 8.0 + 1e-9)
        self.assertNotEqual(result["status"], "converged")
        q_s = np.asarray(io.history[0]) if not io.moves else None
        self.assertIsNone(q_s)

    def test_commands_stay_inside_checked_corners(self):
        result, io, jac, standoff = self.run_loop([4.0, 3.0], max_mm=8.0)
        corners = np.asarray(al.correction_corners(standoff, jac, 8.0))
        low, high = corners.min(0) - 1e-6, corners.max(0) + 1e-6
        for q in io.moves:
            self.assertTrue(np.all(q >= low) and np.all(q <= high))


class BoxCompareTests(unittest.TestCase):
    def test_loop_reports_initial_and_final_boxes(self):
        xy = (129.0, 87.0)
        standoff, jac = setup(xy)
        params = al.servo_params(standoff, jac)
        self.assertEqual(params["gain"], .08)
        result = board_servo()(params, FakeIO(xy, 0.0, np.array([2.0, 1.0]), standoff["q"]))
        self.assertEqual(len(result["initial_box"]), 4)
        summary = al.summarize(result, jac, standoff)
        self.assertIn("box_compare", summary)
        self.assertEqual(len(summary["final_box_size_px"]), 2)

    def test_dark_lower_face_shows_as_short_box_and_raised_bottom(self):
        predicted = [174.0, 50.0, 230.0, 124.0]
        observed = [174.0, 50.0, 230.0, 100.0]      # 下部 24 px 被阈值裁掉
        out = al.compare_boxes(observed, predicted)
        self.assertEqual(out["width_ratio"], 1.0)
        self.assertLess(out["height_ratio"], .7)
        self.assertEqual(out["edge_delta_px"]["bottom"], -24.0)
        self.assertEqual(out["center_delta_px"], [0.0, -12.0])

    def test_pure_shift_keeps_size(self):
        out = al.compare_boxes([178.0, 38.0, 234.0, 112.0], [174.0, 50.0, 230.0, 124.0])
        self.assertEqual((out["width_ratio"], out["height_ratio"]), (1.0, 1.0))
        self.assertEqual(out["center_delta_px"], [4.0, -12.0])


class GateTests(unittest.TestCase):
    def test_requires_motion_token(self):
        with self.assertRaises(SystemExit):
            al.main([])

    def test_release_gate_checked_before_serial_port(self):
        with mock.patch.object(ag, "require_no_board_alignment_hold"), \
             mock.patch.object(ag, "require_operator_override_evidence",
                               side_effect=GraspPreflightError("override blocked")), \
             mock.patch("serial.Serial", side_effect=AssertionError("port opened")):
            with self.assertRaisesRegex(GraspPreflightError, "override blocked"):
                al.main(["--execute", "I_UNDERSTAND_MOTION"])

    def test_board_code_never_touches_gripper(self):
        for code in (al.ALIGN, al.BOARD_IO):
            self.assertNotIn("gripper", code)
            self.assertNotIn("set_pulse", code)
        self.assertIn("disarm()", al.BOARD_IO)


if __name__ == "__main__":
    unittest.main()
