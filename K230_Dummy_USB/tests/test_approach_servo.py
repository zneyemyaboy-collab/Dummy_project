"""斜向接近闭环的离线测试（真实标定模型 + 仿真相机，不访问硬件）。"""
import json
import pathlib
import sys
import tempfile
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.grasp.grasp_planner import GraspPreflightError  # noqa: E402
from tools.servo import approach_servo as ap  # noqa: E402

SEED = ag.BOARD_OBSERVATION_POSES[0]
MID = (129.0, 91.0)
# 10-18 标定偏差离线拟合（both）得到的相机安装修正：当作“真实相机”与模型之差
MOUNT_ERROR = np.array([2.26, 0.655, -0.117, -2.29, 9.5, -3.53])
_PLANS = {}


def plan(xy=MID, yaw=0.0):
    key = (tuple(xy), yaw)
    if key not in _PLANS:
        _PLANS[key] = ap.choose_path(xy, yaw, SEED)
    return _PLANS[key]


class PathTests(unittest.TestCase):
    def test_diagonal_then_horizontal(self):
        pts = ap.path_points()
        self.assertEqual(pts[0], (60.0, 65.0))
        self.assertEqual(pts[-1], (0.0, ap.GRASP_TCP_HEIGHT_MM))
        tail = [h for b, h in pts if b <= 15.0]
        self.assertTrue(all(abs(h - ap.GRASP_TCP_HEIGHT_MM) < 1e-9 for h in tail))
        gaps = [np.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(pts, pts[1:])]
        self.assertLessEqual(max(gaps), ap.STEP_MM + 1e-9)

    def test_feature_uses_top_edge(self):
        np.testing.assert_allclose(ap.feature([100, 50, 140, 240]), [120, 50])

    def test_cube_visible_all_the_way(self):
        steps, start = plan()
        self.assertIsNotNone(steps)
        self.assertEqual(ap.check_visibility(steps), [])
        # 越靠近方块越往画面下方走
        tops = [s["feature"][1] for s in steps]
        self.assertGreater(tops[-1] - tops[0], 80)

    def test_lower_part_may_leave_frame_but_box_is_clipped(self):
        steps, _ = plan()
        self.assertLessEqual(steps[-1]["box"][3], 240)

    def test_returns_none_when_never_visible(self):
        with mock.patch.object(ap, "check_visibility", return_value=[(0, "x")]):
            self.assertEqual(ap.choose_path(MID, 0.0, SEED), (None, None))


class SafetyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profile = ag.require_operator_override_evidence()

    def test_mid_board_plan_passes_including_correction_corners(self):
        steps, _ = plan()
        self.assertEqual(ap.check_plan(steps, self.profile, MID, 0.0, 8.0, start=np.asarray(SEED, float)), [])

    def test_fingers_never_touch_target_at_yaw(self):
        steps, _ = plan(MID, 20.0)
        for path in [[s["q"] for s in steps]] + ap.offset_corner_paths(steps, 8.0):
            self.assertTrue(ap.check_target_clearance(path, self.profile, MID, 20.0)[0])

    def test_target_clearance_detects_cube_in_the_way(self):
        steps, _ = plan()
        # 方块实际沿夹紧方向偏 25 mm（不在两指之间）：一侧手指必然压上去
        xy = np.asarray(MID) + [0, 25]
        ok, hit = ap.check_target_clearance([s["q"] for s in steps], self.profile, xy, 0.0)
        self.assertFalse(ok)
        self.assertIn("finger", hit["component"])

    def test_board_corner_keepout_rejects_near_origin_cube(self):
        steps, _ = plan((53.0, 53.0))
        problems = ap.check_plan(steps, self.profile, (53.0, 53.0), 0.0, 8.0)
        self.assertTrue(any("cube_sweep" in p for p in problems))


class SimulationTests(unittest.TestCase):
    def test_accurate_model_with_reference_converges(self):
        r, _, _ = ap.simulate(MID, 0.0, SEED, [3, -2], noise=.3)
        self.assertEqual(r["status"], "converged")
        self.assertLess(np.linalg.norm(r["final_tcp_error_mm"]), .3)

    def test_reference_frame_removes_camera_mount_error(self):
        without, _, _ = ap.simulate(MID, 0.0, SEED, [3, -2], mount_delta=MOUNT_ERROR, reference=False)
        with_ref, _, _ = ap.simulate(MID, 0.0, SEED, [-4, 3], mount_delta=MOUNT_ERROR, reference=True)
        self.assertGreater(np.linalg.norm(without["final_tcp_error_mm"]), 2.0)
        self.assertEqual(with_ref["status"], "converged")
        self.assertLess(np.linalg.norm(with_ref["final_tcp_error_mm"]), .5)

    def test_correction_is_clamped(self):
        r, _, params = ap.simulate(MID, 0.0, SEED, [15, 0], noise=0)
        self.assertTrue(r["saturated"])
        self.assertLessEqual(np.linalg.norm(r["offset_mm"]), params["max_mm"] + 1e-9)

    def test_lost_target_stops_without_moving_further(self):
        r, steps, params = ap.simulate(MID, 0.0, SEED, [3, -2], lose_after=4)
        self.assertEqual(r["status"], "lost")
        self.assertLessEqual(len(r["moves"]), 4 + params["max_lost"] + 1)

    def test_stop_before_end_never_commands_later_points(self):
        steps, _ = plan()
        params = ap.servo_params(steps, stop_before_end=3)
        io = ap.SimIO(MID, 0.0, [1, 1], noise=0)
        r = ap.board_servo()(params, io)
        self.assertEqual(r["last_step"], len(steps) - 4)
        self.assertEqual(max(entry[0] for entry in r["log"]), len(steps) - 4)
        stop_q = np.asarray(steps[len(steps) - 4]["q"])
        final_iters = io.moves[len(steps) - 3:]
        self.assertTrue(final_iters)
        for q in final_iters:                       # 停点原地迭代，只做小修正
            self.assertLess(np.max(np.abs(np.asarray(q) - stop_q)), 1.0)
        self.assertEqual(r["status"], "converged")

    def test_retreat_walks_back_to_first_point(self):
        steps, _ = plan()
        params = ap.servo_params(steps)
        ns = {}
        exec(ap.ALIGN + ap.BOARD_IO, ns)
        io = ap.SimIO(MID, 0.0, [0, 0])
        off = [1.0, -2.0]
        ns["_ap_retreat"](params, io, off, len(steps) - 1)
        self.assertEqual(len(io.moves), len(steps))
        expect = np.asarray(steps[0]["q"]) + np.asarray(steps[0]["jq"]) @ off
        np.testing.assert_allclose(io.moves[-1], expect, atol=1e-9)


class GateTests(unittest.TestCase):
    def test_requires_motion_token_or_plan_only(self):
        with self.assertRaises(SystemExit):
            ap.main([])

    def test_release_gate_checked_before_serial_port(self):
        with mock.patch.object(ag, "require_no_board_alignment_hold"), \
             mock.patch.object(ag, "require_operator_override_evidence",
                               side_effect=GraspPreflightError("override blocked")), \
             mock.patch("serial.Serial", side_effect=AssertionError("port opened")):
            with self.assertRaisesRegex(GraspPreflightError, "override blocked"):
                ap.main(["--plan-only"])

    def test_board_code_never_touches_gripper(self):
        for code in (ap.ALIGN, ap.BOARD_IO):
            self.assertNotIn("gripper", code)
            self.assertNotIn("set_pulse", code)
        self.assertIn("disarm()", ap.BOARD_IO)

    def test_reference_file_validated(self):
        with tempfile.TemporaryDirectory() as tmp:
            good, bad = pathlib.Path(tmp, "a.json"), pathlib.Path(tmp, "b.json")
            good.write_text(json.dumps({"feature": [200.5, 131.0]}), encoding="utf-8")
            bad.write_text(json.dumps({"feature": [1, 2, 3]}), encoding="utf-8")
            np.testing.assert_allclose(ap.load_reference(good), [200.5, 131.0])
            with self.assertRaises(ValueError):
                ap.load_reference(bad)


class CloseTestTests(unittest.TestCase):
    def setUp(self):
        self.params = {"q": [[0.0] * 6, [1.0] * 6], "jq": [[[0, 0]] * 6, [[0, 0]] * 6], "arm_s": 60}
        self.runner = mock.Mock()
        self.calls = []

    def run_case(self, result, here):
        from tools.servo import capture_reference as cr

        record = {"gripper_commands": 0}
        with mock.patch.object(ag, "_stable_joints", return_value=np.asarray(here, float)), \
             mock.patch.object(cr, "set_gripper", side_effect=lambda r, pulse, *a: self.calls.append(pulse)), \
             mock.patch.object(ap, "_board_call", side_effect=lambda port, call, **kw:
                               self.calls.append(call.split("(")[0]) or {"retreated": True}):
            ap.close_test_at_grasp(None, self.runner, ag, self.params, result, record, 5.0)
        return record

    def test_converged_at_grasp_closes_then_opens_then_retreats(self):
        record = self.run_case({"status": "converged", "offset_mm": [0, 0], "last_step": 1}, [1.0] * 6)
        self.assertEqual(self.calls, [ag.GRASP_PULSE_US, 2000, "_ap_back"])
        self.assertTrue(record["closed"])
        self.assertEqual(record["gripper_commands"], 2)

    def test_not_converged_never_touches_gripper(self):
        record = self.run_case({"status": "not_converged", "offset_mm": [0, 0], "last_step": 1}, [1.0] * 6)
        self.assertEqual(self.calls, ["_ap_back"])
        self.assertFalse(record["closed"])

    def test_arm_not_at_final_point_stops_without_gripper(self):
        with self.assertRaises(GraspPreflightError):
            self.run_case({"status": "converged", "offset_mm": [0, 0], "last_step": 1}, [2.0] * 6)
        self.assertEqual(self.calls, [])

    def test_close_test_requires_full_path_and_reference(self):
        with self.assertRaises(SystemExit):
            ap.main(["--close-test", "--execute", "I_UNDERSTAND_MOTION", "--reference", "x.json"])
        with self.assertRaises(SystemExit):
            ap.main(["--close-test", "--execute", "I_UNDERSTAND_MOTION", "--stop-before-end", "0"])


class ReferenceCaptureTests(unittest.TestCase):
    def test_summary_uses_top_edge_and_median(self):
        from tools.servo import capture_reference as cr

        hits = [(0, 0, 150, 130, 90, 110, 1), None, (0, 0, 152, 131, 90, 109, 1), (0, 0, 151, 140, 90, 100, 1)]
        s = cr.summarize_hits(hits)
        self.assertEqual(s["feature"], [196.0, 131.0])
        self.assertEqual((s["frames"], s["missed"]), (3, 1))
        self.assertIsNone(cr.summarize_hits([None, None]))

    def test_roi_is_clipped_to_frame(self):
        from tools.servo import capture_reference as cr

        self.assertEqual(cr.capture_roi([150, 136, 242, 240]), [104, 84, 184, 156])

    def test_requires_token_and_gate_before_port(self):
        from tools.servo import capture_reference as cr

        with self.assertRaises(SystemExit):
            cr.main([])
        with mock.patch.object(ag, "require_no_board_alignment_hold"), \
             mock.patch.object(ag, "require_operator_override_evidence",
                               side_effect=GraspPreflightError("override blocked")), \
             mock.patch("serial.Serial", side_effect=AssertionError("port opened")):
            with self.assertRaisesRegex(GraspPreflightError, "override blocked"):
                cr.main(["--plan-only"])

    def test_board_capture_code_is_read_only(self):
        from tools.servo import capture_reference as cr
        from tools.servo import snap_frame as sf

        for code in (cr.CAPTURE, sf.SNAP):
            for word in ("move_j", "set_pulse", "arm_motion", "robot_enable", "open("):
                self.assertNotIn(word, code)

    def test_written_reference_loads_into_servo(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp, "reference.json")
            path.write_text(json.dumps({"status": "completed", "feature": [197.5, 133.0]}), encoding="utf-8")
            np.testing.assert_allclose(ap.load_reference(path), [197.5, 133.0])


if __name__ == "__main__":
    unittest.main()
