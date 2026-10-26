"""斜向接近流式执行（tools/servo/stream_approach.py）离线测试：同一规划与参考帧，仿真关节动力学与图像滞后。"""
import pathlib
import sys
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.servo import approach_servo as ap  # noqa: E402
from tools.servo import stream_approach as sa  # noqa: E402
from tools.servo import track_servo as ts  # noqa: E402

SEED = ag.BOARD_OBSERVATION_POSES[0]
MID = (129.0, 91.0)                      # 与 test_approach_servo 同一个纸面位置（10-05 摆放夹具）
MOUNT_ERROR = np.array([2.26, 0.655, -0.117, -2.29, 9.5, -3.53])
_RUNS = {}


def run(key, **kw):
    if key not in _RUNS:
        _RUNS[key] = sa.simulate(MID, 0.0, SEED, kw.pop("true_offset", (3.0, -2.0)), **kw)
    return _RUNS[key]


class StreamApproachSimTests(unittest.TestCase):
    def test_static_cube_converges_continuously_on_the_cube(self):
        res, steps, params, sim = run("static")
        self.assertEqual(res["status"], "converged")
        self.assertEqual(res["last_step"], len(steps) - 1)
        self.assertLess(np.linalg.norm(res["final_tcp_error_mm"]), .5)
        self.assertLess(res["elapsed_ms"], 9000)
        # 连续推进：几十次下发，不是十几次逐点
        self.assertGreater(len(sim.sent), 3 * len(steps))
        # 收敛时末点指令 = 规划末点 + 修正（电脑端闭合前按这个核对关节）
        final = np.asarray(params["q"][-1]) + np.asarray(params["jq"][-1]) @ np.asarray(res["offset_mm"])
        self.assertLess(np.max(np.abs(np.asarray(sim.target) - final)), .05)

    def test_camera_mount_error_is_absorbed_by_the_reference(self):
        res, *_ = run("mount", true_offset=(-4.0, 5.0), mount_delta=MOUNT_ERROR)
        self.assertEqual(res["status"], "converged")
        self.assertLess(np.linalg.norm(res["final_tcp_error_mm"]), .5)

    def test_every_command_stays_within_the_lead_limit(self):
        _, _, params, sim = run("static")
        for _, q, actual in sim.sent:
            self.assertLessEqual(np.max(np.abs(np.subtract(q, actual))), params["max_lead_deg"] + .5)

    def test_cube_moved_during_approach_is_followed_then_reached(self):
        res, *_ = run("moved", true_offset=(2.0, 1.0), motion=lambda t: (0.0, 6.0) if t > 2000 else (0.0, 0.0))
        self.assertEqual(res["status"], "converged")
        self.assertLess(np.linalg.norm(res["final_tcp_error_mm"]), .5)
        whys = {e["why"] for e in res["events"]}
        self.assertIn("moving", whys)          # 先判移动、暂停接近
        self.assertIn("track", whys)           # 跟随方块横移（接近方向只退不追），静止后再接近
        self.assertIn("stable", whys)

    def test_large_move_replans_and_long_occlusion_is_lost(self):
        res, *_ = run("jump", true_offset=(2.0, 1.0), motion=lambda t: (10.0, 10.0) if t > 2000 else (0.0, 0.0))
        self.assertEqual(res["status"], "replan")
        res, *_ = run("lost", true_offset=(1.0, 1.0), lose_window=[(1500, 6000)])
        self.assertEqual(res["status"], "lost")
        self.assertIsNotNone(res["last_step"])  # 电脑端据此原路退回

    def test_short_occlusion_and_image_lag_mismatch_still_converge(self):
        res, *_ = run("occl", true_offset=(2.0, 1.0), lose_window=[(1500, 2500)])
        self.assertEqual(res["status"], "converged")
        res, *_ = run("lag", true_offset=(2.0, -1.0), img_lag_ms=60)      # 板端按 31 ms 补，实际 60 ms
        self.assertEqual(res["status"], "converged")
        self.assertLess(np.linalg.norm(res["final_tcp_error_mm"]), .5)


class BoardSourceTests(unittest.TestCase):
    def test_board_source_contains_the_stream_approach(self):
        source, _ = ts.board_source()
        compile(source, "<board>", "exec")
        for name in ("def _aps_run", "def _aps_servo", "class _ApsIO", "def _tk_run"):
            self.assertIn(name, source)

    def test_stream_params_keep_the_plan_and_add_stream_keys(self):
        steps = ap.plan_path(MID, 0.0, SEED)
        params = ap.servo_params(steps)
        out = sa.stream_params(params, 10.0)
        for key in ("q", "jq", "feature", "roi", "max_mm", "tol_px"):
            self.assertEqual(out[key], params[key])
        self.assertEqual((out["stream_max_vel"], out["io"] if "io" in out else None), (10.0, None))
        self.assertGreater(out["arm_s"], len(steps) / out["path_pts_s"])
        with self.assertRaises(TypeError):
            sa.stream_params(params, 10.0, bogus=1)


class AutoGraspExecutionTests(unittest.TestCase):
    def _runner(self, profile):
        runner = ag.GraspRunner(object(), emit=lambda *a, **k: None)
        runner.value = lambda expression, timeout=20: profile
        return runner

    def test_falls_back_to_segmented_without_stream_firmware(self):
        self.assertEqual(self._runner("baseline")._servo_execution(), "segmented")
        self.assertEqual(self._runner("stream")._servo_execution(), "stream")
        with mock.patch.object(ag, "SERVO_EXECUTION", "segmented"):
            self.assertEqual(self._runner("stream")._servo_execution(), "segmented")

    def test_operator_stop_during_stream_approach_keeps_the_arm_in_place(self):
        runner = self._runner("stream")
        steps = ap.plan_path(MID, 0.0, SEED)
        plan = {"steps": steps, "params": dict(ap.servo_params(steps), arm_s=60)}
        calls = []
        with mock.patch.object(ag.GraspRunner, "move", lambda *a, **k: None), \
                mock.patch.object(ag.GraspRunner, "lock", lambda self: None), \
                mock.patch.object(ag.GraspRunner, "camera_lend_supported", lambda self: True), \
                mock.patch.object(ts, "_board_call", lambda port, call, **k: calls.append(call) or {"status": "stopped"}), \
                mock.patch.object(ag.GraspRunner, "_servo_retreat", side_effect=AssertionError("不应退回")):
            with self.assertRaises(KeyboardInterrupt):
                runner._servo_approach("BLUE", plan, {})
        self.assertTrue(calls[0].startswith("_aps_run("))


if __name__ == "__main__":
    unittest.main()
