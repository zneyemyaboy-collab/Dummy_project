"""视觉伺服可行性验证的离线分析（合成数据，不访问硬件）。"""
import ast
import math
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.servo import feasibility as fz  # noqa: E402


def synthetic_motion(cmd_lag=.12, image_lag=.05, amp=2.0, period=4.0, q0=0.0, px_per_deg=-8.0):
    res = {"q0": [q0, -45, 150, 2.74, 10, 0], "step": [], "cmd": [], "joint": [], "image": [],
           "returned": (True, [q0, -45, 150, 2.74, 10, 0])}

    def target(t):
        return q0 + amp * math.sin(2 * math.pi * t / period)
    for k in range(120):                           # 10 Hz commands
        t = k * .1
        res["cmd"].append((t * 1e6, t * 1e6 + 2000, round(target(t), 4)))
    t = 0.0
    while t < 12:
        actual = target(max(0.0, t - cmd_lag))
        res["image"].append((t * 1e6, (t + .03) * 1e6, 200 + px_per_deg * (target(max(0.0, t + .03 - cmd_lag - image_lag)) - q0),
                             120, 900))
        res["joint"].append(((t + .04) * 1e6, (t + .06) * 1e6, round(target(max(0.0, t + .05 - cmd_lag)), 4)))
        t += .08
    for k in range(40):                            # step +1° first order, 150 ms constant
        tt = k * .035
        value = q0 + (1 - math.exp(-max(0, tt - .05) / .15)) if tt > .05 else q0
        res["step"].append((tt * 1e6, (tt + .01) * 1e6, round(value, 4)))
    return res


class SummaryTests(unittest.TestCase):
    def test_motion_lags_are_recovered(self):
        out = fz.summarize_motion(synthetic_motion(cmd_lag=.12, image_lag=.05))
        self.assertAlmostEqual(out["command_to_joint"]["lag_ms"], 120, delta=10)
        self.assertLess(out["command_to_joint"]["rms_after_lag_deg"], .02)
        self.assertAlmostEqual(out["joint_to_image"]["lag_ms"], 50, delta=10)
        self.assertAlmostEqual(out["joint_to_image"]["px_per_deg_j1"], -8, delta=.3)
        self.assertEqual(out["image"]["detect_ratio"], 1.0)
        self.assertIsNotNone(out["step"]["first_motion_ms"])
        self.assertTrue(out["returned_to_start"][0])

    def test_readonly_summary(self):
        q = [[0, -75, 180, 0, 0, 0]] * 3
        res = {"joint": {0: {"us": [5000, 6000, 7000], "q": q}, 60: {"us": [65000] * 3, "q": q}},
               "joint_cached_us": 3000, "vision": {}, "combined": {}}
        out = fz.summarize_readonly(res)
        self.assertEqual(out["joint_read"][0]["mean_ms"], 6.0)
        self.assertEqual(out["joint_read"][0]["max_diff_vs_60ms_deg"], 0.0)

    def test_board_code_is_valid_python(self):
        for code in (fz.COMMON, fz.READONLY, fz.MOTION):
            ast.parse(code)

    def test_motion_code_limits_and_restores(self):
        self.assertIn("finally:", fz.MOTION)
        self.assertIn("api.move_j(*q0)", fz.MOTION)
        self.assertIn("c.disarm()", fz.MOTION)
        self.assertNotIn("local_gripper", fz.MOTION + fz.READONLY + fz.COMMON)
        self.assertLessEqual(fz.MAX_AMPLITUDE_DEG, 2.0)
        self.assertLessEqual(fz.MAX_SPEED_DEG_S, 10.0)

    def test_motion_requires_explicit_token(self):
        with self.assertRaises(SystemExit):
            fz.main(["motion"])
        with self.assertRaises(SystemExit):
            fz.main(["motion", "--execute", "I_UNDERSTAND_MOTION", "--amp", "5"])


if __name__ == "__main__":
    unittest.main()
