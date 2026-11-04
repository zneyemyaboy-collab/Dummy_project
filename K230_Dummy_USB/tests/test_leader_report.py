"""主动臂记录汇总：回位一致性判得对不对、枢轴标定原始数据能离线重算。"""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from workbench import leader as L
from workbench import leader_report as report


def frame(t, servo, q, ok=True, why="跟随中"):
    return {"t": t, "servo": list(servo), "grip": 0.0, "ok": ok, "why": why, "pos_mm": 0.0, "rot_deg": 0.0,
            "ik_ms": 1.0, "q": None if q is None else list(q)}


def hold(start, servo, q, seconds=1.0, **kwargs):
    return [frame(start + k / 30.0, servo, q, **kwargs) for k in range(int(seconds * 30))]


def move(start, a, b, q, seconds=0.5):
    count = int(seconds * 30)
    return [frame(start + k / 30.0, np.asarray(a) + (np.asarray(b) - a) * k / count, q) for k in range(count)]


HOME, AWAY = [0.0] * 6, [40.0, 30.0, -20.0, 0.0, 0.0, 0.0]
Q_HOME = [2.0, -8.0, 134.0, 0.0, 54.0, 2.0]
Q_AWAY = [30.0, 10.0, 100.0, 5.0, 70.0, 20.0]


class ReturnConsistencyTests(unittest.TestCase):
    def walk(self, q_back):
        return (hold(0.0, HOME, Q_HOME) + move(1.0, HOME, AWAY, Q_AWAY) + hold(1.5, AWAY, Q_AWAY) +
                move(2.5, AWAY, HOME, Q_AWAY) + hold(3.0, HOME, q_back))

    def test_same_joints_pass(self):
        pairs, worst, _, _ = report.return_consistency(self.walk(Q_HOME))
        self.assertEqual(pairs, 1)
        self.assertLess(worst, 0.01)

    def test_flipped_wrist_is_caught_and_named(self):
        # 10-29 第三次试玩的症状：回到原位，J5 成了 −54°
        flipped = [2.0, -8.0, 134.0, 180.0, -54.0, -178.0]
        pairs, worst, joint, apart = report.return_consistency(self.walk(flipped))
        self.assertEqual((pairs, joint), (1, 4))
        self.assertAlmostEqual(worst, 180.0)
        self.assertAlmostEqual(apart, 3.0, delta=0.1)

    def test_moving_or_unsettled_or_unreachable_stops_are_not_compared(self):
        moving = move(0.0, HOME, AWAY, Q_AWAY, seconds=3.0)
        self.assertEqual(report.find_stops(moving), [])
        sliding = [frame(k / 30.0, HOME, [k * 1.0] * 6) for k in range(60)]      # 主动臂停了，目标臂还在滑
        self.assertEqual(report.settled_stops(sliding), [])
        limited = hold(0.0, HOME, Q_HOME, ok=False, why="已到 Dummy 限位 / 工作空间边界（差 9 mm / 3°）")
        self.assertEqual(report.settled_stops(limited), [])

    def test_summary_lines(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "follow_20261104_120000.json"
            frames = self.walk([2.0, -8.0, 134.0, 180.0, -54.0, -178.0])
            frames += hold(4.0, AWAY, Q_AWAY, ok=False, why="已到 Dummy 限位 / 工作空间边界（差 9 mm / 3°）")
            path.write_text(json.dumps({"meta": {"scale": 1.0, "tip_mm": [1.0, 90.0, 0.0]}, "frames": frames}),
                            encoding="utf-8")
            text = "\n".join(report.summarize(path))
        self.assertIn("**不一致**", text)
        self.assertIn("J4", text)
        self.assertIn("(1.0, 90.0, 0.0)", text)
        self.assertIn("已到 Dummy 限位 / 工作空间边界（差 N mm / N°） ", text)
        self.assertIn("最长连续没跟上 1.0 s", text)

    def test_no_repeat_stop_is_reported_as_not_measured(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "follow_20261104_120000.json"
            path.write_text(json.dumps({"meta": {}, "frames": hold(0.0, HOME, Q_HOME)}), encoding="utf-8")
            text = "\n".join(report.summarize(path))
        self.assertIn("没有测到", text)
        self.assertIn("记录里没有", text)


class PivotReportTests(unittest.TestCase):
    TIP = np.array([12.0, 95.0, -30.0])

    def pivot_servos(self, count=150):
        """真实运动链上末端 TIP 顶在一点不动的舵机角：手柄绕顶点转，其余关节用最小二乘解。"""
        start = np.array([0.0, 60.0, -30.0, -40.0, 0.0, 0.0])
        point = L.leader_pose_mm(start, self.TIP)[:3, 3]
        servos, seed = [], start
        for k in range(count):
            a = 2.0 * np.pi * k / count
            wanted = (start[3] + 18.0 * np.sin(a), start[4] + 25.0 * np.sin(2.0 * a), start[5] + 25.0 * np.cos(a))

            def residual(arm):
                return L.leader_pose_mm(np.r_[arm, wanted], self.TIP)[:3, 3] - point

            seed = np.r_[least_squares(residual, seed[:3]).x, wanted]
            servos.append(seed.round(2))
        return servos

    def test_raw_record_is_solved_again_offline(self):
        frames = [{"t": 100.0 + k / 30.0, "servo": list(map(float, servo)), "grip": 2.0}
                  for k, servo in enumerate(self.pivot_servos())]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "pivot_20261104_120000.json"
            path.write_text(json.dumps({"meta": {"result": {"ok": False, "reason": "转动幅度不够"}}, "frames": frames}),
                            encoding="utf-8")
            text = "\n".join(report.summarize(path))
        self.assertIn("当时未通过", text)
        self.assertIn("重算：通过", text)
        self.assertIn("末端 (12.0, 95.0, -30.0) mm", text)

    def test_empty_pivot_record_does_not_fail(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "pivot_20261104_120000.json"
            path.write_text(json.dumps({"meta": {"result": {"ok": False, "reason": "有效数据只有 0 帧"}}, "frames": []}),
                            encoding="utf-8")
            self.assertEqual(len(report.summarize(path)), 1)


class LatestRecordsTests(unittest.TestCase):
    def test_follow_and_pivot_records_are_sorted_together_by_time(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            for name in ("follow_20261104_120000.json", "pivot_20261104_110000.json",
                         "pivot_20261104_130000.json", "other.json"):
                (folder / name).write_text("{}", encoding="utf-8")
            names = [path.name for path in report.latest_records(2, [folder, folder / "none"])]
        self.assertEqual(names, ["follow_20261104_120000.json", "pivot_20261104_130000.json"])


if __name__ == "__main__":
    unittest.main()
