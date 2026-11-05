"""主动臂记录汇总：回位一致性判得对不对。"""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from workbench import leader as L
from workbench import leader_report as report


def frame(t, servo, q, ok=True, why="跟随中"):
    return {"t": t, "servo": list(servo), "grip": 0.0, "ok": ok, "why": why, "ik_ms": 1.0,
            "q": None if q is None else list(q)}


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
        pressed = hold(0.0, HOME, Q_HOME, ok=False, why="指尖贴着桌面（再往下 9 mm 被桌面挡住）")
        self.assertEqual(report.settled_stops(pressed), [])

    def test_summary_lines(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "follow_20261104_120000.json"
            frames = self.walk([2.0, -8.0, 134.0, 180.0, -54.0, -178.0])
            frames += hold(4.0, AWAY, Q_AWAY, ok=False, why="指尖贴着桌面（再往下 9 mm 被桌面挡住）")
            path.write_text(json.dumps({"meta": {"mapping": "关节同步"}, "frames": frames}), encoding="utf-8")
            text = "\n".join(report.summarize_follow(path))
        self.assertIn("**不一致**", text)
        self.assertIn("J4", text)
        self.assertIn("映射：关节同步", text)
        self.assertIn("指尖贴着桌面（再往下 N mm 被桌面挡住） ", text)
        self.assertIn("最长连续没跟上 1.0 s", text)

    def test_no_repeat_stop_is_reported_as_not_measured(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "follow_20261104_120000.json"
            path.write_text(json.dumps({"meta": {}, "frames": hold(0.0, HOME, Q_HOME)}), encoding="utf-8")
            text = "\n".join(report.summarize_follow(path))
        self.assertIn("没有测到", text)
        self.assertIn("映射：按末端", text)


class JointSyncStopTests(unittest.TestCase):
    def test_stops_at_a_joint_limit_are_compared(self):
        # 折叠位 J2、J3 就在 Dummy 限位上，关节角只由主动臂姿态决定，这种停留也要比
        why = "J2、J3 " + L.LIMIT_NOTE
        frames = hold(0.0, HOME, Q_HOME, ok=False, why=why) + move(1.0, HOME, AWAY, Q_AWAY) + \
            move(1.5, AWAY, HOME, Q_AWAY) + hold(2.0, HOME, Q_HOME, ok=False, why=why + "；关节速度限幅中")
        self.assertEqual(report.return_consistency(frames)[:2], (1, 0.0))

    def test_status_shares_keep_the_joint_numbers(self):
        shares = dict(report.reason_shares(hold(0.0, HOME, Q_HOME, ok=False, why="J2、J3 " + L.LIMIT_NOTE)))
        self.assertEqual(list(shares), ["J2、J3 " + L.LIMIT_NOTE])


class LatestRecordsTests(unittest.TestCase):
    def test_follow_records_are_sorted_by_time_across_folders(self):
        with tempfile.TemporaryDirectory() as tmp:
            first, second = Path(tmp) / "a", Path(tmp) / "b"
            first.mkdir()
            second.mkdir()
            for folder, name in ((first, "follow_20261104_120000.json"), (second, "follow_20261104_110000.json"),
                                 (second, "follow_20261104_130000.json"), (first, "other.json")):
                (folder / name).write_text("{}", encoding="utf-8")
            names = [path.name for path in report.latest_records(2, [first, second, first / "none"])]
        self.assertEqual(names, ["follow_20261104_120000.json", "follow_20261104_130000.json"])


if __name__ == "__main__":
    unittest.main()
