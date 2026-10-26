"""10-15 晚实机记录驱动的提速与视觉鲁棒性回归（离线，不访问硬件）。"""
import json
import pathlib
import sys
import unittest
from unittest.mock import patch

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))
import numpy as np
from tools.grasp import auto_grasp as ag
from test_auto_grasp import NO_VERIFICATION_VIEWS, SimulatedRunner, target

LIFT_GOAL = [0.33419842830242596, 45.107536792168496, 72.97712646767916, 2.742609, 10.0, 0.0]
# grasp_1428c1b8…（10-15 21:08 绿块）抬升段的 MOTION_FEEDBACK：J1–J5 在第 3 条已到位，
# J6 被夹住的方块带偏 0.35° 后缓慢回落，旧判据直到第 9 条才算到位（多等约 5.5 s）。
LIFT_FEEDBACK = [
    [0.350, 56.608, 67.558, 2.742, 10.0, -4.830],
    [0.341, 50.497, 70.687, 2.743, 10.0, -1.631],
    [0.334, 45.430, 72.981, 2.743, 10.0, 0.352],
    [0.334, 45.107, 72.977, 2.743, 10.0, 0.352],
    [0.334, 45.107, 72.977, 2.743, 10.0, 0.330],
    [0.334, 45.108, 72.977, 2.743, 10.0, 0.330],
    [0.334, 45.108, 72.977, 2.743, 10.0, 0.260],
    [0.334, 45.108, 72.977, 2.743, 10.0, 0.190],
    [0.334, 45.108, 72.977, 2.743, 10.0, 0.169],
]


def _profile():
    return json.loads(ag.OVERRIDE_PROFILE_PATH.read_text(encoding="utf-8"))


class ArrivalToleranceTests(unittest.TestCase):
    def _replay(self, feedback):
        runner = SimulatedRunner()
        start = np.asarray([0.355, 59.371, 65.694, 2.742, 10.0, 0.865])
        reads = iter([start] + [np.asarray(row) for row in feedback])
        with patch.object(ag, "_joints", side_effect=lambda _, **_k: next(reads)) as joints, \
                patch.object(ag.time, "sleep"):
            runner.move(LIFT_GOAL, ag.GRASP_MOTION_SPEED_DEG_S, "抓取后抬升")
        return joints.call_count - 1   # 去掉起点读数

    def test_j6_creep_after_grip_no_longer_delays_arrival(self):
        # 第 4、5、6 条：J1–J5 ≤0.3°，J6 0.35°/0.33° ≤1°。
        self.assertEqual(self._replay(LIFT_FEEDBACK), 6)

    def test_camera_joints_keep_the_strict_tolerance(self):
        # J5 偏 0.35° 时相机已偏离，不能因为放宽 J6 而提前判到位。
        off = [row[:4] + [10.35, 0.0] for row in LIFT_FEEDBACK[3:6]]
        settled = [row[:5] + [0.0] for row in LIFT_FEEDBACK[3:6]]
        self.assertEqual(self._replay(LIFT_FEEDBACK[:3] + off + settled), 9)
        self.assertFalse(ag._joint_errors_within(
            [0, 0, 0, 0, 0, 1.01], [0] * 6))
        self.assertTrue(ag._joint_errors_within([.3, -.3, .3, -.3, .3, -1.0], [0] * 6))

    def test_verification_view_uses_the_same_per_axis_tolerance(self):
        runner = SimulatedRunner()
        view = {"joints_deg": list(LIFT_GOAL),
                "visibility": {"projected_bbox_xyxy": [0, 0, 10, 10]}}
        current = np.asarray(LIFT_GOAL) + [0, 0, 0, 0, 0, .35]
        frames = [{"state": "RUNNING", "frame_seq": i, "detections": []} for i in range(6)]
        evidence = {"samples": frames, "joints_before": [current.tolist()] * 3,
                    "joints_after": [current.tolist()] * 3}
        with patch.object(runner, "_scene_window", return_value=evidence):
            verdict = runner._verify_region("GREEN", [140, 117], view)
        self.assertNotEqual(verdict.get("reason"), "复查时相机姿态偏离计划")
        self.assertEqual(verdict["state"], "absent")
        evidence["joints_before"] = evidence["joints_after"] = [
            (current + [0, 0, 0, 0, .35, 0]).tolist()] * 3
        with patch.object(runner, "_scene_window", return_value=evidence):
            self.assertEqual(runner._verify_region("GREEN", [140, 117], view)["reason"],
                             "复查时相机姿态偏离计划")


class ReturnToRestingTests(unittest.TestCase):
    # grasp_fe710f53…（10-15 21:34 绿块）松爪后 20°/s 回 resting 的实测反馈；最后一条
    # J3 已到终点并读到 180.003°，J1 还在走，旧逻辑在此判“关节反馈超限”中止任务。
    FEEDBACK = [
        [72.963, -31.166, 139.210, 0.545, -1.442, 7.805],
        [51.429, -44.266, 151.821, 0.377, -0.995, 6.335],
        [20.251, -62.970, 169.917, 0.123, -0.323, 2.405],
        [10.889, -69.031, 175.226, 0.042, -0.118, 1.167],
        [1.543, -74.246, 180.003, -0.000, 0.001, 0.541],
    ]

    def _read(self, raw, goal=None):
        with patch.object(ag, "_value", return_value=list(raw)):
            return ag._joints(object(), goal=goal)

    def test_replay_of_the_aborted_return_now_reaches_resting(self):
        runner = SimulatedRunner()
        runner.q = np.asarray([75.3, -29.4, 136.6, .6, -1.6, 8.08])
        settled = [[0.0, -75.0, 180.002, 0.0, 0.0, 0.1]] * 3
        replies = iter([[75.3, -29.4, 136.6, .6, -1.6, 8.08]] + self.FEEDBACK + settled)
        # 回放的是 10-15 实测反馈，当时 J5 零点补偿为 0（resting 实际 J5 = 0）
        resting = np.array([0., -75., 180., 0., 0., 0.])
        with patch.object(ag, "_value", side_effect=lambda *a, **k: next(replies)), \
                patch.object(ag, "RESTING_JOINTS_DEG", resting), \
                patch.object(ag.time, "sleep"):
            arrived = runner.move(resting, ag.TRANSIT_MOTION_SPEED_DEG_S,
                                  "松爪后返回 resting", max_joint_delta_deg=110.0,
                                  max_j2_delta_deg=140.0, max_j3_delta_deg=140.0)
        self.assertTrue(np.allclose(arrived, resting, atol=.11))
        self.assertLessEqual(arrived[2], ag.JOINT_MAX[2])   # 规划只看到限位内的值

    def test_without_a_boundary_goal_the_same_reading_still_fails(self):
        with self.assertRaisesRegex(ag.GraspPreflightError, "J3=180.003"):
            self._read(self.FEEDBACK[-1])

    def test_real_limit_protection_is_not_relaxed(self):
        goal = ag.RESTING_JOINTS_DEG
        mid = [1.543, -74.246, 180.003, 0, 0, .541]
        self.assertEqual(self._read(mid, goal)[2], 180.0)
        with self.assertRaisesRegex(ag.GraspPreflightError, "J3=180.300"):
            self._read([1.543, -74.246, 180.3, 0, 0, .5], goal)        # 超出 0.25°
        with self.assertRaisesRegex(ag.GraspPreflightError, "J1=170.010"):
            self._read([170.01, -74.2, 179.0, 0, 0, 0], goal)         # 目标不在该限位
        with self.assertRaisesRegex(ag.GraspPreflightError, "J3=180.003"):
            self._read(mid, [0, -75, 175, 0, 0, 0])                   # 目标不在 J3 限位
        with self.assertRaisesRegex(ag.GraspPreflightError, "J2=-75.003"):
            self._read([0, -75.003, 179, 0, 0, 0], [0, -60, 180, 0, 0, 0])


class StableJointsTests(unittest.TestCase):
    def test_waits_briefly_for_a_settling_arm(self):
        rows = iter([[0, -75, 180, 0, 0, .0], [0, -75, 180, 0, 0, .2], [0, -75, 180, 0, 0, .3]] +
                    [[0, -75, 180, 0, 0, .31]] * 3)
        with patch.object(ag, "_joints", side_effect=lambda _, **_k: np.asarray(next(rows))), \
                patch.object(ag.time, "sleep"):
            self.assertAlmostEqual(ag._stable_joints(object())[5], .31)

    def test_still_refuses_a_moving_arm_after_the_wait(self):
        counter = iter(range(1000))
        moving = lambda _, **_k: np.asarray([0, -75, 180, 0, 0, next(counter) * .2])
        with patch.object(ag, "_joints", side_effect=moving), \
                patch.object(ag.time, "sleep"), \
                self.assertRaisesRegex(ag.GraspPreflightError, "尚未静止"):
            ag._stable_joints(object(), wait_s=0.0)


class MotionSpeedTests(unittest.TestCase):
    def test_contact_phases_keep_10_deg_s_and_free_space_is_faster(self):
        self.assertEqual(ag.GRASP_MOTION_SPEED_DEG_S, 10.0)
        self.assertGreater(ag.TRANSIT_MOTION_SPEED_DEG_S, ag.GRASP_MOTION_SPEED_DEG_S)
        self.assertGreater(ag.CARRY_MOTION_SPEED_DEG_S, ag.GRASP_MOTION_SPEED_DEG_S)
        self.assertLessEqual(ag.CARRY_MOTION_SPEED_DEG_S, ag.TRANSIT_MOTION_SPEED_DEG_S)
        # 10-23 提速第一步：空爪回 resting 20 → 30°/s（上限随之放到 30）；观察/复查位 20°/s
        self.assertLessEqual(ag.TRANSIT_MOTION_SPEED_DEG_S, 30.0)
        self.assertLessEqual(ag.OBSERVATION_MOTION_SPEED_DEG_S, ag.TRANSIT_MOTION_SPEED_DEG_S)
        # 提速第二步：伺服逐点仍慢于空爪移动；停留要盖住图像滞后（约 45 ms）+ 一帧（约 33 ms）
        self.assertLess(ag.SERVO_SPEED_DEG_S, ag.GRASP_MOTION_SPEED_DEG_S)
        self.assertGreaterEqual(ag.SERVO_DWELL_MS, 45 + 33)

        runner = SimulatedRunner()
        profile = json.loads(ag.PROFILE_PATH.read_text())
        profile.update(measured=True, measurement_source="offline_test_fixture")
        speeds = []
        original = ag.GraspRunner.move

        def spy(self, goal, speed, label, **kwargs):
            speeds.append((label, speed))
            return original(self, goal, speed, label, **kwargs)

        with patch.object(ag, "_stable_joints", side_effect=lambda p: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(ag, "_collect", side_effect=[target(), target()]), \
                patch("tools.grasp.grasp_planner.load_active_gripper_tcp",
                      return_value={"gripper_tcp_offset_tool_mm": [0, 0, 125]}), \
                patch.object(ag, "_outcome_view_plan", return_value=NO_VERIFICATION_VIEWS), \
                patch.object(ag.GraspRunner, "move", spy), \
                patch.object(ag.time, "sleep"):
            runner.workflow("YELLOW", True, profile)
        self.assertEqual(speeds, [("接近悬停位", ag.TRANSIT_MOTION_SPEED_DEG_S),
                                  ("下降到抓取位", 10.0), ("抓取后抬升", 10.0)])


class ObservationRobustnessTests(unittest.TestCase):
    # 10-15 grasp_1cc77949… 运动前复核时的检测快照：框与完整时同大小，原因是轮廓实心度。
    FLICKER = {"track_id": 2, "stable_state": "OCCLUDED", "fresh": True,
               "eligible_for_selection": False, "is_partial": True,
               "quality_verified": True, "missed_frames": 0, "confidence": .894551,
               "bounding_box": [148, 96, 44, 52], "cx": 170, "cy": 122,
               "full_center_known": True, "roi_truncated_sides": [],
               "occlusion_reason": "incomplete_contour"}

    def test_contour_flicker_retries_but_real_occlusion_moves_on(self):
        reason, retry = ag._observation_failure_reason([dict(self.FLICKER)])
        self.assertTrue(retry)
        self.assertIn("抖动", reason)
        for change in ({"occlusion_reason": "robot_mask"},
                       {"roi_truncated_sides": ["bottom"]},
                       {"full_center_known": False},
                       {"missed_frames": 1}):
            self.assertFalse(ag._observation_failure_reason(
                [dict(self.FLICKER, **change)])[1], change)

    def test_pre_motion_recheck_gets_one_long_window_for_a_flickering_lock(self):
        runner = SimulatedRunner()
        locked = {"track_id": 2, "color": "GREEN"}
        with patch.object(ag, "_collect", side_effect=[None, None, locked]) as collect, \
                patch.object(ag, "_observation_snapshot", return_value=[dict(self.FLICKER)]):
            self.assertIs(runner._recheck_target_before_motion("GREEN", locked), locked)
        self.assertEqual(collect.call_args_list[2].args, (runner.port, "GREEN", 8000))
        self.assertTrue(runner.outcome["pre_motion_recheck"]["long_window_used"])
        self.assertFalse(any(".move_j(" in call for call in runner.calls))

    def test_pre_motion_recheck_still_stops_for_another_track_or_occlusion(self):
        for snapshot in ([dict(self.FLICKER, track_id=5)],
                         [dict(self.FLICKER, occlusion_reason="robot_mask")], []):
            runner = SimulatedRunner()
            with patch.object(ag, "_collect", side_effect=[None, None]) as collect, \
                    patch.object(ag, "_observation_snapshot", return_value=snapshot), \
                    self.assertRaisesRegex(ag.GraspPreflightError, "接近前目标已丢失"):
                runner._recheck_target_before_motion("GREEN", {"track_id": 2})
            self.assertEqual(collect.call_count, 2)

    def _resting_detection(self, board_xy):
        model = json.loads(ag.MODEL_PATH.read_text(encoding="utf-8"))
        box = ag._project_observation_box(board_xy, ag.RESTING_JOINTS_DEG, model)
        return {"track_id": 4, "stable_state": "TRACK", "fresh": True, "is_partial": False,
                "quality_verified": True, "missed_frames": 0, "confidence": .85,
                "full_center_known": None, "raw_center_x": (box[0] + box[2]) / 2,
                "raw_center_y": (box[1] + box[3]) / 2}

    def test_resting_view_sends_the_camera_straight_to_a_covering_pose(self):
        # 纸面 (53, 53) mm 只在第 4 个观察位 [15,-55,165] 里完整可见；以前要先试前三个。
        runner = SimulatedRunner()
        runner.q = ag.RESTING_JOINTS_DEG.copy()
        hint = self._resting_detection((53.0, 53.0))
        with patch.object(ag, "_collect", side_effect=[target("RED")]) as collect, \
                patch.object(ag, "_observation_snapshot", return_value=[hint]), \
                patch.object(ag, "_stable_joints", side_effect=lambda p: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(ag.time, "sleep"):
            self.assertIsNotNone(runner.find_target("RED", True, _profile()))
        moves = [call for call in runner.calls if ".move_j(" in call]
        self.assertEqual(len(moves), 1)
        chosen = ag.BOARD_OBSERVATION_POSES[3]
        self.assertIn(",".join("%.9f" % value for value in chosen), moves[0])
        self.assertEqual(runner.outcome["resting_view_hint"]["first_pose"], list(chosen))
        self.assertEqual(collect.call_count, 1)

    def test_resting_view_without_detection_keeps_the_full_sweep(self):
        runner = SimulatedRunner()
        runner.q = ag.RESTING_JOINTS_DEG.copy()
        with patch.object(ag, "_collect", return_value=None), \
                patch.object(ag, "_observation_snapshot", side_effect=[None] + [[]] * 8), \
                patch.object(ag, "_stable_joints", side_effect=lambda p: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(ag.time, "sleep"):
            self.assertIsNone(runner.find_target("RED", True, _profile()))
        moves = [call for call in runner.calls if ".move_j(" in call]
        self.assertEqual(len(moves), len(ag.BOARD_OBSERVATION_POSES))


if __name__ == "__main__":
    unittest.main()
