"""批量碰撞检查（tools/grasp/fast_safety）与原逐点实现（canmv/retreat_safety）逐点对照；伺服雅可比与 IK 差分对照。"""

import json
import pathlib
import sys
import unittest

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from canmv.retreat_safety import _box_in_board, _boxes_intersect, board_transform, check_pose
from tools.calibration.dummy_fk import forward_kinematics
from tools.grasp import auto_grasp as ag
from tools.grasp import fast_safety
from tools.grasp.grasp_planner import load_board_transform, solve_position_ik
from tools.servo import approach_servo as ap


def _profile():
    profile = json.loads(ag.PROFILE_PATH.read_text(encoding="utf-8"))
    profile.update(measured=True, measurement_source="offline_test_fixture")
    return profile


def _random_paths(rng, count):
    """观察位 / 接近 / 夹取附近的随机关节段（有的贴纸面、有的穿过方块、有的超限）。"""
    anchors = [np.array(ag.BOARD_OBSERVATION_POSES[0]), np.array([0., 10., 140., 2.74, 10., 0.]),
               np.array([-10., 20., 105., 2.74, 20., 0.]), np.array([5., 30., 95., 2.74, 25., 5.])]
    for _ in range(count):
        a = anchors[rng.integers(len(anchors))] + rng.normal(0, [8, 8, 8, 2, 8, 20])
        b = a + rng.normal(0, [6, 10, 10, 1, 6, 15])
        yield a, b


class FastSafetyTests(unittest.TestCase):
    def test_fk_batch_matches_reference(self):
        rng = np.random.default_rng(1)
        q = rng.uniform(ag.JOINT_MIN, ag.JOINT_MAX, (50, 6))
        position, tcp, wrist = fast_safety.fk_batch(q)
        for i, row in enumerate(q):
            pose = forward_kinematics(row)
            np.testing.assert_allclose(position[i], pose["position_mm"], atol=1e-9)
            np.testing.assert_allclose(tcp[i], np.asarray(pose["T_base_tcp"])[:3, :3], atol=1e-12)
            np.testing.assert_allclose(wrist[i], np.asarray(pose["T_base_wrist_before_j6"])[:3, :3], atol=1e-12)

    def test_check_poses_matches_pointwise_check_pose(self):
        board = load_board_transform()
        profile = _profile()
        profile["cube_bounds_board_mm"] = [40., 40., -25., 65., 65., 0.]
        rng = np.random.default_rng(2)
        outcomes = set()
        for a, b in _random_paths(rng, 120):
            samples = np.linspace(a, b, 41)
            expected = (None, [])
            minimum = float("inf")
            try:
                for index, q in enumerate(samples):
                    result = check_pose(q.tolist(), board.tolist(), profile, 1.5)
                    if not result["safe"]:
                        expected = (index, result["reasons"])
                        break
                    minimum = min(minimum, result["minimum_tool_board_clearance_mm"])
            except ValueError as error:
                expected = ("ValueError", str(error))
            try:
                index, reasons, got_min = fast_safety.check_poses(samples, board, profile, 1.5)
                got = (index, reasons)
                if index is None:
                    self.assertAlmostEqual(got_min, minimum, places=6)
            except ValueError as error:
                got = ("ValueError", str(error))
            self.assertEqual(got, expected)
            outcomes.add("ok" if expected[0] is None else
                         "limit" if expected[0] == "ValueError" else expected[1][0].split(":")[0])
        # 随机样本确实覆盖了安全、贴纸面、扫到方块、超限几种情况
        self.assertTrue({"ok", "board_clearance", "limit"} <= outcomes, outcomes)

    def test_obstacle_hits_match_pointwise_intersection(self):
        board = load_board_transform()
        frame = board_transform(board.tolist())
        profile = _profile()
        obstacles = {("BLUE", 1): np.array([50., 120., -12.5]), ("RED", 2): np.array([90., 80., -12.5]),
                     ("GREEN", 3): np.array([130., 160., -12.5])}
        half = [12.5 * np.sqrt(2) + 3] * 2 + [15.5]
        rng = np.random.default_rng(3)
        hits = 0
        for a, b in _random_paths(rng, 120):
            samples = np.linspace(a, b, 31)
            expected = None
            for index, q in enumerate(samples):
                pose = forward_kinematics(q)
                for component in profile["components"]:
                    center, rotation, size = _box_in_board(component, pose, frame)
                    for key, obstacle in obstacles.items():
                        if _boxes_intersect(center, rotation, size, obstacle, half):
                            expected = (index, component["name"], key)
                            break
                    if expected:
                        break
                if expected:
                    break
            self.assertEqual(fast_safety.first_obstacle_hit(samples, profile, board, obstacles, half), expected)
            hits += expected is not None
        self.assertGreater(hits, 5)

    def test_servo_jacobian_matches_ik_central_difference(self):
        board = load_board_transform()
        steps = ap.plan_path([53., 53.], 0., ag.BOARD_OBSERVATION_POSES[0], board=board)
        a, l = (np.asarray(v) for v in steps[0]["approach_axes_board"])
        frame = np.column_stack([a, l])
        for step in steps[::3]:
            q = np.asarray(step["q"])
            point = np.linalg.inv(board) @ np.r_[ap._tcp_point(q), 1.0]
            for axis in (0, 1):
                e = np.zeros(2)
                e[axis] = 1.0

                def ik(sign):
                    xy = point[:2] + sign * frame @ e
                    p = (board @ [xy[0], xy[1], point[2], 1])[:3]
                    return np.asarray(solve_position_ik(p, q, ap.TOOL)["joints_deg"])

                np.testing.assert_allclose(np.asarray(step["jq"])[:, axis], (ik(1) - ik(-1)) / 2, atol=1e-3)


if __name__ == "__main__":
    unittest.main()
