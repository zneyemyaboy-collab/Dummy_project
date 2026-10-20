"""10-20 重新摆放（纸面转约 90°、移近 77 mm）后的适配：伺服接近方向、观察位来源。不连设备。"""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from tools.grasp import auto_grasp as ag
from tools.grasp.grasp_planner import load_board_transform
from tools.servo import approach_servo as ap


def _rz(degrees):
    c, s = np.cos(np.radians(degrees)), np.sin(np.radians(degrees))
    out = np.eye(4)
    out[:2, :2] = [[c, -s], [s, c]]
    return out


class ApproachAxesTests(unittest.TestCase):
    def setUp(self):
        self.board = load_board_transform()      # 测试固定为 10-05 摆放（conftest）

    def test_old_layout_keeps_board_x_as_approach(self):
        # 10-05 摆放下纸面 +x 背离底座：径向接近与原来的“沿纸面 −x 后撤”一致
        a, l = ap.approach_axes((112.2, 121.0), self.board)       # 参考帧拍摄位置
        self.assertGreater(a[0], 0.99)
        self.assertGreater(l[1], 0.99)

    def test_axes_point_from_base_towards_cube_after_board_rotation(self):
        # 纸面绕自身原点转 90°（与 10-20 实际摆放同类）：接近方向仍须由 J1 轴指向方块
        rotated = self.board @ _rz(90.0)
        for cube in ((40.0, 60.0), (150.0, 200.0), (95.0, 114.0)):
            a, l = ap.approach_axes(cube, rotated)
            base_cube = (rotated @ [cube[0], cube[1], 0, 1])[:2]
            base_dir = rotated[:2, :2] @ a
            radial = base_cube / np.linalg.norm(base_cube)
            self.assertGreater(float(base_dir @ radial) / np.linalg.norm(base_dir), 0.99)
            self.assertAlmostEqual(float(a @ l), 0.0, places=9)
            # 横向在底座下的方向与旧摆放一致（纸面不翻面时同手性）
            self.assertAlmostEqual(float(a[0] * l[1] - a[1] * l[0]), 1.0, places=9)

    def test_plan_backs_off_along_approach_axis(self):
        steps = ap.plan_path((112.2, 121.0), 0.0, ag.BOARD_OBSERVATION_POSES[0], board=self.board)
        a, _ = ap.approach_axes((112.2, 121.0), self.board)
        self.assertEqual(steps[0]["approach_axes_board"][0], a.round(6).tolist())
        # 起点后撤 60 mm、终点在方块上：TCP 纸面位置沿 a 由 −60 走到 0
        from tools.calibration.dummy_fk import forward_kinematics

        def tcp_board(q):
            tcp = np.asarray(forward_kinematics(q)["T_base_tcp"], float) @ np.r_[ap.TOOL, 1.0]
            return (np.linalg.inv(self.board) @ tcp)[:2]

        start = tcp_board(steps[0]["q"]) - [112.2, 121.0]
        end = tcp_board(steps[-1]["q"]) - [112.2, 121.0]
        self.assertAlmostEqual(float(start @ a), -60.0, delta=0.5)
        self.assertLess(np.linalg.norm(end), 0.5)


class ObservationPoseFileTests(unittest.TestCase):
    def test_missing_file_uses_built_in_route(self):
        poses = ag.load_observation_poses(Path(tempfile.gettempdir()) / "no_such_poses.json")
        self.assertEqual(poses, ag.DEFAULT_BOARD_OBSERVATION_POSES)

    def test_file_poses_are_used_in_order(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "observation_poses.json"
            path.write_text(json.dumps({"poses": [[0, -55, 145, 2.742609, 30, 0],
                                                  [5, -50, 160, 2.742609, 30, 0]]}), encoding="utf-8")
            poses = ag.load_observation_poses(path)
        self.assertEqual(poses[0], (0.0, -55.0, 145.0, 2.742609, 30.0, 0.0))
        self.assertEqual(len(poses), 2)

    def test_invalid_poses_are_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "observation_poses.json"
            for poses in ([], [[0, -90, 145, 0, 30, 0]], [[0, -50, 145, 0, 30]],
                          [[0, float("nan"), 145, 0, 30, 0]]):
                path.write_text(json.dumps({"poses": poses}), encoding="utf-8")
                with self.assertRaises(ValueError):
                    ag.load_observation_poses(path)

    def test_tests_run_with_the_old_layout_route(self):
        # conftest 固定 10-05 摆放的快照目录里没有观察位文件 → 内置四位
        self.assertEqual(ag.BOARD_OBSERVATION_POSES, ag.DEFAULT_BOARD_OBSERVATION_POSES)


if __name__ == "__main__":
    unittest.main()
