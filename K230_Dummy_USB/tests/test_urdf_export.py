"""入库的 urdf/dummy_v2_k230.urdf：与重新生成的一致、与固件 FK / 视觉标定 / 抓取代码一致。"""

import importlib.util
import json
import math
import sys
import unittest
from pathlib import Path

import numpy as np

from canmv.dummy_kinematics import forward_kinematics
from canmv.dummy_interface import JOINT_LIMITS_DEG
from workbench import gripper_model, robot_model


ROOT = Path(__file__).resolve().parents[1]
HAS_DEPS = all(importlib.util.find_spec(name) is not None
               for name in ("yourdfpy", "trimesh", "viser"))


def _load(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


@unittest.skipUnless(HAS_DEPS, "需要 yourdfpy、trimesh、viser")
class UrdfExportTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import yourdfpy
        from workbench import urdf_export

        cls.export = urdf_export
        cls.vision = _load(urdf_export.VISION_MODEL_PATH)
        cls.files = urdf_export.generate(cls.vision)
        cls.urdf = yourdfpy.URDF.load(str(urdf_export.OUT_DIR / urdf_export.URDF_NAME),
                                      build_scene_graph=True, load_meshes=False)

    def frame(self, joints_deg, name):
        self.urdf.update_cfg(np.radians(joints_deg))
        transform = np.asarray(self.urdf.get_transform(name, "base"), float).copy()
        transform[:3, 3] *= 1000.0
        return transform

    def test_committed_files_are_up_to_date(self):
        stale = self.export.stale_files(self.export.OUT_DIR, self.files)
        self.assertEqual(stale, [], "urdf/ 过期，请运行 python -m workbench.urdf_export")

    def test_six_actuated_joints_and_all_meshes_exist(self):
        self.assertEqual(self.urdf.actuated_joint_names, list(robot_model.JOINT_NAMES))
        for joint, (lower, upper) in zip(robot_model.JOINT_NAMES, JOINT_LIMITS_DEG):
            limit = self.urdf.joint_map[joint].limit
            self.assertAlmostEqual(limit.lower, math.radians(lower), places=8)
            self.assertAlmostEqual(limit.upper, math.radians(upper), places=8)
        meshes = [visual.geometry.mesh.filename for link in self.urdf.robot.links
                  for visual in link.visuals if visual.geometry.mesh is not None]
        self.assertTrue(any(name.startswith("meshes/gripper/") for name in meshes))
        self.assertTrue(any(name.startswith("meshes/camera/") for name in meshes))
        for name in meshes:
            self.assertTrue((self.export.OUT_DIR / name).is_file(), name)

    def test_tcp_and_wrist_match_firmware_fk(self):
        rng = np.random.default_rng(20261027)
        limits = np.asarray(JOINT_LIMITS_DEG, float)
        for _ in range(200):
            joints = rng.uniform(limits[:, 0], limits[:, 1])
            fk = forward_kinematics(joints.tolist())
            np.testing.assert_allclose(self.frame(joints, "tcp"), fk["T_base_tcp"], atol=1e-6)
            np.testing.assert_allclose(self.frame(joints, "wrist_before_j6"),
                                       fk["T_base_wrist_before_j6"], atol=1e-6)

    def test_camera_matches_vision_model_at_pivot_and_misses_only_the_j5_correction(self):
        from tools.grasp.cube_localization import _camera_transform

        pivot = float(self.vision["j5_pivot_deg"])
        joints = np.array([12.0, -20.0, 140.0, 2.742609, pivot, 33.0])
        np.testing.assert_allclose(self.frame(joints, "k230_camera_optical"),
                                   _camera_transform(joints, self.vision), atol=1e-6)
        # J6 转动不带动相机
        turned = joints.copy()
        turned[5] = -80.0
        np.testing.assert_allclose(self.frame(turned, "k230_camera_optical"),
                                   _camera_transform(joints, self.vision), atol=1e-6)
        # 其他 J5：URDF 是标定中心角的安装位姿，与完整模型差的正好是随 J5 的线性修正
        for j5 in (5.0, 10.0, 40.0):
            joints[4] = j5
            urdf_camera = self.frame(joints, "k230_camera_optical")
            full = _camera_transform(joints, self.vision)
            delta = np.linalg.inv(urdf_camera) @ full
            fraction = (j5 - pivot) / float(self.vision["j5_scale_deg"])
            np.testing.assert_allclose(delta[:3, 3],
                                       np.asarray(self.vision["delta_translation_slope_mm"]) * fraction,
                                       atol=1e-6)

    def test_gripper_center_is_what_the_grasp_code_uses(self):
        source = (ROOT / "tools/grasp/auto_grasp.py").read_text(encoding="utf-8")
        self.assertIn("[0, 0, 125]", source)
        self.assertEqual(robot_model.GRIPPER_CENTER_MM, (0.0, 0.0, 125.0))
        joints = [5.0, 30.0, 100.0, 2.742609, 10.0, -4.0]
        tcp = forward_kinematics(joints)["T_base_tcp"]
        np.testing.assert_allclose(self.frame(joints, "gripper_center")[:3, 3],
                                   (np.asarray(tcp) @ [0, 0, 125, 1])[:3], atol=1e-6)
        # 两侧夹持垫相距 25 mm、中点就是夹爪中心；与 gripper_model 夹 25 mm 时一致
        minus = self.frame(joints, "finger_pad_minus_y")[:3, 3]
        plus = self.frame(joints, "finger_pad_plus_y")[:3, 3]
        self.assertAlmostEqual(float(np.linalg.norm(plus - minus)), 25.0, places=6)
        self.assertAlmostEqual(gripper_model.pad_gap_mm(robot_model.URDF_GRIP_GAP_MM), 25.0, places=6)
        np.testing.assert_allclose((plus + minus) / 2.0, self.frame(joints, "gripper_center")[:3, 3],
                                   atol=1e-6)

    def test_measured_midline_offset_reproduces_the_1018_closing_push(self):
        """10-18 参考帧：闭合把方块沿纸面 −y 推了 5.5 mm（121.0 → 115.5），换算到工具系 ≈ +y 5.5 mm。"""
        reference = _load(ROOT / "calibration_data/results/approach_servo_reference.json")
        board = np.asarray(_load(ROOT / "tests/fixtures/calibration_layout_20261005/"
                                 "board_in_base_vision_active.json")["T_base_board"], float)
        rotation = np.asarray(forward_kinematics(reference["grasp_joints"])["T_base_tcp"], float)[:3, :3]
        push_tool = rotation.T @ board[:3, :3] @ [0.0, 115.5 - 121.0, 0.0]
        offset = np.asarray(robot_model.GRIPPER_MIDLINE_OFFSET_MM, float)
        np.testing.assert_allclose(offset, push_tool, atol=0.3)
        joints = reference["grasp_joints"]
        np.testing.assert_allclose(
            self.frame(joints, "gripper_center_measured")[:3, 3] - self.frame(joints, "gripper_center")[:3, 3],
            rotation @ offset, atol=1e-6)

    def test_gripper_mesh_sits_on_the_flange_and_reaches_the_fingertips(self):
        meshes = self.export.gripper_meshes()
        vertices = np.vstack([mesh.vertices for mesh in meshes.values()]) * 1000.0
        self.assertAlmostEqual(float(vertices[:, 2].min()), 0.0, delta=0.5)      # 转接盘贴法兰
        self.assertAlmostEqual(float(vertices[:, 2].max()),
                               gripper_model.tip_z_mm(robot_model.URDF_GRIP_GAP_MM), delta=0.5)


if __name__ == "__main__":
    sys.exit(unittest.main())
