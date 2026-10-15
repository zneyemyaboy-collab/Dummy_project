"""工作台的 URDF 必须与固件 FK 一致，CAD 网格配准误差必须在毫米级。"""

import importlib.util
import math
import unittest

import numpy as np

from canmv.dummy_kinematics import forward_kinematics
from workbench import robot_model


HAS_YOURDFPY = importlib.util.find_spec("yourdfpy") is not None
HAS_TRIMESH = importlib.util.find_spec("trimesh") is not None


class WorkbenchModelTests(unittest.TestCase):
    def test_chain_matches_firmware_fk(self):
        rng = np.random.default_rng(7)
        for _ in range(300):
            joints = rng.uniform(-170, 170, 6)
            tcp = robot_model.link_frames_mm(joints)[-1]
            reference = forward_kinematics(joints)
            np.testing.assert_allclose(tcp[:3, 3], reference["position_mm"], atol=1e-9)
            np.testing.assert_allclose(tcp[:3, :3], reference["rotation_matrix"], atol=1e-12)

    def test_cad_axes_coincide_with_firmware_axes(self):
        # 参考姿态 (0,0,90,0,0,0) 下 CAD 关节轴与固件关节轴平行、线距 ≤ 3 mm；
        # 若把零位换算写成 (0,-75,180) 之类的错误值，这里会立刻失败。
        for row in robot_model.alignment_report():
            self.assertLess(row["axis_angle_deg"], 0.01, row)
            self.assertLess(row["line_distance_mm"], 3.0, row)
        wrong = robot_model.alignment_report((0.0, -75.0, 180.0, 0.0, 0.0, 0.0))
        self.assertGreater(max(row["axis_angle_deg"] for row in wrong), 10.0)

    @unittest.skipUnless(HAS_YOURDFPY, "需要 yourdfpy（工作台虚拟环境）")
    def test_urdf_joint_values_are_firmware_angles(self):
        urdf = robot_model.load_urdf(mesh_dir=None)
        self.assertEqual(tuple(urdf.actuated_joint_names), robot_model.JOINT_NAMES)
        rng = np.random.default_rng(3)
        for _ in range(50):
            joints = rng.uniform(-120, 120, 6)
            urdf.update_cfg(np.radians(joints))
            transform = urdf.get_transform("tcp", "base")
            reference = forward_kinematics(joints)
            np.testing.assert_allclose(transform[:3, 3] * 1000.0,
                                       reference["position_mm"], atol=1e-6)
            np.testing.assert_allclose(transform[:3, :3],
                                       reference["rotation_matrix"], atol=1e-9)

    @unittest.skipUnless(HAS_YOURDFPY and robot_model.MESH_DIR.is_dir(),
                         "需要 yourdfpy 和 dummy-auk 网格")
    def test_mesh_visual_origins_follow_reference_alignment(self):
        # 万向锁姿态下 rpy 转换也必须还原同一个矩阵。
        urdf = robot_model.load_urdf()
        reference = robot_model.link_frames_mm(robot_model.CAD_REFERENCE_JOINTS_DEG)
        to_base = robot_model.assembly_to_base_mm()
        for index, name in enumerate(("base",) + tuple("link%d" % i for i in range(1, 7))):
            visual = urdf.link_map[name].visuals[0].origin
            expected = to_base if index == 0 else np.linalg.inv(reference[index - 1]) @ to_base
            np.testing.assert_allclose(visual[:3, :3], expected[:3, :3], atol=1e-8)
            np.testing.assert_allclose(visual[:3, 3] * 1000.0, expected[:3, 3], atol=1e-5)

    @unittest.skipUnless(HAS_YOURDFPY, "需要 yourdfpy（工作台虚拟环境）")
    def test_every_appearance_keeps_firmware_kinematics(self):
        joints = (12.0, -40.0, 150.0, 20.0, 35.0, -60.0)
        reference = forward_kinematics(joints)
        for key in robot_model.appearance_options():
            urdf = robot_model.load_urdf(appearance=key)
            urdf.update_cfg(np.radians(joints))
            transform = urdf.get_transform("tcp", "base")
            np.testing.assert_allclose(transform[:3, 3] * 1000.0, reference["position_mm"],
                                       atol=1e-6, err_msg=key)
            self.assertTrue(urdf.link_map["link6"].visuals, "%s 缺少 J6 法兰外观" % key)

    def test_cad_assets_reducers_sit_on_firmware_axes(self):
        # 由 STEP 生成的资产（若已生成）：每个谐波减速器中心离固件关节轴 ≤ 2 mm，
        # 证明装配体 → 固件 Base 的换算与零件分组正确。
        import json

        manifests = sorted(robot_model.ASSETS_DIR.glob("*/manifest.json"))
        if not manifests:
            self.skipTest("尚未运行 python -m workbench.cad_build")
        for path in manifests:
            manifest = json.loads(path.read_text(encoding="utf-8"))
            rows = manifest["reducer_axis_check"]
            self.assertGreaterEqual(len(rows), 4, path.parent.name)
            for row in rows:
                self.assertLessEqual(row["line_distance_mm"], 2.0, (path.parent.name, row))
            joints = {row["joint"] for row in rows}
            self.assertTrue({2, 3, 5} <= joints, (path.parent.name, joints))

    @unittest.skipUnless(HAS_TRIMESH, "需要 trimesh（工作台虚拟环境）")
    def test_cad_visuals_keep_full_tessellation_and_exact_normals(self):
        # 2026-10-15 用户反馈“表面凹凸不平”：旧版聚类+减面到 18% 并重估法线。
        # 现在实际臂必须保留 STEP 细分的全部三角形，且每个顶点带单位长度的曲面法线。
        import json

        import trimesh

        manifests = sorted(robot_model.ASSETS_DIR.glob("*/manifest.json"))
        if not manifests:
            self.skipTest("尚未运行 python -m workbench.cad_build")
        for path in manifests:
            manifest = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(manifest["faces_after"], manifest["faces_before"], path.parent.name)
            self.assertLessEqual(manifest["tessellation"]["linear_mm"], 0.1)
            visual = max(manifest["visuals"], key=lambda item: item["faces"])
            mesh = trimesh.load(path.parent / visual["file"], process=False)
            self.assertIn("vertex_normals", mesh._cache.cache, "法线未随文件加载")
            lengths = np.linalg.norm(mesh.vertex_normals, axis=1)
            self.assertTrue(np.allclose(lengths, 1.0, atol=1e-4))

    @unittest.skipUnless(HAS_TRIMESH, "需要 trimesh（工作台虚拟环境）")
    def test_parallel_gripper_matches_calibrated_tcp(self):
        from workbench import gripper_model as gripper

        # 夹 25 mm 方块时连杆竖直、指尖在法兰外 140 mm（标定值），夹持中心 125 mm。
        self.assertAlmostEqual(gripper.link_angle_deg(25.0), 0.0, places=9)
        self.assertAlmostEqual(gripper.tip_z_mm(25.0), 140.0, places=9)
        for gap in (0.0, 10.0, 25.0, 47.0, 60.0):
            self.assertAlmostEqual(gripper.pad_gap_mm(gap), gap, places=6)
        # 平行四连杆：指尖走圆弧，张开/闭合时都比 25 mm 时短；两侧对称、手指不转动。
        self.assertLess(gripper.tip_z_mm(60.0), 140.0)
        self.assertLess(gripper.tip_z_mm(0.0), 140.0)
        poses = gripper.moving_poses(47.0)
        left, right = poses[(-1, "finger")], poses[(1, "finger")]
        self.assertEqual(left[0], (1.0, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(left[1][1], -right[1][1], places=12)
        self.assertAlmostEqual(left[1][2], right[1][2], places=12)

    def test_reference_pose_is_upright_l_shape(self):
        points = forward_kinematics(robot_model.CAD_REFERENCE_JOINTS_DEG)["position_mm"]
        self.assertAlmostEqual(points[1], 0.0, places=9)
        self.assertTrue(math.isclose(points[2], 307.0, abs_tol=1e-9))


if __name__ == "__main__":
    unittest.main()
