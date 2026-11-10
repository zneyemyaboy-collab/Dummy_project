"""主动臂 Star Arm 102-LD 的 3D 模型（11-06）：LD 链与映射用的 ROS 链对得上、网格加载 / 下载核对、场景显示。

官方网格不入库（授权未明，见 workbench/leader_model.py），测试用合成的小网格。"""

import importlib.util
import socket
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np
from scipy.spatial.transform import Rotation

from workbench import leader, leader_model

HAS_VISER = importlib.util.find_spec("viser") is not None


def _fake_meshes(folder):
    import trimesh

    folder = Path(folder)
    for index, name in enumerate(leader_model.MESH_FILES):
        box = trimesh.creation.box(extents=(0.02, 0.02, 0.02 + 0.001 * index))
        box.export(folder / name)
    return folder


class ChainTests(unittest.TestCase):
    def test_ld_chain_matches_the_mapping_chain(self):
        lo = np.array([r[0] for r in leader.LEADER_RANGES_DEG], float)
        hi = np.array([r[1] for r in leader.LEADER_RANGES_DEG], float)
        rng = np.random.default_rng(6)
        worst = 0.0
        for q in [np.zeros(6)] + [rng.uniform(lo, hi) for _ in range(300)]:
            ros = leader.leader_frames_mm(q)[5]
            ld = leader_model.frames_m(q)[6]
            worst = max(worst, float(np.linalg.norm(ros[:3, 3] - ld[:3, 3] * 1000.0)))
            angle = np.degrees(Rotation.from_matrix(ros[:3, :3].T @ ld[:3, :3]).magnitude())
            self.assertLess(angle, 0.01)                          # 姿态一致：关节方向核对不受影响
        self.assertLess(worst, 20.0)                              # 大臂、前臂偏置各差约 8 mm

    def test_frames_cover_every_mesh_and_the_handle_rides_on_link6(self):
        frames = leader_model.frames_m([10, 20, 30, 40, 50, 60])
        self.assertEqual(len(frames), len(leader_model.MESH_FILES))
        for handle in frames[7:]:
            self.assertLess(np.linalg.norm(handle[:3, 3] - frames[6][:3, 3]), 0.02)
            np.testing.assert_allclose(handle[:3, :3], frames[6][:3, :3])

    def test_skeleton_points_follow_the_model_chain(self):
        q = [5, 30, 60, -20, 15, 40]
        points = leader_model.points_mm(q)
        self.assertEqual(len(points), len(leader.leader_points_mm(q)))
        np.testing.assert_allclose(points[-1], leader_model.frames_m(q)[6][:3, 3] * 1000.0)


class MeshFileTests(unittest.TestCase):
    def test_missing_files_mean_skeleton_only(self):
        with tempfile.TemporaryDirectory() as folder:
            self.assertFalse(leader_model.available(folder))
            self.assertEqual(leader_model.load_meshes(folder), [])

    def test_loads_every_link(self):
        with tempfile.TemporaryDirectory() as folder:
            meshes = leader_model.load_meshes(_fake_meshes(folder))
        self.assertEqual([index for index, _ in meshes], list(range(len(leader_model.MESH_FILES))))
        self.assertTrue(all(len(mesh.faces) == 12 for _, mesh in meshes))

    def test_fetch_checks_the_size_before_saving(self):
        sizes = dict(zip(leader_model.MESH_FILES, leader_model.MESH_SIZES))
        urls = []

        def opener(url):
            urls.append(url)
            return b"x" * sizes[url.rsplit("/", 1)[1]]

        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(leader_model.fetch(folder, opener), list(leader_model.MESH_FILES))
            self.assertTrue(leader_model.available(folder))
            self.assertIn("不入库", (Path(folder) / "SOURCE.txt").read_text(encoding="utf-8"))
            self.assertEqual(leader_model.fetch(folder, opener), [])          # 已齐：不再下载
            self.assertTrue(all(url.startswith(leader_model.SOURCE) for url in urls))
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(RuntimeError):
                leader_model.fetch(folder, lambda url: b"<html>404</html>")
            self.assertEqual(list(Path(folder).glob("*.STL")), [])


@unittest.skipUnless(HAS_VISER, "需要 viser（工作台虚拟环境）")
class SceneTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import viser
        from workbench import scene as scene_module

        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        cls.scene_module = scene_module
        cls.server = viser.ViserServer(port=port, verbose=False)
        cls.folder = tempfile.TemporaryDirectory()
        _fake_meshes(cls.folder.name)

    @classmethod
    def tearDownClass(cls):
        cls.server.stop()
        cls.folder.cleanup()

    def scene(self, folder):
        twin = self.scene_module.TwinScene(self.server)
        patch = mock.patch.object(leader_model, "MESH_DIR", Path(folder))
        patch.start()
        self.addCleanup(patch.stop)
        return twin

    def test_model_follows_the_reading_and_hides_with_the_skeleton(self):
        twin = self.scene(self.folder.name)
        q = [10.0, 40.0, 80.0, -30.0, 20.0, 45.0]
        with mock.patch.object(leader_model, "load_meshes", wraps=leader_model.load_meshes) as load:
            twin.show_leader(leader.leader_points_mm(q), "主动臂", joints_deg=q)
            twin.show_leader(leader.leader_points_mm(q), "主动臂", joints_deg=q)
        self.assertEqual(load.call_count, 1)                    # 网格只加载一次
        rig = twin.leader_rig
        self.assertTrue(rig and rig.visible)
        expected = leader_model.frames_m(q)[6][:3, 3] + np.asarray(self.scene_module.LEADER_OFFSET_M)
        np.testing.assert_allclose(np.asarray(rig.frames[6].position) + np.asarray(rig.root.position), expected,
                                   atol=1e-6)
        skeleton, tip, _ = twin.leader_handles
        np.testing.assert_allclose(tip.position, expected, atol=1e-6)   # 骨架末端和模型对齐
        twin.hide_leader()
        self.assertFalse(rig.visible)
        self.assertFalse(skeleton.visible)

    def test_without_meshes_only_the_skeleton_is_drawn(self):
        with tempfile.TemporaryDirectory() as empty:
            twin = self.scene(empty)
            q = [0.0, 30.0, 60.0, 0.0, 0.0, 0.0]
            twin.show_leader(leader.leader_points_mm(q), "主动臂", joints_deg=q)
        self.assertIs(twin.leader_rig, False)
        np.testing.assert_allclose(twin.leader_handles[1].position,
                                   leader.leader_points_mm(q)[-1] / 1000.0 +
                                   np.asarray(self.scene_module.LEADER_OFFSET_M), atol=1e-6)

    def test_bad_joints_are_refused(self):
        twin = self.scene(self.folder.name)
        q = [0.0, 30.0, 60.0, 0.0, 0.0, 0.0]
        twin.show_leader(leader.leader_points_mm(q), "主动臂", joints_deg=q)
        with self.assertRaises(ValueError):
            twin.leader_rig.set_joints([0.0, float("nan"), 0, 0, 0, 0])


if __name__ == "__main__":
    unittest.main()
