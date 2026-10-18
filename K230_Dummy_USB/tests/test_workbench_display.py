"""10-16 上位机显示改动：插值帧率、夹起方块跟随、相机挂载、视野投影、观察位标记、标定纸。"""

import builtins
import importlib.util
import socket
import sys
import unittest
from unittest import mock

import numpy as np

from workbench import motion_display, robot_model
from workbench.link import PlanState, RobotLink
from workbench.motion_display import MotionInterpolator
from workbench.simulator import RESTING, SimulatedK230Serial

HAS_VISER = importlib.util.find_spec("viser") is not None
OBSERVATION = (0.0, -45.0, 150.0, 2.742609, 10.0, 0.0)


def _free_port():
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


class MotionInterpolatorTests(unittest.TestCase):
    def test_never_shows_a_pose_that_has_not_been_measured_yet(self):
        motion = MotionInterpolator()
        q0, q1 = np.zeros(6), np.full(6, 10.0)
        motion.add(0.0, q0)
        motion.add(0.25, q1)
        for now in np.arange(0.0, 1.0, 1 / 60.0):
            shown = motion.at(now)
            self.assertTrue(np.all(shown >= q0 - 1e-9) and np.all(shown <= q1 + 1e-9))
        # 最新读数刚到时显示还在旧位置附近，一个采样间隔后才到达，不外推。
        self.assertTrue(np.allclose(motion.at(0.25), q0, atol=1e-6))
        self.assertTrue(np.allclose(motion.at(0.5), q1))
        self.assertTrue(motion.settled(0.5))

    def test_steady_readings_give_evenly_spaced_frames(self):
        motion = MotionInterpolator()
        for index in range(5):
            motion.add(index * 0.25, np.full(6, index * 5.0))
        frames = [motion.at(1.0 + k / 60.0)[0] for k in range(16)]
        steps = np.diff(frames)
        self.assertTrue(np.all(steps > 0))
        self.assertLess(np.ptp(steps), 1e-6)     # 匀速，不再“先快后慢”

    def test_long_gap_holds_then_moves_only_at_the_end(self):
        motion = MotionInterpolator()
        motion.add(0.0, np.zeros(6))
        motion.add(0.25, np.zeros(6))
        motion.add(8.0, np.full(6, 20.0))        # 任务里几秒不读，之后一次大位移
        delay = motion.delay()
        self.assertAlmostEqual(delay, 0.25)
        start = 8.0 - motion_display.SEGMENT_MAX_S + delay
        self.assertTrue(np.allclose(motion.at(start - 0.05), 0.0))
        self.assertTrue(0 < motion.at(start + 0.3)[0] < 20)

    def test_rejects_invalid_samples(self):
        motion = MotionInterpolator()
        motion.add(0.0, [0, float("nan"), 0, 0, 0, 0])
        motion.add(0.1, [0, 0, 0])
        self.assertIsNone(motion.at(1.0))


class HeldCubeStateTests(unittest.TestCase):
    def setUp(self):
        self.link = RobotLink("SIM", serial_factory=SimulatedK230Serial, simulated=False,
                              autostart=False)
        self.link._plan = PlanState(3, "executing", "下降到抓取位", None, (),
                                    (300.0, 10.0, -4.0), "GREEN", "", 0.0)

    def tearDown(self):
        self.link.close()

    def test_close_then_open_follows_then_releases(self):
        self.assertIsNone(self.link.held_state())
        self.link.note_task_gripper(2000)       # 任务开始时张开：没有夹持，忽略
        self.assertIsNone(self.link.held_state())
        self.link.note_task_gripper(1100)
        held = self.link.held_state()
        self.assertEqual((held.state, held.color, held.source_center_mm),
                         ("held", "GREEN", (300.0, 10.0, -4.0)))
        self.link.note_source_check("absent")
        self.assertEqual(self.link.held_state().state, "held")
        self.link._angles = (75.3, -29.4, 136.6, .6, -1.6, 8.08)
        self.link.note_task_gripper(2000)
        released = self.link.held_state()
        self.assertEqual(released.state, "released")
        self.assertEqual(released.release_joints_deg, (75.3, -29.4, 136.6, .6, -1.6, 8.08))
        self.link.clear_held()
        self.assertIsNone(self.link.held_state())

    def test_source_still_occupied_puts_cube_back(self):
        self.link.note_task_gripper(1100)
        self.link.note_source_check("present")
        self.assertEqual(self.link.held_state().state, "at_source")

    def test_hooks_forward_gripper_and_source_check_without_changing_results(self):
        from tools.grasp import auto_grasp
        from workbench import grasp_hooks

        self.assertEqual(grasp_hooks.missing_hook_points(auto_grasp), [])
        verdict = {"state": "absent", "reason": "x"}
        runner = mock.Mock()
        with mock.patch.object(auto_grasp.GraspRunner, "value",
                               lambda self, e, t=20: {"last_cli_pulse_us": 1100,
                                                      "pwm_active": True}), \
                mock.patch.object(auto_grasp.GraspRunner, "_verify_source_with_retry",
                                  lambda self, *a: verdict):
            with grasp_hooks.observe_grasp(self.link, auto_grasp, "GREEN", lambda key: None):
                reply = auto_grasp.GraspRunner.value(runner, "x.set_pulse_us(1100)")
                checked = auto_grasp.GraspRunner._verify_source_with_retry(
                    runner, "GREEN", [0, 0], {})
        self.assertEqual(reply["last_cli_pulse_us"], 1100)
        self.assertIs(checked, verdict)
        self.assertEqual(self.link.held_state().state, "held")


@unittest.skipUnless(HAS_VISER, "需要 viser（工作台虚拟环境）")
class SceneDisplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import viser
        from workbench import scene as scene_module

        cls.scene_module = scene_module
        cls.server = viser.ViserServer(port=_free_port(), verbose=False)
        cls.scene = scene_module.TwinScene(cls.server)
        cls.model = cls.scene.cal["vision_model"]

    @classmethod
    def tearDownClass(cls):
        cls.server.stop()

    def test_camera_rides_on_the_j5_link_not_the_gripper(self):
        sm = self.scene_module
        camera_in_link = sm.camera_in_link_mm(self.model)
        for joints in ((0, 0, 90, 0, 60, 0), (0, 0, 90, 0, 60, 90), (10, -45, 150, 3, 60, -40)):
            link = robot_model.link_frames_mm(joints)[sm.CAMERA_LINK - 1]
            drawn = link @ camera_in_link
            calibrated = sm.camera_pose_mm(joints, self.model)
            self.assertLess(np.linalg.norm(drawn[:3, 3] - calibrated[:3, 3]), 0.5, joints)
        # J5 偏离标定中心时，示意模型与逐帧标定的差别只来自 J5 线性修正（毫米级）。
        joints = OBSERVATION
        link = robot_model.link_frames_mm(joints)[sm.CAMERA_LINK - 1]
        self.assertLess(np.linalg.norm((link @ camera_in_link)[:3, 3] -
                                       sm.camera_pose_mm(joints, self.model)[:3, 3]), 6.0)
        names = [handle.name for handle in self.scene.actual.meshes]
        self.assertTrue(any(name.startswith("/robot/link5/k230/") for name in names))
        self.assertFalse(any("/gripper/k230" in name for name in names))

    def test_k230_v3_board_matches_the_photo_layout(self):
        from workbench import gripper_model

        parts = {name: mesh for name, mesh, _ in gripper_model.canmv_k230_v3_parts()}
        for name in ("k230_pcb", "k230_lens", "k230_hdmi", "k230_rj45", "k230_usbc_1",
                     "k230_header", "k230_wifi", "k230_flex"):
            self.assertIn(name, parts)
        pcb = parts["k230_pcb"].bounds * 1000
        self.assertTrue(np.allclose(pcb[1] - pcb[0], gripper_model.K230_BOARD_MM, atol=1e-6))
        # 镜头在光心、朝 +z；板身从上边缘向相机 +y（指向腕部轴线）延伸，在镜头后面。
        lens = parts["k230_lens"].bounds * 1000
        self.assertTrue(np.allclose((lens[0][:2] + lens[1][:2]) / 2, 0, atol=1e-6))
        self.assertLess(abs(lens[1][2]), 0.5)
        self.assertAlmostEqual(pcb[0][1], -gripper_model.K230_LENS_FROM_TOP_MM)
        self.assertGreater(pcb[1][1], 45)
        self.assertLess(pcb[1][2], -5.9)
        model = self.model
        in_link = self.scene_module.camera_in_link_mm(model)
        toward_axis = -in_link[:3, 3].copy()
        toward_axis[1] = 0
        self.assertGreater(in_link[:3, 1] @ toward_axis / np.linalg.norm(toward_axis), 0.9)

    def test_field_of_view_reaches_the_paper(self):
        sm = self.scene_module
        board = self.scene.cal["T_base_board"]
        camera = sm.camera_pose_mm(OBSERVATION, self.model)
        apex, ground = sm.camera_footprint_m(camera, self.model, board)
        self.assertTrue(np.allclose(apex * 1000, camera[:3, 3]))
        inverse = np.linalg.inv(board)
        for corner in ground * 1000:
            local = inverse @ np.r_[corner, 1.0]
            self.assertAlmostEqual(local[2], -1.0, places=6)   # 纸面上方 1 mm
        self.scene.update_actual(OBSERVATION)
        rays, fill = self.scene.camera
        self.assertEqual(np.asarray(rays.points).shape, (8, 2, 3))
        self.assertLessEqual(fill.opacity, 0.15)
        self.assertTrue(np.allclose(np.asarray(fill.vertices), ground, atol=1e-6))

    def test_observation_markers_hidden_by_default(self):
        self.scene.set_observation_poses([("观察位1", OBSERVATION)])
        self.assertTrue(self.scene.observation_handles)
        self.assertFalse(any(handle.visible for handle in self.scene.observation_handles))
        self.scene.set_layer("observation", True)
        self.assertTrue(all(handle.visible for handle in self.scene.observation_handles))
        self.scene.set_layer("observation", False)

    def test_board_paper_texture_without_opencv(self):
        real_import = builtins.__import__

        def no_cv2(name, *args, **kwargs):
            if name == "cv2":
                raise ImportError("cv2 not bundled")
            return real_import(name, *args, **kwargs)

        with mock.patch.dict(sys.modules, {"cv2": None}), \
                mock.patch.object(builtins, "__import__", no_cv2):
            texture = self.scene_module.board_texture(self.scene.cal["board"])
        self.assertIsNotNone(texture)
        self.assertEqual(texture.dtype, np.uint8)
        self.assertEqual(texture.shape[2], 3)
        self.assertTrue(any(handle.name == "/board/paper" for handle in self.scene.board_handles))

    def test_held_cube_hides_target_and_drops_onto_paper(self):
        scene = self.scene
        scene.show_target((300.0, 10.0, -4.0), "GREEN")
        self.assertTrue(scene.target_cube.visible)
        scene.show_held_cube(scene.gripper_pose_mm(OBSERVATION), "GREEN")
        self.assertTrue(scene.held_cube.visible)
        self.assertFalse(scene.target_cube.visible)
        scene.show_target((300.0, 10.0, -4.0), "GREEN")    # 规划刷新也不能把原位方块画回来
        self.assertFalse(scene.target_cube.visible)
        # 放到纸面外（10-15 放置位约高出桌面 198 mm）：不画悬空方块。
        self.assertIsNone(scene.released_cube_pose_mm((75.3, -29.4, 136.6, .6, -1.6, 8.08)))
        # 纸面上方松爪：竖直落到纸面，方块中心离纸 12.5 mm。
        over_paper = (0.334, 45.107, 72.977, 2.742, 10.0, 0.0)
        pose = scene.released_cube_pose_mm(over_paper)
        local = np.linalg.inv(scene.cal["T_base_board"]) @ pose[:, 3]
        self.assertAlmostEqual(local[2], -12.5, places=6)
        scene.show_held_cube(None, None)
        self.assertFalse(scene.held_cube.visible)
        self.assertTrue(scene.target_cube.visible)
        scene.show_target(None, None)


@unittest.skipUnless(HAS_VISER, "需要 viser（工作台虚拟环境）")
class RenderLoopTests(unittest.TestCase):
    def test_interpolated_frames_need_no_serial_traffic(self):
        from workbench.app import WorkbenchApp

        link = RobotLink("SIM", serial_factory=SimulatedK230Serial, simulated=False,
                         autostart=False)
        app = WorkbenchApp(link, port=_free_port())
        try:
            sent = []
            original = app.scene.update_actual
            app.scene.update_actual = lambda joints, **kw: (sent.append(np.array(joints)),
                                                            original(joints, **kw))
            clock = [100.0]
            with mock.patch("workbench.app.time.monotonic", lambda: clock[0]):
                app._on_angles(tuple(RESTING), "task")
                clock[0] += 0.25
                moved = tuple(np.add(RESTING, (5, 0, 0, 0, 0, 0)))
                app._on_angles(moved, "task")
                busy = []
                for _ in range(40):
                    clock[0] += 1 / 60.0
                    busy.append(app._animate(1 / 60.0))
            self.assertFalse(link.cli.link.connected)      # 渲染全程没有打开/读写串口
            j1 = [frame[0] for frame in sent]
            self.assertGreaterEqual(len(set(np.round(j1, 3))), 12)   # 两次读数之间十几帧
            self.assertTrue(all(b >= a - 1e-9 for a, b in zip(j1, j1[1:])))
            self.assertLessEqual(max(j1), RESTING[0] + 5 + 1e-9)
            self.assertTrue(busy[0])
            self.assertFalse(busy[-1])                   # 到位后回落到空闲刷新率
        finally:
            app.stop()
            link.close()


if __name__ == "__main__":
    unittest.main()
