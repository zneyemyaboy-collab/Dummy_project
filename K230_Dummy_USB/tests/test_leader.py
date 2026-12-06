"""Star Arm 102-LD 主动臂：运动链、关节同步映射、读数线程，以及幽灵臂在 Dummy 未接时也能显示。"""

import json
import socket
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np

from workbench import leader as L
from workbench.app import WorkbenchApp
from workbench.ghost import GhostController
from workbench.link import RobotLink
from workbench.simulator import SimulatedK230Serial


class LeaderChainTests(unittest.TestCase):
    def test_zero_pose_matches_official_urdf(self):
        # 官方 ros2-humble star-arm-102.urdf 零位时各关节原点（mm）与转轴（Base 下），由 yourdfpy 求得
        frames = L.leader_frames_mm([0.0] * 6)
        expected = {1: ((0.1, 0.0, 90.4), (0, 1, 0)), 3: ((-12.9, 0.0, 116.7), (0, 1, 0)),
                    4: ((22.1, 0.0, 115.3), (0, 0, -1))}
        for index, (position, axis) in expected.items():
            np.testing.assert_allclose(frames[index][:3, 3], position, atol=0.1)
            np.testing.assert_allclose(frames[index][:3, :3] @ (0, 0, -1), axis, atol=1e-9)

    def test_end_point_is_the_handle_front_on_the_wrist_roll_axis(self):
        # 11-05 用户在骨架上指出：真正的末端是 link6 原点，转 J6 时它不动
        pose = [10.0, 20.0, -30.0, 15.0, 5.0, 40.0]
        points = L.leader_points_mm(pose)
        self.assertEqual(len(points), 8)            # Base + 6 个关节 + 末端
        np.testing.assert_allclose(points[-1], L.leader_frames_mm(pose)[-1][:3, 3])
        np.testing.assert_allclose(L.leader_points_mm(pose[:5] + [-60.0])[-1], points[-1], atol=1e-9)

    def test_config_signs_and_offsets(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "leader.json"
            path.write_text(json.dumps({"signs": [1, -1, 1, 1, -1, 1], "offsets_deg": [0, 90, 0, 0, 0, 0],
                                        "tip_mm": [1, 2, 3]}), encoding="utf-8")
            config = L.LeaderConfig.load(path)
        self.assertEqual(config.tip_mm, (1.0, 2.0, 3.0))
        np.testing.assert_allclose(config.joints_deg([10, 100, 20, 0, 5, 0]), [10, -10, 20, 0, -5, 0])
        defaults = L.LeaderConfig.load(Path("no/such/file.json"))
        self.assertEqual(defaults.signs, (1.0,) * 6)
        self.assertEqual(defaults.tip_mm, L.LEADER_TIP_MM)
        self.assertEqual(config.gripper_open(30.0), 0.5)
        self.assertEqual(config.gripper_open(-5.0), 0.0)
        self.assertEqual(config.gripper_open(200.0), 1.0)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "fast_grip.json"
            path.write_text(json.dumps({"gripper_gain": 4.5, "gripper_offset_deg": 2.0}), encoding="utf-8")
            fast = L.LeaderConfig.load(path)
        self.assertEqual(fast.gripper_open(1.5), 0.0)
        self.assertAlmostEqual(fast.gripper_open(12.0), 0.5)
        self.assertEqual(fast.gripper_open(22.0), 1.0)


# 11-05 实录：手柄前端朝下顶桌时的舵机角（一处伸得远、手腕扭 23°，一处靠近底座、手腕扭 48°）
TABLE_TOUCH_DEG = ((-0.6, 158.0, -154.1, 86.6, -2.1, 23.1), (5.0, 114.6, -77.3, 50.3, 0.0, 48.2))
BOARD = np.asarray(json.loads((Path(__file__).resolve().parents[1] / "calibration_data" / "results" /
                               "vision_calibration_active.json").read_text(encoding="utf-8"))["T_base_board"], float)


class LeaderStatusTests(unittest.TestCase):
    def status(self, config=None):
        app = SimpleNamespace(leader_mapper=L.JointMapper(config or L.LeaderConfig()), leader_following=True, _tele=None,
                              _leader_result=L.MappingResult((1.6, -2.5, 111.4, -0.3, 61.1, 1.7), True, "跟随中"))
        sample = L.LeaderSample(10.0, (0.0,) * 6, 0.0, 30.0)
        return WorkbenchApp._leader_status(app, SimpleNamespace(port="COM5", error=None), sample, 10.0)

    def test_status_shows_target_joints_while_following(self):
        # 现场靠这一行核对“复位后关节回到原值”：跟随时滑块不逐帧更新
        self.assertIn("目标关节 2 -2 111 -0 61 2", self.status())

    def test_end_point_is_only_shown_when_the_config_overrides_it(self):
        self.assertNotIn("末端", self.status())
        self.assertIn("末端 (1.0, 2.0, 3.0)", self.status(L.LeaderConfig(tip_mm=(1.0, 2.0, 3.0))))


class LeaderPanelFlowTests(unittest.TestCase):
    """真实的 WorkbenchApp 走完连接后的面板流程：_step_leader 平时被 _guarded 包着，出错只记日志、面板停在旧文字，
    这里直接调用，异常会让测试失败。"""

    def setUp(self):
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        # 不开读线程，也一定要 close：残留的读线程遇到后面测试 mock 掉 time.sleep 会空转，把整轮测试拖死
        link = RobotLink("SIM", serial_factory=SimulatedK230Serial, simulated=True, autostart=False)
        self.addCleanup(link.close)
        self.app = WorkbenchApp(link, port=port)
        self.addCleanup(self.app.stop)
        self.app.leader_mapper.config = L.LeaderConfig()      # 不受本机标定文件影响
        self.app._save_leader_record = mock.Mock(return_value="record.json")
        self.app._notify = mock.Mock()
        self.app.leader = L.SimulatedLeader()
        self.app.leader.start()

    @staticmethod
    def press(handler, label):
        handler(SimpleNamespace(target=SimpleNamespace(value=label), client=None))

    def panel(self):
        self.app._leader_status_at = 0.0
        self.app._step_leader()
        return self.app.leader_md.content

    def test_status_is_written_before_following(self):
        text = self.panel()
        self.assertIn("读数 60 Hz", text)
        self.assertIn("未跟随", text)

    def test_following_shows_target_joints(self):
        self.press(self.app._on_leader_follow, "开始跟随")
        deadline = time.monotonic() + 2.0
        while self.app._leader_result is None and time.monotonic() < deadline:
            time.sleep(0.01)
        text = self.panel()
        self.assertIn("目标关节", text)
        self.assertNotIn("未跟随", text)
        self.press(self.app._on_leader_follow, "停止跟随")
        self.assertFalse(self.app.leader_following)
        self.assertEqual(self.app._save_leader_record.call_args[0][0], "follow")
        self.assertIn("未跟随", self.panel())


class JointSyncTests(unittest.TestCase):
    """11-05 用户：按末端跟时 Dummy 不惜一切调整自身位姿，姿势同步不了。"""

    def setUp(self):
        self.mapper = L.JointMapper(board_mm=BOARD)
        self.t = 0.0

    def settle(self, servo, start=L.FOLLOW_START_DEG, frames=120):
        self.mapper.engage(servo, start, self.t)
        result = None
        for _ in range(frames):
            self.t += 0.05
            result = self.mapper.update(servo, self.t)
        return result

    @staticmethod
    def height(joints, board=BOARD):
        tip = L.dummy_tip_pose_mm(joints)[:3, 3]
        return tip[2] - L.table_z_mm(board, tip[0], tip[1])

    @staticmethod
    def pitches(frames, shoulder, elbow, wrist):
        """大臂、前臂的俯仰角（度，从竖直向上算）。"""
        upper, fore = frames[elbow][:3, 3] - frames[shoulder][:3, 3], frames[wrist][:3, 3] - frames[elbow][:3, 3]
        return np.degrees(np.arctan2(upper[0], upper[2])), np.degrees(np.arctan2(fore[0], fore[2]))

    def test_upper_arm_and_forearm_stay_within_six_degrees_of_the_leader(self):
        for j2, j3 in ((60.0, -100.0), (90.0, -90.0), (120.0, -120.0), (134.0, -140.0), (100.0, -50.0)):
            servo = [0.0, j2, j3, 30.0, 0.0, 0.0]
            joints, limited = L.synced_joints_deg(servo)
            self.assertEqual(limited, [])
            leader = self.pitches(L.leader_frames_mm(servo), 1, 2, 3)
            dummy = self.pitches(L.robot_model.link_frames_mm(joints), 1, 2, 4)
            np.testing.assert_allclose(dummy, leader, atol=6.0)

    def test_gripper_pitch_equals_handle_pitch_even_at_a_joint_limit(self):
        for servo in ([0.0, 134.0, -140.0, 97.0, 0.0, 0.0], [0.0, 158.0, -170.0, 95.0, 0.0, 0.0],
                      [0.0, 10.0, -5.0, 60.0, 0.0, 0.0]):
            joints = L.synced_joints_deg(servo)[0]
            np.testing.assert_allclose(L.dummy_tip_pose_mm(joints)[:3, 2], L.leader_frames_mm(servo)[-1][:3, 2], atol=1e-6)

    def test_turning_one_leader_joint_turns_its_dummy_joint_the_same_way_in_the_world(self):
        base = np.array([0.0, 134.0, -140.0, 97.0, 0.0, 0.0])
        q0 = L.synced_joints_deg(base)[0]
        for index, dummy_joint in ((0, 0), (5, 5)):
            turned = base.copy()
            turned[index] += 20.0
            q1 = L.synced_joints_deg(turned)[0]
            self.assertAlmostEqual(q1[dummy_joint] - q0[dummy_joint], -20.0)
        yawed = base.copy()
        yawed[4] += 20.0                                  # 手柄朝下时腕偏转 = Dummy 前臂滚转，夹爪朝同一侧摆
        leader_axis = L.leader_frames_mm(yawed)[-1][:3, 2]
        dummy_axis = L.dummy_tip_pose_mm(L.synced_joints_deg(yawed)[0])[:3, 2]
        self.assertGreater(leader_axis @ dummy_axis, np.cos(np.radians(10.0)))
        self.assertGreater(leader_axis[1] * dummy_axis[1], 0.0)

    def test_yawing_the_handle_swings_the_gripper_the_same_way_with_the_wrist_up_or_down(self):
        # 主动臂 J4 取 34（夹爪下压）、−30（上翘）、−50（上翘更多）；11-05 实录里上翘的姿势方向是反的
        for pitch in (34.0, -30.0, -50.0):
            for yaw in (-15.0, 0.0, 15.0):
                base = np.array([0.0, 95.0, -103.0, pitch, yaw, 0.0])
                turned = base + [0.0, 0.0, 0.0, 0.0, 2.0, 0.0]
                handle = L.leader_frames_mm(turned)[-1][:3, 2] - L.leader_frames_mm(base)[-1][:3, 2]
                gripper = (L.dummy_tip_pose_mm(L.synced_joints_deg(turned)[0])[:3, 2]
                           - L.dummy_tip_pose_mm(L.synced_joints_deg(base)[0])[:3, 2])
                self.assertGreater(handle @ gripper, 0.0, (pitch, yaw))

    def test_wrist_roll_fades_through_a_straight_wrist_without_a_jump(self):
        servo = np.array([0.0, 95.0, -103.0, 0.0, 20.0, 0.0])
        roll = []
        for j4 in np.arange(-20.0, 40.0, .5):
            servo[3] = j4
            joints = L.synced_joints_deg(servo)[0]
            roll.append((joints[4], joints[3]))
        roll = np.array(roll)
        self.assertLess(np.abs(np.diff(roll[:, 1])).max(), 20.0 / L.WRIST_FLIP_DEG * .5 + 1e-9)
        straight = np.argmin(np.abs(roll[:, 0]))
        self.assertAlmostEqual(roll[straight, 1], 0.0, delta=1.5)
        self.assertEqual(np.sign(roll[0, 1]), -np.sign(roll[-1, 1]))

    def test_folded_leader_gives_the_dummy_rest_pose_with_the_gripper_level(self):
        result = self.settle([0.0] * 6)
        np.testing.assert_allclose(result.joints, (0.0, -75.0, 180.0, 0.0, -15.0, 0.0), atol=1e-6)
        self.assertIn(L.LIMIT_NOTE, result.reason)

    def test_handle_front_on_the_table_puts_the_gripper_down_on_the_table(self):
        for servo in TABLE_TOUCH_DEG:
            result = self.settle(servo)
            self.assertGreater(-L.dummy_tip_pose_mm(result.joints)[2, 2], np.cos(np.radians(12.0)))
            self.assertLess(abs(self.height(result.joints)), L.TABLE_NOISE_MM)

    def test_pressing_below_the_table_lifts_the_shoulder_and_keeps_the_gripper_direction(self):
        servo = np.array([0.0, 170.0, -170.0, 90.0, 0.0, 0.0])     # 伸得比 Dummy 远：J3 到限位，指尖压到桌面以下
        wanted = L.synced_joints_deg(servo)[0]
        self.assertLess(self.height(wanted), -5.0)
        lifted, pressed = self.mapper._lifted_to_table(wanted)
        self.assertAlmostEqual(pressed, -self.height(wanted))
        self.assertAlmostEqual(self.height(lifted), 0.0, delta=0.5)
        self.assertLess(lifted[1], wanted[1])
        np.testing.assert_allclose(L.dummy_tip_pose_mm(lifted)[:3, 2], L.dummy_tip_pose_mm(wanted)[:3, 2], atol=1e-6)

    def test_same_leader_pose_gives_the_same_joints_whatever_came_before(self):
        rng = np.random.default_rng(5)
        home = np.array([0.0, 134.0, -140.0, 97.0, 0.0, 0.0])
        first = np.asarray(self.settle(home).joints)
        for _ in range(30):
            self.t += 0.033
            self.mapper.update(rng.uniform(-150.0, 150.0, 6), self.t)
        for _ in range(200):
            self.t += 0.05
            result = self.mapper.update(home, self.t)
        np.testing.assert_allclose(result.joints, first, atol=1e-9)

    def test_joints_stay_within_limits_and_speed_is_limited(self):
        rng = np.random.default_rng(9)
        limits = np.asarray(L.JOINT_LIMITS_DEG, float)
        self.mapper.engage([0.0] * 6, L.FOLLOW_START_DEG, 0.0)
        previous = np.asarray(L.FOLLOW_START_DEG)
        for k in range(1, 300):
            result = self.mapper.update(rng.uniform(-270.0, 270.0, 6), 0.02 * k)
            joints = np.asarray(result.joints)
            self.assertTrue(np.all(joints >= limits[:, 0] - 1e-6) and np.all(joints <= limits[:, 1] + 1e-6))
            self.assertLessEqual(np.abs(joints - previous).max(), L.MAX_JOINT_SPEED_DEG_S * 0.02 + 1e-6)
            previous = joints

    def test_starting_from_the_rest_pose_is_speed_limited_and_says_so(self):
        rest = (0.0, -75.0, 180.0, 0.0, 0.0, 0.0)
        self.mapper.engage(L.SimulatedLeader.BASE_DEG, rest, 0.0)
        result = self.mapper.update(L.SimulatedLeader.BASE_DEG, 0.02)    # 20 ms 内要转几十度
        self.assertLessEqual(np.abs(np.asarray(result.joints) - rest).max(), L.MAX_JOINT_SPEED_DEG_S * 0.02 + 1e-9)
        self.assertIn("限幅", result.reason)

    def test_simulated_leader_is_followed_without_gaps(self):
        sim = L.SimulatedLeader(clock=lambda: 0.0)
        self.settle(sim.servo_at(0.0))
        results = [self.mapper.update(sim.servo_at(k / 30.0), self.t + k / 30.0) for k in range(1, 241)]
        self.assertTrue(all(result.ok for result in results), {r.reason for r in results})

    def test_not_following_gives_no_joints(self):
        self.assertIsNone(self.mapper.update([0.0] * 6, 1.0).joints)


class _Info:
    def __init__(self, angle):
        self.angle_monitor = angle


class _Manager:
    created = []

    def __init__(self, uart):
        self.calls = []
        self.servos = {i: _Info(10.0 * i) for i in range(7)}
        self.missing = set()
        _Manager.created.append(self)

    def stop_on_control_mode(self, *args):
        self.calls.append(("unload",) + args)

    def reset_multi_turn_angle(self, servo_id):
        self.calls.append(("reset", servo_id))

    def send_sync_servo_monitor(self, ids, realtime=False):
        return {i: _Info(0.0) if i in self.missing else self.servos[i] for i in ids}


class _Uart:
    def __init__(self, **kwargs):
        self.kwargs = kwargs
        self.closed = False

    def close(self):
        self.closed = True


class LeaderReaderTests(unittest.TestCase):
    def wait_for(self, predicate):
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(0.01)
        return False

    def test_reader_unloads_then_streams_angles(self):
        uarts = []
        reader = L.LeaderReader("COM_TEST", serial_factory=lambda **kw: uarts.append(_Uart(**kw)) or uarts[-1],
                                manager_factory=_Manager)
        reader.start()
        try:
            manager = _Manager.created[-1]
            self.assertEqual(manager.calls, [("unload", 0xff, 0x10, 0x00), ("reset", 0xff)])
            self.assertEqual(uarts[0].kwargs["baudrate"], 1_000_000)
            self.assertTrue(self.wait_for(lambda: reader.latest() is not None))
            sample = reader.latest()
            self.assertEqual(sample.servo_deg, (0.0, 10.0, 20.0, 30.0, 40.0, 50.0))
            self.assertEqual(sample.gripper_deg, 60.0)
            manager.missing = {3}
            self.assertTrue(self.wait_for(lambda: reader.error is not None))
            self.assertIn("3", reader.error)
        finally:
            reader.stop()
        self.assertTrue(uarts[0].closed)


class GhostWithoutFeedbackTests(unittest.TestCase):
    def test_manual_target_shows_when_dummy_is_offline(self):
        ghost = GhostController()
        ghost.set_manual(L.FOLLOW_START_DEG, "主动臂跟随（只显示，未发送）")
        view = ghost.step(0.0, None)
        self.assertTrue(view.visible)
        self.assertEqual(view.label, "主动臂跟随（只显示，未发送）")
        np.testing.assert_allclose(view.joints, L.FOLLOW_START_DEG)
        ghost.set_manual(L.FOLLOW_START_DEG)
        self.assertEqual(ghost.step(0.1, None).label, "手动目标（未发送）")


if __name__ == "__main__":
    unittest.main()
