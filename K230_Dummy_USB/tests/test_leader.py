"""Star Arm 102-LD 主动臂：运动链、末端位姿映射（绝对）、读数线程，以及幽灵臂在 Dummy 未接时也能显示。"""

import json
import socket
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np
from scipy.spatial.transform import Rotation

from workbench import leader as L
from workbench.app import WorkbenchApp
from workbench.ghost import GhostController
from workbench.link import RobotLink
from workbench.simulator import SimulatedK230Serial


def rotation_between(a, b):
    """两个 4x4 位姿的姿态差（度）。"""
    return np.degrees(np.linalg.norm(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).as_rotvec()))


class LeaderChainTests(unittest.TestCase):
    def test_zero_pose_matches_official_urdf(self):
        # 官方 ros2-humble star-arm-102.urdf 零位时各关节原点（mm）与转轴（Base 下），由 yourdfpy 求得
        frames = L.leader_frames_mm([0.0] * 6)
        expected = {1: ((0.1, 0.0, 90.4), (0, 1, 0)), 3: ((-12.9, 0.0, 116.7), (0, 1, 0)),
                    4: ((22.1, 0.0, 115.3), (0, 0, -1))}
        for index, (position, axis) in expected.items():
            np.testing.assert_allclose(frames[index][:3, 3], position, atol=0.1)
            np.testing.assert_allclose(frames[index][:3, :3] @ (0, 0, -1), axis, atol=1e-9)

    def test_end_point_is_the_trigger_tip(self):
        # 10-29 用户指正：末端是扳手末端，零位时在腕滚转关节（link6 原点）正下方约 76 mm
        frames = L.leader_frames_mm([0.0] * 6)
        tip = L.leader_pose_mm([0.0] * 6)[:3, 3]
        np.testing.assert_allclose(tip - frames[-1][:3, 3], (-2.7, 4.2, -75.6), atol=0.05)
        points = L.leader_points_mm([10.0, 20.0, -30.0, 15.0, 5.0, 40.0])
        np.testing.assert_allclose(points[-1], L.leader_pose_mm([10.0, 20.0, -30.0, 15.0, 5.0, 40.0])[:3, 3])
        self.assertEqual(len(points), 8)            # Base + 6 个关节 + 扳手末端

    def test_config_signs_and_offsets(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "leader.json"
            path.write_text(json.dumps({"signs": [1, -1, 1, 1, -1, 1],
                                        "offsets_deg": [0, 90, 0, 0, 0, 0]}), encoding="utf-8")
            config = L.LeaderConfig.load(path)
        np.testing.assert_allclose(config.joints_deg([10, 100, 20, 0, 5, 0]), [10, -10, 20, 0, -5, 0])
        self.assertEqual(L.LeaderConfig.load(Path("no/such/file.json")).signs, (1.0,) * 6)
        self.assertEqual(config.gripper_open(30.0), 0.5)
        self.assertEqual(config.gripper_open(-5.0), 0.0)
        self.assertEqual(config.gripper_open(200.0), 1.0)


class PivotCalibrationTests(unittest.TestCase):
    """10-29 第三次试玩：网格上认不准扳手末端（两次都被用户指出点错），改成实物枢轴标定。"""

    TIP = np.array([12.0, 95.0, -30.0])
    POINT = np.array([200.0, 10.0, 0.0])

    def frames(self, count=200, noise_mm=0.3, degrees=30.0, axes=(1.0, 1.0, 1.0), seed=3):
        """link6 位姿：末端 TIP 始终顶在 POINT，手柄绕它转。"""
        rng = np.random.default_rng(seed)
        result = []
        for _ in range(count):
            rotvec = np.radians(rng.uniform(-degrees, degrees, 3)) * axes
            frame = np.eye(4)
            frame[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
            frame[:3, 3] = self.POINT - frame[:3, :3] @ self.TIP + rng.normal(0.0, noise_mm, 3)
            result.append(frame)
        return result

    def test_recovers_the_tip_and_the_touched_point(self):
        result = L.solve_pivot(self.frames())
        self.assertTrue(result.ok, result.reason)
        np.testing.assert_allclose(result.tip_mm, self.TIP, atol=0.5)
        np.testing.assert_allclose(result.pivot_mm, self.POINT, atol=0.5)
        self.assertLess(result.rms_mm, 1.0)
        self.assertEqual(result.reason, "")

    def test_frames_before_the_hand_settled_are_dropped(self):
        frames = self.frames()
        for frame in frames[:25]:                         # 开头手还没放稳：末端离顶点几厘米
            frame[:3, 3] += (30.0, -20.0, 40.0)
        result = L.solve_pivot(frames)
        self.assertTrue(result.ok, result.reason)
        np.testing.assert_allclose(result.tip_mm, self.TIP, atol=0.5)
        self.assertEqual(result.kept, 175)

    def test_turning_about_one_axis_is_rejected(self):
        # 只绕一根轴转时末端沿这根轴的分量解不出来，残差却很小：不能因为残差小就保存
        result = L.solve_pivot(self.frames(axes=(0.0, 1.0, 0.0)))
        self.assertFalse(result.ok)
        self.assertIn("幅度", result.reason)

    def test_slipping_tip_is_rejected(self):
        frames = self.frames()
        for index, frame in enumerate(frames):            # 末端一路滑了 6 cm
            frame[:3, 3] += (60.0 * index / len(frames), 0.0, 0.0)
        self.assertFalse(L.solve_pivot(frames).ok)

    def test_too_few_frames_and_moving_trigger_are_rejected(self):
        self.assertIn("帧", L.solve_pivot(self.frames(count=20)).reason)
        self.assertIn("扳手", L.solve_pivot(self.frames(), trigger_span_deg=20.0).reason)

    def test_point_off_the_table_is_only_a_warning(self):
        self.POINT = np.array([200.0, 10.0, 40.0])
        result = L.solve_pivot(self.frames())
        self.assertTrue(result.ok)
        self.assertIn("40 mm", result.reason)

    def test_recorder_waits_then_records_and_stops(self):
        recorder = L.PivotRecorder(L.LeaderConfig(), 100.0)
        self.assertEqual(recorder.phase(100.0)[0], "prepare")
        recorder.add([0.0] * 6, 0.0, 101.0)
        self.assertEqual(recorder.frames, [])             # 准备时间内不记
        start = 100.0 + L.PIVOT_PREPARE_S
        recorder.add([0.0] * 6, 0.0, start + 0.1)
        recorder.add([0.0, 0.0, 0.0, 0.0, 0.0, 0.1], 0.0, start + 0.2)    # 几乎没动：不多记
        recorder.add([0.0, 0.0, 0.0, 0.0, 0.0, 5.0], 40.0, start + 0.3)
        self.assertEqual(len(recorder.frames), 2)
        self.assertEqual(recorder.phase(start + L.PIVOT_RECORD_S + 0.1)[0], "done")
        recorder.add([0.0, 0.0, 0.0, 0.0, 0.0, 30.0], 0.0, start + L.PIVOT_RECORD_S + 0.1)
        self.assertEqual(len(recorder.frames), 2)         # 时间到后不再记
        self.assertFalse(recorder.solve().ok)

    def test_saved_tip_is_loaded_and_used_by_the_mapping(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "sub" / "leader.json"
            L.save_tip_mm((1.234, 2.0, 3.0), path)
            data = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(data["tip_mm"], [1.23, 2.0, 3.0])
            data["signs"] = [1, -1, 1, 1, 1, 1]
            path.write_text(json.dumps(data), encoding="utf-8")
            L.save_tip_mm((5.0, 90.0, 0.0), path)         # 其他字段保留
            config = L.LeaderConfig.load(path)
            self.assertEqual(config.tip_mm, (5.0, 90.0, 0.0))
            self.assertEqual(config.signs[1], -1.0)
            L.save_tip_mm(None, path)
            self.assertEqual(L.LeaderConfig.load(path).tip_mm, L.LEADER_TIP_MM)
            self.assertTrue(path.is_file())               # 还有 signs：文件留着
            only_tip = Path(tmp) / "only_tip.json"
            L.save_tip_mm((1.0, 2.0, 3.0), only_tip)
            L.save_tip_mm(None, only_tip)
            self.assertFalse(only_tip.exists())           # 只有末端：恢复默认后不留空配置
            L.save_tip_mm(None, only_tip)                 # 本来就没有文件也不出错
            self.assertFalse(only_tip.exists())
        mapper = L.CartesianMapper(L.LeaderConfig(tip_mm=(0.0, 0.0, 0.0)))
        expected = L.leader_frames_mm([10.0, 40.0, -30.0, 5.0, 0.0, 0.0])[-1][:3, 3]
        target = mapper.target_pose_mm([10.0, 40.0, -30.0, 5.0, 0.0, 0.0])
        np.testing.assert_allclose(target[:2, 3], expected[:2], atol=1e-9)
        self.assertEqual(len(L.leader_points_mm([0.0] * 6, (0.0, 0.0, 0.0))), 8)


BOARD = np.asarray(json.loads((Path(__file__).resolve().parents[1] / "calibration_data" / "results" /
                               "vision_calibration_active.json").read_text(encoding="utf-8"))["T_base_board"], float)


class PivotPanelTests(unittest.TestCase):
    """工作台收尾：模拟主动臂不会绕定点转，浏览器里走不到标定通过的路径，这里直接测。"""

    def stub(self, result):
        logs = []
        self.records = []
        recorder = SimpleNamespace(solve=lambda: result, config=L.LeaderConfig(), raw=[{"t": 1.0}])
        return SimpleNamespace(leader_mapper=L.CartesianMapper(), _leader_pivot=recorder,
                               _leader_pivot_note="", _leader_result=None, leader_following=False,
                               _save_leader_record=lambda *args: self.records.append(args),
                               link=SimpleNamespace(logs=SimpleNamespace(add=lambda *args: logs.append(args)))), logs

    def test_passing_calibration_is_saved_applied_and_shown(self):
        result = L.PivotResult(True, "顶点比主动臂 Base 平面高 40 mm：确认顶的是桌面", (12.345, 95.0, -30.0),
                               (200.0, 0.0, 40.0), 1.26, 200, 180, 20.0)
        app, logs = self.stub(result)
        with mock.patch.object(L, "save_tip_mm") as save:
            WorkbenchApp._finish_leader_pivot(app)
        save.assert_called_once_with((12.35, 95.0, -30.0))
        self.assertEqual(app.leader_mapper.config.tip_mm, (12.35, 95.0, -30.0))
        self.assertIsNone(app._leader_pivot)
        self.assertIn("残差 1.3 mm", app._leader_pivot_note)
        self.assertIn("180 / 200", app._leader_pivot_note)
        self.assertIn("确认顶的是桌面", app._leader_pivot_note)
        self.assertEqual(logs[0][1], "info")
        sample = L.LeaderSample(10.0, (0.0,) * 6, 0.0, 30.0)
        text = WorkbenchApp._leader_status(app, SimpleNamespace(port="COM5", error=None), sample, 10.0)
        self.assertIn("末端 (12.3", text)
        self.assertNotIn("未标定", text)

    def test_status_shows_target_joints_while_following(self):
        # 现场靠这一行核对“复位后关节回到原值”：跟随时滑块不逐帧更新
        app, _ = self.stub(L.PivotResult(False, ""))
        app._leader_pivot, app.leader_following = None, True
        app._leader_result = L.MappingResult((1.6, -2.5, 111.4, -0.3, 61.1, 1.7), True, "跟随中")
        sample = L.LeaderSample(10.0, (0.0,) * 6, 0.0, 30.0)
        text = WorkbenchApp._leader_status(app, SimpleNamespace(port="COM5", error=None), sample, 10.0)
        self.assertIn("目标关节 2 -2 111 -0 61 2", text)
        self.assertIn("默认值，未标定", text)

    def test_failed_calibration_keeps_the_old_tip(self):
        app, logs = self.stub(L.PivotResult(False, "转动幅度不够", samples=80))
        with mock.patch.object(L, "save_tip_mm") as save:
            WorkbenchApp._finish_leader_pivot(app)
        save.assert_not_called()
        self.assertEqual(app.leader_mapper.config.tip_mm, L.LEADER_TIP_MM)
        self.assertIn("未通过", app._leader_pivot_note)
        self.assertEqual(logs[0][1], "warning")
        kind, meta, frames = self.records[0]              # 失败也留原始数据，离线重算不用再去现场
        self.assertEqual((kind, frames), ("pivot", [{"t": 1.0}]))
        self.assertFalse(meta["result"]["ok"])
        json.dumps(meta)

    def test_save_failure_keeps_the_old_tip(self):
        app, _ = self.stub(L.PivotResult(True, "", (1.0, 90.0, 0.0), (0.0, 0.0, 0.0), 1.0, 100, 100, 20.0))
        with mock.patch.object(L, "save_tip_mm", side_effect=OSError("只读")):
            WorkbenchApp._finish_leader_pivot(app)
        self.assertEqual(app.leader_mapper.config.tip_mm, L.LEADER_TIP_MM)
        self.assertIn("保存失败", app._leader_pivot_note)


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
        self.assertIn("默认值，未标定", text)

    def test_following_shows_target_joints_and_blocks_calibration(self):
        self.press(self.app._on_leader_follow, "开始跟随")
        deadline = time.monotonic() + 2.0
        while self.app._leader_result is None and time.monotonic() < deadline:
            time.sleep(0.01)
        text = self.panel()
        self.assertIn("目标关节", text)
        self.assertNotIn("未跟随", text)
        self.press(self.app._on_leader_pivot, "枢轴标定")
        self.assertIsNone(self.app._leader_pivot)
        self.assertIn("无法标定", self.app._notify.call_args[0])
        self.press(self.app._on_leader_follow, "停止跟随")
        self.assertFalse(self.app.leader_following)
        self.assertEqual(self.app._save_leader_record.call_args[0][0], "follow")
        self.assertIn("未跟随", self.panel())

    def test_calibration_counts_down_records_and_reports_without_changing_the_tip(self):
        self.press(self.app._on_leader_pivot, "枢轴标定")
        self.assertIn("3 秒后开始", self.panel())
        self.press(self.app._on_leader_follow, "开始跟随")     # 标定中不能开始跟随
        self.assertFalse(self.app.leader_following)
        recorder = self.app._leader_pivot
        recorder.began -= L.PIVOT_PREPARE_S
        self.assertIn("采集中", self.panel())
        time.sleep(0.02)
        self.panel()
        self.assertGreater(len(recorder.raw), 0)
        recorder.began -= L.PIVOT_RECORD_S
        text = self.panel()                                   # 模拟主动臂不绕定点转：必须判失败
        self.assertIsNone(self.app._leader_pivot)
        self.assertIn("未通过", text)
        self.assertEqual(self.app.leader_mapper.config.tip_mm, L.LEADER_TIP_MM)
        kind, meta, frames = self.app._save_leader_record.call_args[0]
        self.assertEqual(kind, "pivot")
        self.assertEqual(len(frames), len(recorder.raw))
        json.dumps(meta)

    def test_cancel_and_restore(self):
        self.press(self.app._on_leader_pivot, "枢轴标定")
        self.press(self.app._on_leader_pivot, "取消")
        self.assertIsNone(self.app._leader_pivot)
        self.assertIn("已取消", self.panel())
        self.app.leader_mapper.config = L.LeaderConfig(tip_mm=(1.0, 90.0, 0.0))
        self.assertNotIn("未标定", self.panel())
        with mock.patch.object(L, "save_tip_mm") as save:
            self.press(self.app._on_leader_pivot, "恢复默认")
        save.assert_called_once_with(None)
        self.assertIn("默认值，未标定", self.panel())


class DummyIkTests(unittest.TestCase):
    """解析逆解与选解。10-29 第三次试玩：主动臂复位后 J5 等关节回不到原值。"""

    LIMITS = np.asarray(L.JOINT_LIMITS_DEG, float)

    def test_every_solution_reaches_the_target_and_the_original_is_among_them(self):
        rng = np.random.default_rng(0)
        for _ in range(300):
            q = rng.uniform(self.LIMITS[:, 0], self.LIMITS[:, 1])
            q[5] = rng.uniform(-179.0, 179.0)
            target = L.dummy_tip_pose_mm(q)
            solutions = L.dummy_ik_solutions(target)
            self.assertTrue(any(np.abs(s - q).max() < 1e-6 for s in solutions), q)
            for solution in solutions:
                np.testing.assert_allclose(L.dummy_tip_pose_mm(solution), target, atol=1e-6)
                self.assertTrue(np.all(solution >= self.LIMITS[:, 0]) and np.all(solution <= self.LIMITS[:, 1]))

    def test_out_of_reach_has_no_solution(self):
        target = np.eye(4)
        target[:3, 3] = (900.0, 0.0, 100.0)
        self.assertEqual(L.dummy_ik_solutions(target), [])

    def test_solution_at_a_given_j1_keeps_the_orientation_and_reports_the_gap(self):
        q = np.array([10.0, -5.0, 110.0, 20.0, 60.0, 30.0])
        target = L.dummy_tip_pose_mm(q)
        same, gap = L.dummy_ik_at_j1(target, 10.0, q)
        np.testing.assert_allclose(same, q, atol=1e-6)
        self.assertAlmostEqual(gap, 0.0, places=6)
        joints, gap = L.dummy_ik_at_j1(target, 16.0, q)
        reached = L.dummy_tip_pose_mm(joints)
        self.assertAlmostEqual(joints[0], 16.0)
        self.assertLess(rotation_between(reached, target), 1e-6)
        self.assertAlmostEqual(np.linalg.norm(reached[:3, 3] - target[:3, 3]), gap, places=6)
        self.assertGreater(gap, 5.0)
        self.assertIsNone(L.dummy_ik_at_j1(target, 175.0, q))             # J1 超限位

    def test_wrist_flip_is_listed_and_the_normal_solution_is_chosen(self):
        q = np.array([10.0, -5.0, 110.0, 20.0, 60.0, 30.0])
        target = L.dummy_tip_pose_mm(q)
        solutions = L.dummy_ik_solutions(target)
        flipped = np.array([10.0, -5.0, 110.0, -160.0, -60.0, -150.0])
        self.assertTrue(any(np.abs(s - flipped).max() < 1e-6 for s in solutions))
        np.testing.assert_allclose(L.choose_solution(solutions, target), q, atol=1e-6)

    def test_solution_is_kept_inside_the_band_and_replaced_outside_it(self):
        # J4 = 100°：不算正常解，但当前就在这一组时留着，不来回翻转；J4 = 140° 超出保留范围才换
        for j4, kept in ((100.0, True), (140.0, False)):
            q = np.array([0.0, -5.0, 110.0, j4, 60.0, 30.0])
            target = L.dummy_tip_pose_mm(q)
            chosen = L.choose_solution(L.dummy_ik_solutions(target), target, q)
            self.assertEqual(np.abs(chosen - q).max() < 1e-6, kept, chosen)
            self.assertLessEqual(abs(chosen[3]), L.BRANCH_KEEP_DEG)

    def test_j6_keeps_its_turn_near_180_and_drops_extra_turns(self):
        q = np.array([0.0, -5.0, 110.0, 0.0, 60.0, 170.0])
        target = L.dummy_tip_pose_mm(q)
        previous = q + (0, 0, 0, 0, 0, 25.0)              # 上一帧已在 195°：解是 −170°，不跳一圈
        target2 = L.dummy_tip_pose_mm(previous)
        self.assertAlmostEqual(L.choose_solution(L.dummy_ik_solutions(target2), target2, previous)[5], 195.0)
        wound = q + (0, 0, 0, 0, 0, 360.0)                # 多绕了一圈：回到 170°
        self.assertAlmostEqual(L.choose_solution(L.dummy_ik_solutions(target), target, wound)[5], 170.0)


class CartesianMapperTests(unittest.TestCase):
    """绝对映射：扳手末端 ↔ Dummy 指尖，两边桌面对齐（10-29 第二次试玩：贴不到桌面、两臂初始姿态不一致）。"""

    def setUp(self):
        self.leader0 = np.asarray(L.SimulatedLeader.BASE_DEG, float)
        self.mapper = L.CartesianMapper(board_mm=BOARD)
        self.t = 0.0

    def settle(self, servo, start=None, frames=80):
        """（可选先开始跟随）主动臂停在 servo，让目标臂按速度限幅走到位，返回最后一帧结果。"""
        if start is not None:
            self.mapper.engage(servo, start, self.t)
        result = None
        for _ in range(frames):
            self.t += 0.05
            result = self.mapper.update(servo, self.t)
        return result

    @staticmethod
    def height_above_table(joints, board=BOARD):
        tip = L.dummy_tip_pose_mm(joints)[:3, 3]
        return tip[2] - L.table_z_mm(board, tip[0], tip[1])

    def assert_within_limits(self, joints):
        limits = np.asarray(L.JOINT_LIMITS_DEG, float)
        self.assertTrue(np.all(np.asarray(joints) >= limits[:, 0] - 1e-6) and
                        np.all(np.asarray(joints) <= limits[:, 1] + 1e-6), joints)

    def test_follower_ends_in_the_same_pose_from_any_start(self):
        a = self.settle(self.leader0, L.FOLLOW_START_DEG)
        b = self.settle(self.leader0, (0.0, -75.0, 180.0, 0.0, 0.0, 0.0))     # 从休息位开始
        self.assertTrue(a.ok and b.ok, (a.reason, b.reason))
        np.testing.assert_allclose(a.joints, b.joints, atol=0.05)

    def test_fingertip_matches_trigger_tip_position_and_height_above_table(self):
        result = self.settle(self.leader0, L.FOLLOW_START_DEG)
        self.assertTrue(result.ok, result.reason)
        trigger = L.leader_pose_mm(self.leader0)[:3, 3]
        tip = L.dummy_tip_pose_mm(result.joints)[:3, 3]
        np.testing.assert_allclose(tip[:2], trigger[:2], atol=0.05)
        self.assertAlmostEqual(self.height_above_table(result.joints), trigger[2], delta=0.05)

    def test_trigger_on_the_table_puts_the_fingertips_on_the_table(self):
        from scipy.optimize import brentq

        for shoulder, wrist in ((50.0, 40.0), (70.0, 20.0)):
            elbow = brentq(lambda j3: L.leader_pose_mm([0, shoulder, j3, wrist, 0, 0])[2, 3], -150.0, 0.0)
            result = self.settle([0.0, shoulder, elbow, wrist, 0.0, 0.0], L.FOLLOW_START_DEG)
            self.assertNotIn("边界", result.reason)
            self.assertAlmostEqual(self.height_above_table(result.joints), 0.0, delta=0.05)

    def test_leader_zero_pose_points_the_gripper_down_with_j6_near_zero(self):
        result = self.settle([0.0] * 6, L.FOLLOW_START_DEG)
        self.assertTrue(result.ok, result.reason)
        np.testing.assert_allclose(L.dummy_tip_pose_mm(result.joints)[:3, 2], (0, 0, -1), atol=0.01)
        self.assertLess(abs(result.joints[5]), 5.0)
        self.assertAlmostEqual(np.linalg.det(L.LEADER_TO_TOOL), 1.0)

    def test_translation_is_one_to_one_and_scale_shrinks_reach_and_height(self):
        flat = L.CartesianMapper()                         # 水平桌面：位移直接可比
        self.mapper = flat
        before = self.settle(self.leader0, L.FOLLOW_START_DEG)
        moved = self.leader0.copy()
        moved[1] += 5.0
        after = self.settle(moved)
        self.assertTrue(after.ok, after.reason)
        np.testing.assert_allclose(
            L.dummy_tip_pose_mm(after.joints)[:3, 3] - L.dummy_tip_pose_mm(before.joints)[:3, 3],
            L.leader_pose_mm(moved)[:3, 3] - L.leader_pose_mm(self.leader0)[:3, 3], atol=0.05)
        flat.scale = 0.8
        scaled = self.settle(self.leader0)
        trigger = L.leader_pose_mm(self.leader0)[:3, 3]
        tip = L.dummy_tip_pose_mm(scaled.joints)[:3, 3]
        np.testing.assert_allclose(tip[:2], 0.8 * trigger[:2], atol=0.05)
        self.assertAlmostEqual(self.height_above_table(scaled.joints, None), 0.8 * trigger[2], delta=0.05)

    def test_wrist_roll_turns_and_moves_the_gripper_like_the_trigger_tip(self):
        self.mapper = L.CartesianMapper()
        before = self.settle(self.leader0, L.FOLLOW_START_DEG)
        rolled = self.leader0.copy()
        rolled[5] += 10.0                                 # 只转腕滚转：扳手末端绕转轴摆动
        after = self.settle(rolled)
        self.assertTrue(after.ok, after.reason)
        d0, d1 = L.dummy_tip_pose_mm(before.joints), L.dummy_tip_pose_mm(after.joints)
        l0, l1 = L.leader_pose_mm(self.leader0), L.leader_pose_mm(rolled)
        self.assertGreater(np.linalg.norm(l1[:3, 3] - l0[:3, 3]), 5.0)
        np.testing.assert_allclose(d1[:3, 3] - d0[:3, 3], l1[:3, 3] - l0[:3, 3], atol=0.05)
        self.assertAlmostEqual(rotation_between(d0, d1), 10.0, delta=0.2)
        self.assertLess(np.degrees(np.linalg.norm(Rotation.from_matrix(
            (l1[:3, :3] @ l0[:3, :3].T).T @ (d1[:3, :3] @ d0[:3, :3].T)).as_rotvec())), 0.2)

    def test_unreachable_target_moves_to_the_nearest_reachable_pose(self):
        # 10-29 实测：大位姿时目标臂原地卡住。现在够不到就贴着限位 / 边界继续跟，不停住
        before = self.settle(self.leader0, L.FOLLOW_START_DEG)
        self.mapper.scale = 1.5
        far = self.leader0.copy()
        far[0] += 60.0
        far[1] -= 40.0                                    # 底座转 60°、手臂伸远，× 1.5 远出 Dummy 臂展
        result = self.settle(far)
        self.assertFalse(result.ok)
        self.assertIn("边界", result.reason)
        self.assert_within_limits(result.joints)
        target = np.asarray(result.target_tip_mm)
        reached = L.dummy_tip_pose_mm(result.joints)[:3, 3]
        self.assertLess(np.linalg.norm(reached - target),
                        np.linalg.norm(L.dummy_tip_pose_mm(before.joints)[:3, 3] - target))

    def test_trigger_below_the_table_keeps_the_fingertips_on_the_table(self):
        low = self.leader0.copy()
        low[1] += 30.0                                    # 肩部前压 30°：扳手末端压到桌面以下约 10 mm
        self.assertLess(L.leader_pose_mm(low)[2, 3], -5.0)
        result = self.settle(low, L.FOLLOW_START_DEG)
        self.assertFalse(result.ok)
        self.assertIn("桌面", result.reason)
        self.assertGreaterEqual(self.height_above_table(result.joints), -1.0)
        self.assert_within_limits(result.joints)

    def test_following_recovers_after_leaving_the_workspace(self):
        # 原来的卡住：停住后目标越走越远，“别离上一帧太远”的惩罚把误差顶在门限上，回来也解不开
        home = self.settle(self.leader0, L.FOLLOW_START_DEG)
        far = self.leader0.copy()
        far[0] += 60.0
        far[1] -= 40.0
        self.mapper.scale = 1.5
        for k in list(range(11)) + list(range(10, -1, -1)):
            self.settle(self.leader0 + (far - self.leader0) * k / 10, frames=2)
        self.mapper.scale = 1.0
        back = self.settle(self.leader0)
        self.assertTrue(back.ok, back.reason)
        np.testing.assert_allclose(back.joints, home.joints, atol=0.5)

    def test_leader_reset_brings_every_joint_back_from_any_configuration(self):
        # 10-29 第三次试玩：主动臂复位后 J5 等关节回不到原值。不管 Dummy 这时处在手腕翻转、绕到底座背后
        # 还是 J6 多转一圈的构型，主动臂回到原位，关节就要回到原来的值
        for leader_pose in ([0.0] * 6, self.leader0):
            home = self.settle(leader_pose, L.FOLLOW_START_DEG)
            q = np.asarray(home.joints)
            target = self.mapper._clamped(self.mapper.target_pose_mm(leader_pose))[0]
            for solution in L.dummy_ik_solutions(target):
                self.mapper._solution = solution.copy()
                back = self.settle(leader_pose, frames=120)
                self.assertTrue(back.ok, back.reason)
                np.testing.assert_allclose(back.joints, q, atol=0.05)
            wound = q + (0, 0, 0, 0, 0, 360.0)
            self.mapper._solution = wound
            np.testing.assert_allclose(self.settle(leader_pose, frames=120).joints, q, atol=0.05)

    def test_same_leader_pose_gives_the_same_joints_after_a_long_walk(self):
        rng = np.random.default_rng(7)
        low, high = np.array([-100, 0, -150, -90, -60, -140.0]), np.array([100, 150, 0, 90, 60, 140.0])
        home = np.asarray(self.settle(self.leader0, L.FOLLOW_START_DEG).joints)
        current = self.leader0
        for point in [rng.uniform(low, high) for _ in range(6)] + [self.leader0]:
            for servo in np.linspace(current, point, int(np.abs(point - current).max() / 5.0) + 2)[1:]:
                self.t += 0.033
                self.mapper.update(servo, self.t)
            current = point
        np.testing.assert_allclose(self.settle(self.leader0, frames=120).joints, home, atol=0.05)

    def test_crossing_the_j1_axis_turns_j1_at_the_speed_limit_and_keeps_the_tip_close(self):
        # 10-29 实录 131.6 s：主动臂几乎不动，腕心擦过 J1 轴，J1 三帧内 23° → 65° → −22°，目标臂指尖甩出 80 mm 以上
        self.mapper = L.CartesianMapper()
        start = np.array([-3.0, 0.0, -20.0, -9.0, 0.0, 0.0])
        self.settle(start, L.FOLLOW_START_DEG)
        previous = self.mapper._solution[0]
        step = L.MAX_JOINT_SPEED_DEG_S * 0.033
        radii, lagged = [], 0
        for j3 in np.linspace(-20.0, -40.0, 120):
            servo = start + (0, 0, j3 + 20.0, 0, 0, 0)
            self.t += 0.033
            result = self.mapper.update(servo, self.t)
            self.assertLessEqual(abs(self.mapper._solution[0] - previous), step + 1e-9)
            previous = self.mapper._solution[0]
            wrist = L.robot_model.link_frames_mm(self.mapper._solution)[4][:3, 3]
            radii.append(np.hypot(wrist[0], wrist[1]))
            lagged += "J1 限速" in result.reason
            if result.ok:
                self.assertLess(result.position_error_mm, 40.0)
        self.assertLess(min(radii), 30.0)                  # 确实经过了奇异点附近
        self.assertGreater(lagged, 0)

    def test_joint_speed_is_limited(self):
        self.mapper.engage(self.leader0, (0.0, -75.0, 180.0, 0.0, 0.0, 0.0), 0.0)
        result = self.mapper.update(self.leader0, 0.02)   # 从休息位出发，20 ms 内要转几十度
        step = np.abs(np.asarray(result.joints) - (0.0, -75.0, 180.0, 0.0, 0.0, 0.0))
        self.assertLessEqual(step.max(), L.MAX_JOINT_SPEED_DEG_S * 0.02 + 1e-9)
        self.assertIn("限幅", result.reason)

    def test_simulated_leader_is_followed_without_gaps(self):
        sim = L.SimulatedLeader(clock=lambda: 0.0)
        self.settle(sim.servo_at(0.0), L.FOLLOW_START_DEG)
        results = [self.mapper.update(sim.servo_at(k / 30.0), self.t + k / 30.0) for k in range(1, 241)]
        self.assertTrue(all(result.ok for result in results), {r.reason for r in results})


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
