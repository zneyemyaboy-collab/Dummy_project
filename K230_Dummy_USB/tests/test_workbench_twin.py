"""数字孪生的稳定性与虚实分离：模型不消失、无效数据拦截、幽灵臂预演先于实体运动。"""

import importlib.util
import io
import math
import socket
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from workbench import ghost as ghost_module
from workbench.ghost import GhostController
from workbench.link import PlanState, RobotLink
from workbench.simulator import RESTING, SimulatedK230Serial

HAS_VISER = importlib.util.find_spec("viser") is not None


def wait_for(predicate, timeout=6.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def plan(seq, status, sequence, start=RESTING, label="段", message=""):
    return PlanState(seq, status, label, tuple(start), tuple(sequence), None, None,
                     message, 0.0)


class GhostControllerTests(unittest.TestCase):
    GOAL = (30.0, -40.0, 150.0, 10.0, 20.0, 0.0)

    def test_executing_segment_arrives_before_preview_lead_expires(self):
        from workbench.grasp_hooks import PREVIEW_LEAD_S

        controller = GhostController()
        controller.apply_plan(plan(1, "executing", (("接近", self.GOAL),)), RESTING, now=0.0)
        self.assertLess(ghost_module.MAX_SEGMENT_S, PREVIEW_LEAD_S)
        mid = controller.step(ghost_module.segment_duration(RESTING, self.GOAL) / 2, RESTING)
        self.assertTrue(mid.visible)
        self.assertGreater(max(abs(a - b) for a, b in zip(mid.joints, self.GOAL)), 1.0,
                           "预演应平滑过渡，不能瞬移到目标")
        arrived = controller.step(ghost_module.MAX_SEGMENT_S + 0.01, RESTING)
        np.testing.assert_allclose(arrived.joints, self.GOAL, atol=1e-6)
        self.assertEqual(arrived.style, "executing")

    def test_failed_plan_is_red_then_cleared(self):
        controller = GhostController()
        controller.apply_plan(plan(1, "executing", (("接近", self.GOAL),)), RESTING, 0.0)
        controller.apply_plan(plan(2, "failed", (("接近", self.GOAL),), message="MoveJ 被拒绝"),
                              RESTING, 1.0)
        view = controller.step(1.5, RESTING)
        self.assertEqual(view.style, "failed")
        self.assertIn("失败", view.label)
        later = controller.step(1.0 + ghost_module.FAILED_HOLD_S + 0.1, RESTING)
        self.assertFalse(later.visible, "失败目标不能长期保留误导操作者")

    def test_cleared_plan_returns_to_manual_target_without_plan_pose(self):
        controller = GhostController()
        controller.apply_plan(plan(1, "executing", (("接近", self.GOAL),)), RESTING, 0.0)
        controller.apply_plan(plan(2, "cleared", ()), RESTING, 1.0)
        self.assertFalse(controller.step(1.1, RESTING).visible)
        controller.set_manual((5.0, -75.0, 180.0, 0.0, 0.0, 0.0))
        manual = controller.step(1.2, RESTING)
        self.assertEqual(manual.style, "manual")
        self.assertTrue(manual.visible)

    def test_arrived_ghost_hides_when_actual_matches(self):
        controller = GhostController()
        controller.apply_plan(plan(1, "executing", (("接近", self.GOAL),)), RESTING, 0.0)
        controller.apply_plan(plan(2, "arrived", (("接近", self.GOAL),)), RESTING, 5.0)
        self.assertFalse(controller.step(5.1, self.GOAL).visible)


class EventLogIsolationTests(unittest.TestCase):
    def test_simulated_serial_never_writes_real_event_log(self):
        import cli.main
        from cli.main import INFO as cli_main_info, DummyCli

        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(
                cli.main, "EVENT_LOG_PATH", Path(tmp) / "cli_events.log"):
            sim = DummyCli("SIM", 115200, color=False, stream=io.StringIO(),
                           persist_history=False, serial_factory=SimulatedK230Serial)
            real = DummyCli("COM_X", 115200, color=False, stream=io.StringIO(),
                            persist_history=False)
            for cli in (sim, real):
                cli._event(cli_main_info, "probe from %s" % cli.port)
                cli.ui_log.close()
            text = (Path(tmp) / "cli_events.log").read_text(encoding="utf-8")
        self.assertIsNone(sim.ui_log._file_queue)
        self.assertIn("probe from COM_X", text)
        self.assertNotIn("probe from SIM", text)


class LinkPlanTests(unittest.TestCase):
    def setUp(self):
        self.link = RobotLink("SIM", serial_factory=SimulatedK230Serial, simulated=False)
        self.assertTrue(wait_for(lambda: self.link.snapshot().feedback_fresh))

    def tearDown(self):
        self.link.close()

    def test_invalid_joint_samples_are_rejected_and_counted(self):
        before = self.link.snapshot().last_angles_deg
        self.link._publish_angles((float("nan"), 0, 0, 0, 0, 0), "task")
        self.link._publish_angles((1, 2, 3), "task")
        self.link._publish_angles((float("inf"),) * 6, "telemetry")
        snap = self.link.snapshot()
        self.assertEqual(snap.rejected_samples, 3)
        self.assertEqual(snap.last_angles_deg, before)
        self.assertTrue(any("拒绝无效关节数据" in e.text for e in self.link.logs.since(0)))
        with self.assertRaises(ValueError):
            self.link.publish_plan("executing", "坏目标",
                                   sequence=(("x", (0, 0, float("nan"), 0, 0, 0)),))

    def test_grasp_preview_leads_motion_and_never_touches_measured_pose(self):
        from tools.grasp import auto_grasp
        from workbench import grasp_hooks

        goal = np.array([10.0, -50.0, 160.0, 0.0, 10.0, 0.0])
        events = []
        measured = np.array(RESTING, float)

        def fake_joints(port, **_k):
            return measured.copy()

        def fake_original_move(runner, target, speed, label, **kwargs):
            events.append(("move_sent", time.monotonic(), label))
            return np.asarray(target, float)

        def fake_run(port_name, color, **kwargs):
            runner = mock.Mock()
            runner.port = kwargs["port"]
            auto_grasp.GraspRunner.move(runner, goal, 10.0, "接近悬停位")
            return {"result": "ok"}

        recorded = []
        original_publish = self.link.publish_plan

        def spy_publish(status, label, **kwargs):
            recorded.append((status, time.monotonic(), label))
            return original_publish(status, label, **kwargs)

        with mock.patch.object(auto_grasp, "_joints", fake_joints), \
                mock.patch.object(auto_grasp.GraspRunner, "move", fake_original_move), \
                mock.patch.object(auto_grasp, "run", fake_run), \
                mock.patch.object(self.link, "publish_plan", spy_publish), \
                mock.patch.object(grasp_hooks, "PREVIEW_LEAD_S", 1.0):
            self.assertTrue(self.link.start_grasp("preview", "BLUE")[0])
            self.assertTrue(wait_for(lambda: not self.link.task_state().running))
        (status, published_at, _), = [r for r in recorded if r[0] == "executing"]
        (_, sent_at, _), = events
        lead = sent_at - published_at
        self.assertGreaterEqual(lead, ghost_module.MAX_SEGMENT_S,
                                "MoveJ 必须在幽灵臂完成该段预演之后才发送")
        # 规划目标从未进入实测姿态：实际臂仍是任务读到的实测值。
        self.assertEqual(self.link.snapshot().last_angles_deg, tuple(RESTING))
        self.assertEqual(self.link.task_state().outcome, "completed")

    def test_failed_move_marks_plan_failed(self):
        from tools.grasp import auto_grasp
        from workbench import grasp_hooks

        def fake_original_move(runner, target, speed, label, **kwargs):
            raise auto_grasp.GraspPreflightError("MoveJ 被拒绝")

        def fake_run(port_name, color, **kwargs):
            runner = mock.Mock()
            runner.port = kwargs["port"]
            auto_grasp.GraspRunner.move(runner, [5, -60, 170, 0, 0, 0], 10.0, "相机观察位")
            return {"result": "ok"}

        with mock.patch.object(auto_grasp, "_joints", lambda port, **_k: np.array(RESTING, float)), \
                mock.patch.object(auto_grasp.GraspRunner, "move", fake_original_move), \
                mock.patch.object(auto_grasp, "run", fake_run), \
                mock.patch.object(grasp_hooks, "PREVIEW_LEAD_S", 0.01):
            self.assertTrue(self.link.start_grasp("preview", "BLUE")[0])
            self.assertTrue(wait_for(lambda: not self.link.task_state().running))
        self.assertEqual(self.link.plan_state().status, "failed")
        self.assertEqual(self.link.task_state().outcome, "aborted")

    def test_hook_points_exist_in_auto_grasp(self):
        from tools.grasp import auto_grasp
        from workbench import grasp_hooks

        self.assertEqual(grasp_hooks.missing_hook_points(auto_grasp), [])

    def test_servo_events_drive_measured_arm_and_labelled_estimate(self):
        """10-19 根因：闭环期间电脑端阻塞在一次板端调用里，3D 的实际臂与方块停在闭环开始时。
        现在每帧事件都转发：实测关节进实际臂；方块位置作为“估计”单独显示、带数据年龄；
        锁定位置不被改写。"""
        from tools.grasp import auto_grasp
        from workbench import grasp_hooks

        board = np.eye(4)
        board[:3, 3] = [100.0, 0.0, 0.0]
        q_seen = [11.0, -40.0, 150.0, 0.0, 30.0, 0.0]
        events = [
            {"t": 400, "k": 2, "s": "APPROACH", "q": q_seen, "box": [180, 20, 70, 80], "e": [1.0, -2.0],
             "d": [0.5, 0.0], "off": [0.2, 0.0], "why": "adv", "v": None, "age": 0, "pc_time": time.time()},
            {"t": 900, "k": 2, "s": "TRACK", "q": q_seen, "box": [200, 22, 70, 80], "e": [20.0, -1.0],
             "d": [0.5, 6.0], "off": [0.2, 2.0], "why": "moving", "v": 6.0, "age": 0, "pc_time": time.time()},
            {"t": 1300, "k": 2, "s": "TRACK", "q": q_seen, "box": None, "e": None,
             "d": [0.5, 6.0], "off": [0.2, 2.0], "why": "miss", "v": None, "age": 400, "pc_time": time.time()},
        ]
        seen_states = []

        def fake_plan(runner, fit, current, profile, board_, obstacles):
            return {"steps": [{}] * 16, "params": {"q": [[0.0] * 6] * 16}}

        def fake_servo(runner, color, servo_plan, result):
            for event in events:
                runner._servo_event(dict(event))
                seen_states.append(self.link.servo_state())
            return np.asarray(q_seen)

        def fake_run(port_name, color, **kwargs):
            runner = auto_grasp.GraspRunner(kwargs["port"], emit=lambda *a, **k: None)
            fit = {"board_top_center_mm": [129.0, 91.0, -25.0]}
            plan = runner._plan_servo_approach(fit, None, None, board, {})
            runner._servo_approach("BLUE", plan, {})
            return {"result": "ok"}

        with mock.patch.object(auto_grasp.GraspRunner, "_plan_servo_approach", fake_plan), \
                mock.patch.object(auto_grasp.GraspRunner, "_servo_approach", fake_servo), \
                mock.patch.object(auto_grasp, "run", fake_run):
            self.assertTrue(self.link.start_grasp("preview", "BLUE")[0])
            self.assertTrue(wait_for(lambda: not self.link.task_state().running))
        first, moving, missing = seen_states
        # 锁定位置 = 板坐标 (129, 91, -12.5) 经 board 变换；估计 = 锁定位置 + d
        np.testing.assert_allclose(first.planned_center_mm, [229.0, 91.0, -12.5])
        np.testing.assert_allclose(moving.estimate_center_mm, [229.5, 97.0, -12.5])
        np.testing.assert_allclose(moving.planned_center_mm, first.planned_center_mm)
        self.assertEqual(moving.state, "TRACK")
        self.assertIn("暂停接近", moving.reason)
        self.assertFalse(moving.approach_allowed)
        self.assertTrue(first.approach_allowed)
        # 丢帧：保留上一帧估计但年龄增长、本帧无检测框，不允许接近
        self.assertIsNone(missing.box)
        self.assertEqual(missing.estimate_age_ms, 400)
        self.assertEqual(missing.estimate_center_mm, moving.estimate_center_mm)
        self.assertFalse(missing.approach_allowed)
        # 实际臂用的是板端实测关节
        self.assertEqual(self.link.snapshot().last_angles_deg, tuple(q_seen))
        final = self.link.servo_state()
        self.assertFalse(final.running)
        self.assertEqual(final.status, "converged")
        self.assertTrue(final.close_allowed)

    def test_servo_card_shows_age_and_missing_detection(self):
        from workbench import ui_html
        from workbench.link import ServoState

        servo = ServoState(3, True, "running", "TRACK", "miss", "跟随等待 · 未检测到方块", 4, 16, "BLUE",
                           (1.0, 2.0, 3.0), (1.5, 2.0, 3.0), 400, (0.2, 2.0), (0.5, 6.0), None, None, None,
                           1300, 1000.0, False, False, 3)
        text = ui_html.servo_card(servo, now=1001.5)
        self.assertIn("本帧未检测到", text)
        self.assertIn("1.9 s", text)            # 板端 0.4 s + 传输后 1.5 s
        self.assertIn("跟随等待", text)
        self.assertIn("非实拍画面", text)
        self.assertIn("尚未进入视觉闭环", ui_html.servo_card(None))


@unittest.skipUnless(HAS_VISER, "需要 viser（工作台虚拟环境）")
class RenderStabilityTests(unittest.TestCase):
    """2026-10-15 根因：反馈超过 4 s 未更新就隐藏实际臂；抓取任务期间常见。"""

    def setUp(self):
        from workbench.app import WorkbenchApp

        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        self.link = RobotLink("SIM", serial_factory=SimulatedK230Serial, simulated=False)
        self.app = WorkbenchApp(self.link, port=port)
        self.thread = threading.Thread(target=self.app.run_forever, daemon=True)
        self.thread.start()
        self.assertTrue(wait_for(lambda: self.app.raw is not None))

    def tearDown(self):
        self.app.stop()
        self.link.close()
        self.thread.join(timeout=2)

    def test_model_stays_visible_through_task_gaps_and_disconnects(self):
        self.assertTrue(wait_for(lambda: self.app.scene.actual.visible))
        rig = self.app.scene.actual
        hidden = []
        stop = threading.Event()

        def watch():
            while not stop.is_set():
                if not rig.visible or not self.app.scene.actual.visible:
                    hidden.append(time.monotonic())
                time.sleep(0.01)

        watcher = threading.Thread(target=watch, daemon=True)
        watcher.start()
        release = threading.Event()
        # 模拟一次抓取：串口被独占 6 s，期间没有任何关节读数（> 4 s 过期阈值）。
        self.assertTrue(self.link._start_task("长间隔任务", (),
                                              lambda port, emit, on_stage: release.wait(6.0))[0])
        self.assertTrue(wait_for(lambda: "任务进行中" in (self.app._feedback_text or ""),
                                 timeout=8.0))
        release.set()
        self.assertTrue(wait_for(lambda: not self.link.task_state().running))
        # 再模拟串口断开 2 s。
        self.link.cli.link.close()
        time.sleep(1.0)
        self.assertTrue(wait_for(lambda: self.link.snapshot().feedback_fresh, timeout=10.0))
        stop.set()
        watcher.join(timeout=1)
        self.assertEqual(hidden, [], "实际臂在任务间隔或断线期间被隐藏")
        self.assertIs(self.app.scene.actual, rig, "实际臂渲染对象被重建")

    def test_scene_rejects_non_finite_pose(self):
        self.assertTrue(wait_for(lambda: self.app.scene.actual.joints is not None))
        before = tuple(self.app.scene.actual.joints)
        with self.assertRaises(ValueError):
            self.app.scene.update_actual([0, float("nan"), 0, 0, 0, 0])
        with self.assertRaises(ValueError):
            self.app.scene.update_ghost([0, 0, float("inf"), 0, 0, 0])
        self.assertTrue(np.isfinite(self.app.scene.actual.joints).all())
        self.assertEqual(tuple(self.app.scene.actual.joints), before)



def _absent_port(**_kwargs):
    import serial

    raise serial.SerialException("could not open port 'COM99': FileNotFoundError")


@unittest.skipUnless(HAS_VISER, "需要 viser（工作台虚拟环境）")
class NoFeedbackTests(unittest.TestCase):
    """从未收到实测关节角时，不得用默认姿态冒充实际臂。"""

    def test_actual_arm_hidden_and_labelled_until_first_measurement(self):
        from workbench.app import WorkbenchApp

        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        link = RobotLink("COM99", serial_factory=_absent_port, simulated=False)
        app = WorkbenchApp(link, port=port)
        thread = threading.Thread(target=app.run_forever, daemon=True)
        thread.start()
        try:
            self.assertTrue(wait_for(lambda: "尚无实测关节反馈" in (app._feedback_text or "")))
            scene = app.scene
            self.assertFalse(scene.actual.visible)
            self.assertFalse(scene.tcp_frame.visible)
            self.assertFalse(scene.gripper_point.visible)
            scene.set_layer("gripper", True)
            self.assertFalse(scene.gripper_point.visible)
            # 第一个有效实测值到来后才显示，并且之后一直显示。
            scene.update_actual(RESTING)
            self.assertTrue(scene.actual.visible)
            self.assertTrue(scene.gripper_point.visible)
            scene.set_appearance(scene.appearance)
            self.assertTrue(scene.actual.visible)
        finally:
            app.stop()
            link.close()
            thread.join(timeout=2)


if __name__ == "__main__":
    unittest.main()
