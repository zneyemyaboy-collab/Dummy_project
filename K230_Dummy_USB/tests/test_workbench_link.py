"""工作台串口链路：遥测、门控、独占任务交接。全部使用离线模拟器。"""

import importlib.util
import socket
import threading
import time
import unittest
from unittest import mock

from workbench.link import RobotLink, command_risk, moves_arm
from workbench.simulator import RESTING, SimulatedK230Serial


def wait_for(predicate, timeout=6.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


class LinkTests(unittest.TestCase):
    simulated = True

    def setUp(self):
        self.link = RobotLink("SIM", serial_factory=SimulatedK230Serial,
                              simulated=self.simulated)
        self.assertTrue(wait_for(lambda: self.link.snapshot().feedback_fresh),
                        "模拟器遥测未就绪")

    def tearDown(self):
        self.link.close()

    def test_telemetry_reports_resting_and_lock(self):
        snap = self.link.snapshot()
        self.assertTrue(snap.connected and snap.rpc_ready and snap.dummy_online)
        self.assertEqual(snap.angles_deg, RESTING)
        self.assertIs(snap.motion_armed, False)
        self.assertTrue(wait_for(lambda: self.link.snapshot().gripper_state is not None))

    def test_motion_requires_k230_authorization_then_moves(self):
        ok, message = self.link.submit_and_wait("movej 0 -45 150 0 10 0")
        self.assertFalse(ok)
        self.assertIn("PermissionError", message)
        self.assertTrue(self.link.submit_and_wait("motion unlock 60")[0])
        self.assertTrue(wait_for(lambda: self.link.snapshot().motion_armed is True))
        self.assertTrue(self.link.submit_and_wait("robot speed 60")[0])
        target = (0.0, -45.0, 150.0, 2.0, 10.0, 0.0)
        ok, _ = self.link.move_joints(target)
        self.assertTrue(ok)
        self.assertTrue(wait_for(lambda: max(
            abs(a - b) for a, b in zip(self.link.snapshot().angles_deg, target)) < 0.05))

    def test_local_gates(self):
        self.assertFalse(self.link.submit("py print(1)")[0])
        self.assertFalse(self.link.submit("exit")[0])
        ok, message = self.link.move_joints((0, -45, 10, 0, 0, 0))
        self.assertFalse(ok)
        self.assertIn("J3", message)
        with self.link._lock:
            self.link._angles_at -= 10.0
        ok, message = self.link.submit("movej 0 -45 150 0 10 0")
        self.assertFalse(ok)
        self.assertIn("反馈", message)
        # 夹爪和授权命令不依赖关节反馈新鲜度。
        self.assertTrue(self.link.submit("hand status")[0])

    def test_user_commands_interleave_with_telemetry(self):
        for _ in range(12):
            ok, message = self.link.submit_and_wait("angles")
            self.assertTrue(ok, message)
        self.assertTrue(self.link.snapshot().feedback_fresh)

    def test_risk_classification(self):
        self.assertEqual(command_risk("angles"), "read")
        self.assertEqual(command_risk("movej 1 2 90 4 5 6"), "motion")
        self.assertEqual(command_risk("emergency-stop"), "emergency")
        self.assertEqual(command_risk("robot reboot"), "maintenance")
        self.assertEqual(command_risk("unknown thing"), "maintenance")
        self.assertTrue(moves_arm("robot rest"))
        self.assertFalse(moves_arm("robot speed 10"))
        self.assertFalse(moves_arm("hand open"))

    def test_grasp_refused_in_simulation(self):
        ok, message = self.link.start_grasp("preview", "BLUE")
        self.assertFalse(ok)
        self.assertIn("模拟", message)

class StuckReplTests(unittest.TestCase):
    def test_recovers_when_repl_ignores_the_handshake(self):
        # 2026-10-15 实机：旧实例被强制关闭后 K230 REPL 停在半截输入，新实例的握手
        # 没有任何回应，RPC 一直“未就绪”。应自动 Ctrl+C 复位并重新握手。
        link = RobotLink("SIM", serial_factory=lambda **kw: SimulatedK230Serial(
            stuck_repl=True, **kw), simulated=True)
        try:
            self.assertTrue(wait_for(lambda: link.snapshot().feedback_fresh, timeout=10.0))
            self.assertTrue(any("重新握手" in entry.text for entry in link.logs.since(0)))
        finally:
            link.close()


class ExclusiveTaskTests(LinkTests):
    """模拟器串口 + 非模拟标志，用来验证任务独占与交还。"""

    simulated = False

    def test_task_pauses_polling_and_hands_port_back(self):
        serial_before = self.link.cli.link.serial
        seen = {}

        def operation(port, emit, on_stage):
            seen["port"] = port
            on_stage("DETECT")
            emit("[SYSTEM] ✓ 检测完成")
            sent_before = len(port.commands)
            time.sleep(0.6)
            seen["polls_during_task"] = len(port.commands) - sent_before
            self.link._publish_angles((1, 2, 90, 4, 5, 6), "task")
            on_stage("RECORD")
            return "测试完成"

        ok, message = self.link._start_task("测试任务", (("DETECT", "检测"), ("RECORD", "记录")),
                                            operation)
        self.assertTrue(ok, message)
        self.assertTrue(wait_for(lambda: not self.link.task_state().running))
        task = self.link.task_state()
        self.assertEqual(task.outcome, "completed")
        self.assertEqual(task.completed, ("DETECT", "RECORD"))
        self.assertIs(seen["port"], serial_before)
        self.assertEqual(seen["polls_during_task"], 0)
        self.assertIs(self.link.cli.link.serial, serial_before)
        self.assertTrue(self.link.cli.link.connected)
        self.assertTrue(any("检测完成" in entry.text for entry in self.link.logs.since(0)))
        self.assertTrue(wait_for(lambda: self.link.snapshot().angles_source == "telemetry"))

    def test_task_started_long_after_connect_keeps_its_handle(self):
        # 2026-10-14 实机故障：重连冷却早已过期时开始任务，监督线程在读线程
        # 退出的约 0.1 s 窗口里看到“未连接”并重开串口，任务首次写入即报句柄无效，
        # 交还时又多起一个读线程。这里重复多次以覆盖该窗口。
        for attempt in range(4):
            self.link._next_connect = 0.0
            self.assertTrue(wait_for(lambda: self.link.snapshot().feedback_fresh))
            serial_before = self.link.cli.link.serial
            results = {}

            def operation(port, emit, on_stage):
                time.sleep(0.25)          # 覆盖监督线程的多个周期
                port.write(b"\r")         # 句柄已被关闭时这里抛异常
                results["port"] = port
                return "ok"

            ok, message = self.link._start_task("句柄测试", (), operation)
            self.assertTrue(ok, message)
            self.assertTrue(wait_for(lambda: not self.link.task_state().running))
            self.assertEqual(self.link.task_state().outcome, "completed",
                             "第 %d 次：%s" % (attempt + 1, self.link.task_state().message))
            self.assertIs(results["port"], serial_before)
            self.assertIs(self.link.cli.link.serial, serial_before)
            readers = [t for t in threading.enumerate()
                       if t.name == "dummy-cli-serial-reader" and t.is_alive()]
            self.assertEqual(len(readers), 1, "交还后读线程数量异常")

    def test_cancel_raises_keyboard_interrupt_in_task(self):
        started = threading.Event()

        def operation(port, emit, on_stage):
            started.set()
            while True:
                time.sleep(0.01)

        self.assertTrue(self.link._start_task("长任务", (), operation)[0])
        self.assertTrue(started.wait(2))
        self.assertTrue(self.link.cancel_task()[0])
        self.assertTrue(wait_for(lambda: not self.link.task_state().running))
        self.assertEqual(self.link.task_state().outcome, "cancelled")
        self.assertTrue(self.link.cli.link.connected)

    def test_commands_refused_while_task_runs(self):
        release = threading.Event()
        self.assertTrue(self.link._start_task(
            "占用", (), lambda port, emit, on_stage: release.wait(3))[0])
        try:
            ok, message = self.link.submit("angles")
            self.assertFalse(ok)
            self.assertIn("任务", message)
            self.assertFalse(self.link.reopen()[0])
        finally:
            release.set()
        self.assertTrue(wait_for(lambda: not self.link.task_state().running))

    def test_place_position_text(self):
        from workbench.poses import place_position_xy

        self.assertEqual(place_position_xy("12"), (91.0, 91.0))
        self.assertEqual(place_position_xy("格 29"), (167.0, 205.0))
        self.assertEqual(place_position_xy("200, 40"), (200.0, 40.0))
        for bad in ("", "30", "1 2 3", "abc", "12.5"):
            with self.assertRaises(ValueError):
                place_position_xy(bad)

    def test_out_of_limit_place_joints_refused_before_any_motion(self):
        # 10-21：J3=-38° 的放置角要等走到观察位、定位完才报错；现在开始前就拒绝并点名关节
        from tools.grasp import auto_grasp

        with mock.patch.object(auto_grasp, "run") as run:
            ok, message = self.link.start_grasp("override", "BLUE", (-16.6, 82, -38, 0, 0, 0))
        self.assertFalse(ok)
        self.assertIn("J3=-38.00°", message)
        run.assert_not_called()

    def test_grasp_hooks_report_stages_and_task_angles(self):
        import numpy as np
        from tools.grasp import auto_grasp

        original_logger = auto_grasp.TaskLogger
        sources = []
        self.link.add_angle_listener(lambda values, source: sources.append(source))

        def fake_joints(port, **_k):
            return np.array([1.0, 2.0, 90.0, 4.0, 5.0, 6.0])

        def fake_run(port_name, color, **kwargs):
            log = auto_grasp.TaskLogger(kwargs["emit"], stages=(("DETECT", "目标检测"),
                                                                ("PLAN", "坐标解析")))
            log.stage("DETECT")
            auto_grasp._joints(kwargs["port"])
            log.stage("PLAN")
            return {"result": "preview_ok"}

        with mock.patch.object(auto_grasp, "_joints", fake_joints), \
                mock.patch.object(auto_grasp, "run", fake_run):
            ok, message = self.link.start_grasp("preview", "BLUE")
            self.assertTrue(ok, message)
            self.assertTrue(wait_for(lambda: not self.link.task_state().running))
            self.assertIs(auto_grasp._joints, fake_joints)
        task = self.link.task_state()
        self.assertEqual(task.outcome, "completed")
        self.assertEqual(task.completed, ("DETECT", "PLAN"))
        self.assertIn("preview_ok", task.message)
        self.assertIn("task", sources)
        self.assertIs(auto_grasp.TaskLogger, original_logger)

    def test_failed_stage_is_where_the_error_happened(self):
        # 实机 10-14：串口写入在进入任何阶段前失败，auto_grasp 随后仍会进入
        # “停止视觉/保存记录”。界面必须把失败标在第一个阶段，而不是“保存记录”。
        from tools.grasp import auto_grasp
        from workbench import ui_html

        def fake_run(port_name, color, **kwargs):
            log = auto_grasp.TaskLogger(kwargs["emit"], stages=(
                ("DETECT", "目标检测"), ("PLAN", "坐标解析"),
                ("VISION_STOP", "停止视觉"), ("RECORD", "保存记录")))
            try:
                raise OSError(9, "句柄无效")
            except OSError as error:
                log.debug_exception(error)
                raise
            finally:
                log.stage("VISION_STOP")
                log.stage("RECORD")

        with mock.patch.object(auto_grasp, "run", fake_run):
            self.assertTrue(self.link.start_grasp("preview", "BLUE")[0])
            self.assertTrue(wait_for(lambda: not self.link.task_state().running))
        task = self.link.task_state()
        self.assertEqual(task.outcome, "aborted")
        self.assertIsNone(task.failed_stage)
        self.assertTrue(task.failure_recorded)
        card = ui_html.task_card(task)
        self.assertIn('<li class="fail"><span class="ic"></span>目标检测', card)
        self.assertIn('<li class="done"><span class="ic"></span>保存记录', card)

    def test_unverified_carry_is_not_shown_as_completed_and_next_grasp_starts(self):
        # 实机 2026-10-15：抓取后复查无法判定 → auto_grasp 停止搬运并正常返回记录
        # （status=stopped_unverified）。界面不能显示“已完成”，失败位置是被跳过的复查阶段；
        # 紧接着的下一次抓取必须能正常开始。
        from tools.grasp import auto_grasp

        from cli.task_logger import grasp_stages

        stages = grasp_stages(True, True)
        executed = ("DETECT", "PLAN", "CHECK", "VERIFY", "APPROACH", "DESCEND", "CLOSE", "LIFT",
                    "VISION_STOP", "RECORD")     # 实机记录：抬升后跳过复查与搬运
        runs = []

        def fake_run(port_name, color, **kwargs):
            runs.append(color)
            log = auto_grasp.TaskLogger(kwargs["emit"], stages=stages)
            for key in executed:
                log.stage(key)
            return {"status": "stopped_unverified", "result": "grasp_unverified_carry_stopped"}

        with mock.patch.object(auto_grasp, "run", fake_run), \
                mock.patch.object(auto_grasp, "require_operator_override_evidence"), \
                mock.patch.object(auto_grasp, "require_no_board_alignment_hold"):
            for color in ("BLUE", "RED"):
                ok, message = self.link.start_grasp("override", color, (0, -75, 180, 0, 0, 0))
                self.assertTrue(ok, message)
                self.assertTrue(wait_for(lambda: not self.link.task_state().running))
                task = self.link.task_state()
                self.assertEqual(task.outcome, "aborted")
                self.assertEqual(task.failed_stage, "VERIFY_GRASP")
                self.assertIn("grasp_unverified_carry_stopped", task.message)
        self.assertEqual(runs, ["BLUE", "RED"])

    def test_override_uses_run_default_servo_and_servo_mode_is_gone(self):
        from tools.grasp import auto_grasp

        calls = []

        def fake_run(port_name, color, **kwargs):
            calls.append(kwargs)
            return {"status": "completed", "result": "placed"}

        with mock.patch.object(auto_grasp, "run", fake_run), \
                mock.patch.object(auto_grasp, "require_operator_override_evidence"), \
                mock.patch.object(auto_grasp, "require_no_board_alignment_hold"):
            ok, message = self.link.start_grasp("override", "RED", (0, -75, 180, 0, 0, 0))
            self.assertTrue(ok, message)
            self.assertTrue(wait_for(lambda: not self.link.task_state().running))
        self.assertEqual(len(calls), 1)
        self.assertTrue(calls[0]["operator_override"] and calls[0]["execute"])
        self.assertNotIn("approach", calls[0])          # 用 run 的默认：执行模式 = 视觉伺服
        self.assertEqual(auto_grasp.resolve_approach(calls[0]["execute"]), "servo")
        self.assertFalse(self.link.start_grasp("servo", "RED", (0, -75, 180, 0, 0, 0))[0])

    def test_refused_start_is_logged(self):
        self.link.note_refusal("抓取任务（RED override）", "测试原因")
        self.assertTrue(any("抓取任务（RED override）未开始：测试原因" in entry.text
                            for entry in self.link.logs.since(0)))

    def test_grasp_refused_in_simulation(self):
        self.skipTest("非模拟标志下不验证该项")


class PrewarmTests(unittest.TestCase):
    """空闲预热板端代码（11-05）：K230 重启后第一次伺服不用再等约 3.5 s 粘代码。"""

    def setUp(self):
        from types import SimpleNamespace

        from workbench import link as link_module

        self.module = link_module
        self.frame = lambda result: SimpleNamespace(label=link_module.DEVICE_POLL_LABEL, phase="RETURNED",
                                                    data={"result": result})
        self.calls = []
        patches = [mock.patch.object(link_module, "PREWARM_IDLE_S", 0.3),
                   mock.patch("tools.servo.track_servo.board_source", lambda: ("src", "T1")),
                   mock.patch("tools.servo.track_servo.prewarm", self.fake_prewarm)]
        for patch in patches:
            patch.start()
            self.addCleanup(patch.stop)

    def fake_prewarm(self, port):
        self.calls.append(port)
        time.sleep(0.4)
        return "packed"

    def make_link(self, simulated=False):
        link = RobotLink("SIM", serial_factory=SimulatedK230Serial, simulated=simulated)
        self.addCleanup(link.close)
        self.assertTrue(wait_for(lambda: link.snapshot().feedback_fresh), "模拟器遥测未就绪")
        link._opened_at -= 10.0
        return link

    def test_device_poll_reports_the_board_code_version(self):
        link = self.make_link(simulated=True)
        link._on_rpc(self.frame("('pulse=2000us', 'RUNNING', 'abc')"))
        self.assertEqual(link._board_tag, "abc")
        self.assertEqual(link._gripper_pulse, 2000)
        link._on_rpc(self.frame("('pulse=2000us', 'RUNNING')"))        # 旧格式：版本不变
        self.assertEqual(link._board_tag, "abc")
        self.assertIn("globals().get('_TK_SRC_TAG')", self.module.DEVICE_POLL_PAYLOAD)

    def test_pastes_once_when_idle_and_hands_the_port_back(self):
        link = self.make_link()
        serial = link.cli.link.serial
        link._on_rpc(self.frame("('pulse=2000us', 'STOPPED', None)"))  # K230 重启后：板上没有代码
        self.assertTrue(wait_for(lambda: self.calls and not link._prewarming))
        self.assertEqual(self.calls, [serial])
        self.assertEqual(link._board_tag, "T1")
        self.assertTrue(wait_for(lambda: link.snapshot().feedback_fresh))
        time.sleep(1.0)
        self.assertEqual(len(self.calls), 1)                            # 版本对上了就不再预热
        self.assertTrue(any("预热" in entry.text for entry in link.logs.since(0)))

    def test_board_with_current_code_is_left_alone(self):
        link = self.make_link()
        link._on_rpc(self.frame("('pulse=2000us', 'STOPPED', 'T1')"))
        time.sleep(1.2)
        self.assertEqual(self.calls, [])
        self.assertEqual(link._local_tag, "T1")

    def test_commands_wait_for_a_running_prewarm(self):
        link = self.make_link()
        link._on_rpc(self.frame("('pulse=2000us', 'STOPPED', None)"))
        self.assertTrue(wait_for(lambda: link._prewarming, timeout=3))
        self.assertEqual(link.snapshot().busy_label, "预热板端代码")
        ok, message = link.submit_and_wait("angles")
        self.assertTrue(ok, message)                                   # 不是“独占任务运行中”
        self.assertEqual(len(self.calls), 1)

    def test_no_prewarm_while_moving_or_in_simulation(self):
        link = self.make_link()
        with link._lock:
            link._board_tag = None
            link._last_activity = link.clock() + 3600                  # 一直在动
        time.sleep(1.0)
        busy = self.make_link()
        busy._on_rpc(self.frame("('pulse=2000us', 'RUNNING', None)"))  # 普通视觉开着：板子忙，不预热
        time.sleep(1.0)
        sim = self.make_link(simulated=True)
        sim._on_rpc(self.frame("('pulse=2000us', 'STOPPED', None)"))
        time.sleep(1.0)
        self.assertEqual(self.calls, [])

    def test_failures_stop_after_the_retry_limit(self):
        link = self.make_link()
        with mock.patch("tools.servo.track_servo.prewarm", side_effect=RuntimeError("板端中止了粘贴")):
            link._on_rpc(self.frame("('pulse=2000us', 'STOPPED', None)"))
            self.assertTrue(wait_for(lambda: link._prewarm_tries >= self.module.PREWARM_RETRIES and
                                     not link._prewarming))
            time.sleep(1.0)
        self.assertEqual(link._prewarm_tries, self.module.PREWARM_RETRIES)
        self.assertTrue(wait_for(lambda: link.snapshot().feedback_fresh))
        self.assertTrue(any("预热失败" in entry.text for entry in link.logs.since(0)))


@unittest.skipUnless(importlib.util.find_spec("viser") is not None,
                     "需要 viser（工作台虚拟环境）")
class AppSmokeTests(unittest.TestCase):
    def test_builds_ui_against_simulator(self):
        from workbench.app import WorkbenchApp

        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        link = RobotLink("SIM", serial_factory=SimulatedK230Serial, simulated=True)
        app = WorkbenchApp(link, port=port)
        thread = threading.Thread(target=app.run_forever, daemon=True)
        thread.start()
        try:
            self.assertTrue(wait_for(lambda: app.raw is not None))
            self.assertEqual(tuple(app.target), RESTING)
            self.assertTrue(wait_for(lambda: "已连接" in app.status_html.content))
            self.assertEqual(app._check_motion(), [])
            # 2026-10-15 实机：Dummy 断电重启后电机未使能，臂停在下垂位，
            # MoveJ 被 ACK 却不动。下垂姿态与“发送后未运动”都要提示。
            with app._lock:
                app.raw = [-2.67, -78.25, 181.74, 0.89, -1.97, 0.40]
            self.assertTrue(any("未使能" in text for text in app._check_motion()))
            with app._lock:
                app.raw = list(RESTING)
            app._move_check = (time.monotonic() - 10.0, list(RESTING),
                               [-63.5, -75.0, 180.0, 0.0, 0.0, 0.0], None)
            app._notify = lambda *args, **kwargs: None
            self.assertTrue(any("没有运动" in text for text in app._check_motion()))
            self.assertTrue(wait_for(lambda: "J1" in app.joint_html.content))
        finally:
            app.stop()
            link.close()
            thread.join(timeout=2)


if __name__ == "__main__":
    unittest.main()
