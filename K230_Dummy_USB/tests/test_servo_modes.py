"""视觉伺服双模式（tools/servo/servo_modes.py、auto_grasp 跟踪对准、工作台“视觉伺服”页）离线测试：不访问硬件。"""
import json
import pathlib
import sys
import tempfile
import time
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402
from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.servo import servo_modes as sm  # noqa: E402
from tools.servo import track_servo as ts  # noqa: E402

# 同 test_track_servo：10-05 摆放的主观察位与放宽的纸面盒
Q0 = list(ag.DEFAULT_BOARD_OBSERVATION_POSES[0])
BOX = {"paper_box_mm": [-120.0, -60.0, 215.0, 250.0]}


def ahead(mm, dy=0.0):
    """起点夹爪前方 mm（沿接近方向、按参考关系）再横移 dy 的方块中心。"""
    r5 = np.asarray(forward_kinematics(Q0)["T_base_wrist_before_j6"], float)[:3, :3]
    return ts.grip_center(Q0) + r5 @ (ts.reference_offset() + [0, 0, mm]) + np.array([0.0, dy, 0.0])


def wait_for(predicate, timeout=6.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


class SettingsTests(unittest.TestCase):
    def test_defaults_are_valid_for_both_modes(self):
        settings = sm.TrackSettings()
        self.assertEqual(settings.problems(sm.MODE_GRASP), [])
        self.assertEqual(settings.problems(sm.MODE_HOLD), [])
        self.assertEqual(sm.TOL_PX, ts.TRACK_DEFAULTS["tol_px"])

    def test_out_of_range_values_are_named(self):
        bad = sm.TrackSettings(color="SKIN", distance_mm=200, stable_s=0.1, deadband_px=2.5, sensitivity=1.5,
                               max_speed_deg_s=60, lost_timeout_s=0.2, duration_s=float("nan"))
        text = "；".join(bad.problems(sm.MODE_HOLD))
        for label in ("颜色", "保持距离", "稳定判定时间", "误差死区", "跟踪灵敏度", "最大速度", "丢失超时", "时长"):
            self.assertIn(label, text)
        self.assertTrue(sm.TrackSettings().problems("other"))

    def test_board_overrides_keep_the_modes_apart(self):
        settings = sm.TrackSettings(distance_mm=90, stable_s=1.2, deadband_px=0.5, sensitivity=0.6,
                                    lost_timeout_s=10, duration_s=40)
        hold = settings.board_overrides(sm.MODE_HOLD)
        grasp = settings.board_overrides(sm.MODE_GRASP)
        # 模式 B：远留距 = 最终留距 = 用户距离，永不逼近、不停在“对准”
        self.assertEqual((hold["standoff_far_mm"], hold["standoff_final_mm"], hold["stop_on_center"]),
                         (90.0, 90.0, False))
        # 模式 A：远处跟随、静止后一路收到留距 0（夹取位）并结束跟踪；平面深度、近距收紧门限、接近方向限幅
        self.assertEqual((grasp["standoff_far_mm"], grasp["standoff_final_mm"], grasp["stop_on_center"]),
                         (sm.GRASP_TRACK_FAR_MM, 0.0, True))
        self.assertEqual((grasp["plane_mm"], grasp["near_mm"], grasp["gate_near_mm"], grasp["max_axial_mm"]),
                         (12.5, 30.0, 3.0, 10.0))
        locked = settings.board_overrides(sm.MODE_GRASP, via_lock=True)        # 旧版：对准到 70 mm 后锁定
        self.assertEqual((locked["standoff_far_mm"], locked["standoff_final_mm"]),
                         (sm.LOCK_TRACK_FAR_MM, sm.LOCK_TRACK_LOCK_MM))
        self.assertNotIn("plane_mm", locked)
        for overrides in (hold, grasp):
            self.assertEqual((overrides["stable_ms"], overrides["deadband_px"], overrides["gain"],
                              overrides["lost_end_ms"], overrides["lost_timeout_ms"], overrides["duration_s"]),
                             (1200, 0.5, 0.6, 10000, 2500, 40.0))
            self.assertTrue(set(overrides) <= set(ts.TRACK_DEFAULTS))     # 只覆盖板端已有参数

    def test_settings_from_converts_and_ignores_unknown_fields(self):
        settings = sm.settings_from({"color": "green", "distance_mm": "70", "bogus": 1})
        self.assertEqual((settings.color, settings.distance_mm), ("GREEN", 70.0))
        with self.assertRaises(ValueError):
            sm.settings_from({"stable_s": "abc"})

    def test_cli_check_reports_problems_without_a_port(self):
        with mock.patch("sys.stdout"):
            self.assertEqual(sm.main(["check", "--distance", "80"]), 0)
            self.assertEqual(sm.main(["check", "--distance", "300"]), 2)
            self.assertEqual(sm.main(["hold"]), 2)          # 没有 --execute I_UNDERSTAND_MOTION 不连串口


class BoardLoopTests(unittest.TestCase):
    """板端 _tk_servo 的新能力：上位机暂停 / 继续、误差死区、保持距离不逼近（真实标定模型 + 仿真相机与关节）。"""

    @classmethod
    def setUpClass(cls):
        cube = ahead(60, 20)
        cls.cube = cube
        cls.paused = ts.simulate(Q0, lambda t: (cube, 0.0), duration_s=12,
                                 sim_kw={"host_cmds": [(2000, "P"), (5000, "R")]}, **BOX)
        cls.plain = ts.simulate(Q0, lambda t: (cube, 0.0), duration_s=12, **BOX)
        cls.deadband = ts.simulate(Q0, lambda t: (cube, 0.0), duration_s=12, deadband_px=1.0, **BOX)
        far = ahead(140, 10)
        cls.hold = ts.simulate(Q0, lambda t: (far, 0.0), duration_s=12, standoff_far_mm=80, standoff_final_mm=80,
                               deadband_px=1.0, **BOX)

    def test_pause_holds_position_and_resume_continues(self):
        res, io, p = self.paused
        frame = 100      # 指令到板端下一帧才生效
        self.assertEqual([t for t, *_ in io.sent if 2000 + frame < t < 5000], [])     # 暂停中不发新目标
        during = [ev for ev in io.shown if 2000 + frame < ev["t"] < 5000]
        self.assertTrue(during and all(ev["s"] == "PAUSE" and ev["why"] == "paused" for ev in during))
        self.assertEqual(len(set(ev["d"] for ev in during)), 1)                        # 留距不变（不逼近也不退回）
        self.assertTrue(any(t > 5000 for t, *_ in io.sent))                           # 继续后恢复下发
        self.assertEqual(res["status"], "done")
        self.assertIsNotNone(res["centered_ms"])
        # 暂停时间不计入时长：锁定时刻顺延了暂停的 3 s
        self.assertAlmostEqual(res["locked_ms"] - self.plain[0]["locked_ms"], 3000, delta=150)

    def test_deadband_stops_small_corrections_but_still_converges(self):
        plain, deadband = self.plain[0], self.deadband[0]
        self.assertIsNotNone(deadband["centered_ms"])
        after = [len([t for t, *_ in io.sent if t > res["centered_ms"]]) for res, io, _ in (self.plain, self.deadband)]
        self.assertLess(after[1], after[0] * .8)
        self.assertLess(np.linalg.norm(deadband["final_err_mm"]), 2.0)
        self.assertEqual(plain["status"], deadband["status"])

    def test_hold_distance_never_closes_in(self):
        res, io, p = self.hold
        self.assertEqual(set(ev["d"] for ev in io.shown), {80})
        late = [abs(ev["off"][0]) for ev in io.shown if ev["t"] > 6000 and ev.get("off")]
        self.assertLess(float(np.median(late)), 3.0)          # 距离误差（接近方向 mm）
        self.assertIsNone(res.get("error"))

    def test_board_source_has_the_pause_reader_and_drain(self):
        source, _ = ts.board_source()
        compile(source, "<board>", "exec")
        self.assertIn("def drain", source)
        self.assertIn("io.drain()", source)


class _Runner:
    """GraspRunner 替身：记录 move / value / lock，夹爪状态可设。"""

    def __init__(self, port, emit=print, grip=None):
        self.port, self.log = port, ag.TaskLogger(sink=lambda *a, **k: None)
        self.values, self.moves, self.motion_count = [], [], 0
        self.timeline_s = []
        self.grip = dict(grip or {"last_cli_pulse_us": 2000, "pwm_active": True, "state": "open"})

    def value(self, expression, timeout=20):
        self.values.append(expression)
        if "get_controller().state" in expression:
            return "READY"
        if "listdir" in expression:
            return []
        if "set_pulse_us(2000)" in expression:
            self.grip.update(last_cli_pulse_us=2000, pwm_active=True)
            return dict(self.grip)
        if "local_gripper').status()" in expression:
            return dict(self.grip)
        return None

    def mark(self, event):
        self.timeline_s.append([event, float(len(self.timeline_s))])

    def arm(self):
        pass

    def lock(self):
        pass

    def move(self, goal, speed, label, **kwargs):
        self.moves.append((label, list(goal)))
        self.motion_count += 1


class RunHoldTests(unittest.TestCase):
    def _run(self, grip, result):
        runners, calls = [], {}

        def make_runner(port, emit=print):
            runners.append(_Runner(port, emit, grip))
            return runners[-1]

        def fake_params(runner, current, color, **kwargs):
            calls["params"] = kwargs
            return {"duration_s": 60.0, "profile": None}, {}, []

        def fake_tracking(port, p, color, speed, on_event=None, emit=print):
            on_event({"t": 0, "s": "FOLLOW", "why": "follow"})
            calls["speed"] = speed
            if isinstance(result, BaseException):
                raise result
            return dict(result)

        def fake_return(runner, port, p, start, profile, board):
            calls["returned"] = True
            return list(start), []

        out = pathlib.Path(tempfile.mkdtemp())
        with mock.patch.object(ag, "GraspRunner", make_runner), \
                mock.patch.object(ag, "require_no_board_alignment_hold"), \
                mock.patch.object(ag, "require_operator_override_evidence", return_value={}), \
                mock.patch.object(ag, "_stable_joints", lambda port: np.asarray(ag.BOARD_OBSERVATION_POSES[0])), \
                mock.patch.object(ag, "GRIP_OPEN_SETTLE_S", 0.0), \
                mock.patch.object(ts, "load_board_transform", lambda: np.eye(4)), \
                mock.patch.object(ts, "session_params", fake_params), \
                mock.patch.object(ts, "run_board_tracking", fake_tracking), \
                mock.patch.object(ts, "return_to_start", fake_return), \
                mock.patch("tools.upload_canmv_files.enter_friendly_repl"), \
                mock.patch("tools.upload_canmv_files.prepare_hot_deploy"):
            stages = []
            try:
                record = sm.run_hold(object(), sm.TrackSettings(distance_mm=70, max_speed_deg_s=12),
                                     emit=lambda *a: None, on_stage=stages.append, record_dir=out)
            except BaseException as error:
                record = {"raised": error}
        saved = json.loads(next(out.glob("hold_*.json")).read_text(encoding="utf-8"))
        return record, saved, runners[0], calls, stages

    def test_opens_gripper_tracks_and_returns_without_ever_closing(self):
        record, saved, runner, calls, stages = self._run({"last_cli_pulse_us": 1100, "pwm_active": True},
                                                         {"status": "done", "hz": 30.0})
        self.assertEqual(record["status"], "completed")
        self.assertEqual(stages, [key for key, _ in sm.HOLD_STAGES])
        self.assertEqual([e for e in runner.values if "set_pulse_us" in e],
                         ["__import__('local_gripper').set_pulse_us(2000)"])      # 只张开、从不闭合
        self.assertEqual(saved["gripper_commands"], 1)
        self.assertEqual(calls["params"]["standoff_far_mm"], 70.0)
        self.assertEqual(calls["params"]["standoff_final_mm"], 70.0)
        self.assertFalse(calls["params"]["stop_on_center"])
        self.assertEqual(calls["speed"], 12)
        self.assertTrue(calls["returned"])
        self.assertEqual(len(saved["events"]), 1)
        # 时间线：汇总脚本据此算“到起点 → 进入跟踪”的等待（10-24 起模式 B 也记）
        marks = [m[0] for m in saved["timeline_s"]]
        self.assertLess(marks.index("track_start"), marks.index("track_done"))

    def test_board_fault_stops_in_place_and_is_recorded(self):
        record, saved, runner, calls, _ = self._run(None, ag.GraspPreflightError("主控流式看门狗"))
        self.assertIsInstance(record["raised"], ag.GraspPreflightError)
        self.assertEqual(saved["status"], "aborted")
        self.assertNotIn("returned", calls)             # 停在原地，不自动回起点
        self.assertFalse([e for e in runner.values if "set_pulse_us" in e])   # 夹爪本来就张开


class TrackAcquireTests(unittest.TestCase):
    """模式 A：auto_grasp 的定位一步换成板端跟踪对准；之后交回原链路。"""

    def _acquire(self, status, target=("T",)):
        runner = ag.GraspRunner(object(), emit=lambda *a, **k: None)
        runner.track_settings = sm.TrackSettings(stable_s=1.0)
        calls = {"returned": False}

        def fake_params(r, current, color, **kwargs):
            calls["params"] = kwargs
            return {"duration_s": 60.0}, {}, []

        def fake_tracking(port, p, color, speed, on_event=None, emit=print):
            on_event({"t": 100, "s": "FOLLOW", "why": "follow", "v": 20})
            return {"status": status, "why": status, "centered_ms": 3000, "locked_ms": 500, "final_err_px": [0.4, 0.2]}

        def fake_return(*args):
            calls["returned"] = True
            return [], []

        board = json.dumps({"T_base_board": np.eye(4).tolist()})
        with mock.patch.object(sm, "move_to_start", lambda *a, **k: np.asarray(Q0)), \
                mock.patch.object(ts, "session_params", fake_params), \
                mock.patch.object(ts, "run_board_tracking", fake_tracking), \
                mock.patch.object(ts, "return_to_start", fake_return), \
                mock.patch.object(ag, "_stable_joints", lambda port: np.asarray(Q0)), \
                mock.patch.object(ag.Path, "read_text", lambda self, encoding=None: board), \
                mock.patch.object(ag.GraspRunner, "camera_lend_supported", lambda self: True), \
                mock.patch.object(ag.GraspRunner, "start_vision", lambda self, color: None), \
                mock.patch.object(ag.GraspRunner, "lock", lambda self: None), \
                mock.patch.object(ag.GraspRunner, "_collect_at_observation", lambda self, c, pose: (target, None)):
            try:
                return runner.track_acquire("BLUE", {}), runner, calls
            except BaseException as error:
                return error, runner, calls

    def test_centered_target_is_locked_at_the_aligned_pose(self):
        result, runner, calls = self._acquire("centered")
        self.assertEqual(result, ("T",))
        self.assertTrue(calls["params"]["stop_on_center"])
        self.assertEqual(calls["params"]["stable_ms"], 1000)
        self.assertEqual(len(runner.track_attempts), 1)
        self.assertEqual(len(runner.track_attempts[0]["events"]), 1)
        self.assertFalse(calls["returned"])

    def test_not_centered_returns_to_start_and_stops(self):
        result, _, calls = self._acquire("lost")
        self.assertIsInstance(result, ag.GraspPreflightError)
        self.assertIn("未闭合夹爪", str(result))
        self.assertTrue(calls["returned"])

    def test_operator_stop_keeps_the_arm_in_place(self):
        result, _, calls = self._acquire("stopped")
        self.assertIsInstance(result, KeyboardInterrupt)
        self.assertFalse(calls["returned"])

    def test_lock_failure_after_alignment_retracks(self):
        result, _, _ = self._acquire("centered", target=None)
        self.assertIsInstance(result, ag.ServoReacquire)

    def test_run_rejects_bad_acquire_before_opening_the_port(self):
        with mock.patch.object(ag, "require_no_board_alignment_hold"), \
                mock.patch("serial.Serial", side_effect=AssertionError("不应打开串口")):
            with self.assertRaises(ValueError):
                ag.run("COM_NONE", "BLUE", acquire="track")             # 只读预览不能跟踪对准
            with self.assertRaises(ValueError):
                ag.run("COM_NONE", "BLUE", execute=True, acquire="chase")


class WorkbenchTests(unittest.TestCase):
    def setUp(self):
        from workbench.link import RobotLink
        from workbench.simulator import SimulatedK230Serial

        self.link = RobotLink("SIM", serial_factory=SimulatedK230Serial, simulated=False)
        self.assertTrue(wait_for(lambda: self.link.snapshot().feedback_fresh))

    def tearDown(self):
        self.link.close()

    def _gates(self):
        return (mock.patch.object(ag, "require_operator_override_evidence"),
                mock.patch.object(ag, "require_no_board_alignment_hold"))

    def test_refusals(self):
        a, b = self._gates()
        with a, b:
            self.assertIn("保持距离", self.link.start_visual_servo("hold", sm.TrackSettings(distance_mm=10))[1])
            self.assertIn("放置位置", self.link.start_visual_servo("grasp", sm.TrackSettings())[1])
            self.assertFalse(self.link.start_visual_servo("hold", sm.TrackSettings(), (0, -75, 180, 0, 0, 0))[0])
            self.assertFalse(self.link.start_visual_servo("chase", sm.TrackSettings())[0])
        self.assertFalse(self.link.pause_track()[0])          # 没有跟踪在跑：不往串口写

    def test_hold_mode_streams_events_to_the_twin_and_accepts_pause(self):
        from workbench import grasp_hooks

        q = [12.0, -50.0, 160.0, 0.0, 20.0, 0.0]
        cmd = [13.0, -49.0, 161.0, 0.0, 21.0, 0.0]
        seen = {}

        def fake_tracking(port, p, color, speed, on_event=None, emit=print):
            on_event({"t": 400, "s": "FOLLOW", "why": "follow", "v": 30, "q": q, "cmd": cmd,
                      "X": [210.0, 15.0, 40.0], "d": 80.0, "off": [4.0, -1.0], "e": [3.0, 4.0],
                      "box": [180, 40, 50, 60], "age": 0, "fb": "30 Hz", "pc_time": time.time()})
            seen["state"] = self.link.track_state()
            with mock.patch.object(port, "write") as write:
                seen["pause"] = self.link.pause_track()
                seen["writes"] = [c.args[0] for c in write.call_args_list]
            return {"status": "done", "why": "done", "why_value": 30, "hz": 30.0}

        def fake_hold(port, settings, emit=print, on_stage=None, **_):
            result = ts.run_board_tracking(port, {}, settings.color, settings.max_speed_deg_s, emit=emit)
            return {"status": "completed", "result": result}

        a, b = self._gates()
        with a, b, mock.patch.object(ts, "run_board_tracking", fake_tracking), \
                mock.patch.object(sm, "run_hold", fake_hold), \
                mock.patch.object(grasp_hooks, "TRACK_GHOST_PERIOD_S", 0.0):
            ok, message = self.link.start_visual_servo("hold", sm.TrackSettings(color="GREEN"))
            self.assertTrue(ok, message)
            self.assertTrue(wait_for(lambda: not self.link.task_state().running))
        self.assertEqual(self.link.task_state().outcome, "completed", self.link.task_state().message)
        state = seen["state"]
        self.assertEqual((state.mode, state.state, state.color), ("hold", "FOLLOW", "GREEN"))
        self.assertEqual(state.estimate_mm, (210.0, 15.0, 40.0))
        self.assertEqual(state.offset_mm, (4.0, -1.0))
        self.assertTrue(state.accepting)
        self.assertEqual(seen["pause"][0], True)
        self.assertEqual(seen["writes"], [sm.PAUSE])
        self.assertEqual(self.link.snapshot().last_angles_deg, tuple(q))             # 实际臂 = 板端实测
        final = self.link.track_state()
        self.assertFalse(final.running or final.accepting)
        self.assertEqual(final.status, "done")
        self.assertFalse(self.link.pause_track()[0])           # 跟踪结束后不再往串口写
        self.assertEqual(ts.run_board_tracking.__name__, "run_board_tracking")       # 挂钩已恢复
        # 10-24 实机：模式 B 的阶段只传了代码，任务卡解包出错把渲染线程带停、3D 再也不动
        from workbench import ui_html
        task = self.link.task_state()
        self.assertTrue(all(isinstance(stage, tuple) and len(stage) == 2 for stage in task.stages))
        self.assertIn("保持距离追踪", ui_html.task_card(task))

    def test_grasp_mode_runs_auto_grasp_with_track_acquire(self):
        calls = []

        def fake_run(port_name, color, **kwargs):
            calls.append(kwargs)
            return {"status": "completed", "result": "placed"}

        a, b = self._gates()
        place = (0.0, -75.0, 180.0, 0.0, 0.0, 0.0)
        with a, b, mock.patch.object(ag, "run", fake_run):
            ok, message = self.link.start_visual_servo("grasp", sm.TrackSettings(color="BLUE", stable_s=1.5), place)
            self.assertTrue(ok, message)
            self.assertTrue(wait_for(lambda: not self.link.task_state().running))
        self.assertEqual(self.link.task_state().outcome, "completed")
        kwargs = calls[0]
        self.assertEqual((kwargs["acquire"], kwargs["execute"], kwargs["operator_override"]), ("servo", True, True))
        self.assertEqual(kwargs["place_joints_deg"], place)
        self.assertEqual(kwargs["track_settings"].stable_s, 1.5)

    def test_track_card_distinguishes_modes_and_shows_distance(self):
        from workbench import ui_html
        from workbench.link import TrackState

        self.assertIn("尚未进入板端跟踪", ui_html.track_card(None))
        track = TrackState(1, "hold", True, True, "running", "FOLLOW", "follow", "跟踪", "BLUE",
                           sm.TrackSettings().to_dict(), (200.0, 0.0, 30.0), 80.0, (3.0, 4.0), (180, 40, 50, 60),
                           None, None, "30 Hz", 400, 0, time.time(), 3, offset_mm=(4.0, -1.0))
        html = ui_html.track_card(track)
        self.assertIn("模式 B · 保持距离追踪", html)
        self.assertIn("84 mm", html)                   # 实际距离 = 留距 80 + 接近方向误差 4
        self.assertIn("5.0 px", html)
        self.assertEqual(ui_html.track_distance_mm(track), 84.0)
        from dataclasses import replace
        self.assertIn("模式 A · 视觉伺服抓取", ui_html.track_card(replace(track, mode="grasp")))
        stale = ui_html.track_card(replace(track, received_at=time.time() - 5))
        self.assertIn(ui_html.RED, stale)


class MoveToStartAutoEnableTests(unittest.TestCase):
    def _make_runner(self, enabled_initial):
        calls = []

        class FakeLog:
            def check(self, msg):
                calls.append(("log", msg))

        class FakeRunner:
            log = FakeLog()

            def arm(self):
                calls.append(("arm",))

            def lock(self):
                calls.append(("lock",))

            def value(self, expr):
                calls.append(("value", expr))
                if ".enabled" in expr:
                    return enabled_initial
                return True

        return FakeRunner(), calls

    def test_unpowered_backstop_sag_auto_enables_and_retries(self):
        runner, calls = self._make_runner(enabled_initial=False)
        sag = ag.JointSagError("关节反馈超限：J2=-77.809° < 下限 -75.000°；J3=180.685° > 上限 180.000°")
        sag.joints_deg = [0.0, -77.809, 180.685, 2.7, 2.1, -5.5]
        reads = [sag, np.asarray(Q0)]

        def fake_stable(_port):
            item = reads.pop(0)
            if isinstance(item, BaseException):
                raise item
            return item

        with mock.patch.object(ag, "_stable_joints", fake_stable), mock.patch("time.sleep", lambda _s: None):
            out = sm.move_to_start(runner, object(), Q0, {}, {})
        self.assertTrue(np.allclose(out, Q0))
        self.assertIn(("arm",), calls)
        self.assertIn(("lock",), calls)
        self.assertTrue(any("robot_enable(True)" in c[1] for c in calls if c[0] == "value"))

    def test_already_enabled_sag_still_fails_closed(self):
        runner, calls = self._make_runner(enabled_initial=True)
        sag = ag.JointSagError("关节反馈超限：J2=-77.809° < 下限 -75.000°")
        sag.joints_deg = [0.0, -77.809, 180.685, 0.0, 0.0, 0.0]

        with mock.patch.object(ag, "_stable_joints", side_effect=sag):
            with self.assertRaises(ag.JointSagError):
                sm.move_to_start(runner, object(), Q0, {}, {})
        self.assertNotIn(("arm",), calls)

    def test_non_backstop_joint_violation_never_auto_enables(self):
        runner, calls = self._make_runner(enabled_initial=False)
        err = ag.GraspPreflightError("关节反馈超限：J1=175.0° > 上限 170.0°")
        err.joints_deg = [175.0, -70.0, 170.0, 0.0, 0.0, 0.0]

        with mock.patch.object(ag, "_stable_joints", side_effect=err):
            with self.assertRaises(ag.GraspPreflightError):
                sm.move_to_start(runner, object(), Q0, {}, {})
        self.assertEqual(calls, [])


if __name__ == "__main__":
    unittest.main()
