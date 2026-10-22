"""视觉伺服 LCD 界面（tools/servo/servo_hud.py）与普通视觉无缝交接：电脑端模拟板端接口，不连设备。"""
import importlib.util
import json
import pathlib
import sys
import threading
import time
import types
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
VISION_ROOT = ROOT.parent / "K230" / "_Color_Blocks"
sys.path.insert(0, str(ROOT))

from tools.servo import approach_servo as ap  # noqa: E402
from tools.servo import servo_hud  # noqa: E402
from tools.servo.feasibility import COMMON  # noqa: E402

RECORD = ROOT / "calibration_data/grasp_runs/cli/grasp_3d2e2dd493634adb9838af1abf864aee.json"


def _params(n=6):
    feature = [[180.0 + i, 40.0 + 15 * i] for i in range(n)]
    return {"feature": feature, "roi": [[100, 0, 200, 200]] * n, "tol_px": 1.5, "max_mm": 10.0,
            "dwell_ms": 250, "lost_timeout_ms": 2500,
            "hud_path": [[50 - 10 * i, 65 - 8 * i] for i in range(n)],
            "hud_box": [[f[0] - 40, f[1], f[0] + 40, f[1] + 80] for f in feature]}


def _texts(display):
    return [c[3] for c in display.shown.calls if c[0] == "text"]


class HudTests(unittest.TestCase):
    def setUp(self):
        self.ns, self.clock, self.display = servo_hud.preview_namespace()
        self.hud = self.ns["_Hud"](True)

    def test_every_board_reason_has_a_phase_action_and_ascii_detail(self):
        for why in ap.REASONS:
            self.assertIn(why, self.ns["_HPHASE"], why)
            self.assertIn(why, self.ns["_HACT"], why)
            text = self.ns["_hdetail"](why, 1.5, {"k": 3}, _params())
            self.assertEqual(text, servo_hud.ascii_text(text, 999), why)    # 字体子集只有 ASCII
        for phase, color in self.ns["_HPHASE"].values():
            self.assertEqual(phase, servo_hud.ascii_text(phase, 999))
            self.assertIn(color, self.ns["_HC"])
        self.assertNotIn("AI", " ".join(p for p, _ in self.ns["_HPHASE"].values()).split())

    def test_times_new_roman_is_used_when_the_font_exists(self):
        if not servo_hud.windows_font("times.ttf").exists():
            self.skipTest("本机没有 Times New Roman")
        self.assertTrue(self.hud.font.endswith("times.ttf"))
        self.assertTrue(self.hud.bold.endswith("timesbd.ttf"))
        ns, _, _ = servo_hud.preview_namespace(fonts=False)
        self.assertIsNone(ns["_Hud"]().font)                       # 板上没有字体文件：内置点阵字体

    def test_replay_of_real_servo_events_tracks_real_values(self):
        events = json.loads(RECORD.read_text(encoding="utf-8"))["servo"]["events"]
        p = _params(16)
        self.hud.control(p, "BLUE")
        for ev in events:
            self.clock.ms = ev["t"]
            self.hud.event(ev)
            self.hud.tick(force=True)
            self.assertTrue(self.hud.ok, self.hud.error)
        last = events[-1]
        self.assertEqual(self.hud.phase, "Target Aligned")
        self.assertEqual(self.hud.q, last["q"])
        texts = _texts(self.display)
        self.assertIn("%.2f" % last["q"][0], texts)                  # 实测关节是事件里的原值
        self.assertIn("approach %.1f" % last["off"][0], texts)      # 修正量同上
        # 期望准星画在第 k 点的目标特征上（LCD = 处理分辨率 ×2）
        fx, fy = p["feature"][last["k"]]
        X, Y = int(fx * 2), int(fy * 2)
        self.assertIn(("line", X - 9, Y, X - 22, Y), [c[:5] for c in self.display.shown.calls if c[0] == "line"])

    def test_loss_shows_last_seen_position_and_relock(self):
        self.hud.control(_params(), "BLUE")
        hit = {"t": 0, "k": 2, "s": "APPROACH", "q": [0.0] * 6, "box": [150, 60, 80, 80], "e": [3.0, 4.0],
               "off": [0.5, 0.2], "est": [0.6, 0.3], "why": "align", "v": None, "age": 0}
        self.hud.event(hit)
        self.clock.ms = 900
        self.hud.event(dict(hit, t=900, box=None, e=None, why="miss", age=900))
        self.clock.ms = 1300
        self.hud.tick(force=True)
        self.assertEqual(self.hud.phase, "Searching Target")
        texts = _texts(self.display)
        self.assertTrue(any(t.startswith("last seen") for t in texts), texts)
        self.assertIn("N/A", texts)                         # 没有可靠检测时误差显示 N/A，不沿用旧值
        self.clock.ms = 1500
        self.hud.event(dict(hit, t=1500))
        self.hud.tick(force=True)
        self.assertIn("Target Locked", _texts(self.display))  # 重新锁定

    def test_no_fabricated_joints_before_feedback(self):
        self.hud.control(_params(), "BLUE")
        self.hud.tick(force=True)
        texts = _texts(self.display)
        self.assertGreaterEqual(texts.count("N/A"), 5)        # 5 个关节都没有实测值
        self.assertNotIn("0.00", texts)                       # 不拿 0 冒充
        self.hud.push("Grasping", "Gripper closing", "mint", None)
        self.assertIn("JOINTS, LOOP END", _texts(self.display))

    def test_drawing_failure_only_disables_the_display(self):
        self.hud.control(_params(), "BLUE")
        with mock.patch.object(self.hud.fx, "draw_line", side_effect=RuntimeError("osd")):
            self.hud.tick(force=True)                       # 不抛出
        self.assertFalse(self.hud.ok)
        self.hud.event({"t": 0, "k": 0, "box": None, "why": "miss"})
        self.hud.tick(force=True)                           # 关掉之后所有调用都是空操作

    def test_animation_layer_is_rate_limited(self):
        self.hud.control(_params(), "BLUE")
        self.hud.fx_cost = 50                               # 单帧 50 ms → 至少隔 100 ms
        drawn = self.hud.fx_last
        self.clock.ms += 60
        self.hud.tick()
        self.assertEqual(self.hud.fx_last, drawn)
        self.clock.ms += 50
        self.hud.tick()
        self.assertGreater(self.hud.fx_last, drawn)

    def test_text_layer_redraws_only_on_news(self):
        self.hud.control(_params(), "BLUE")
        drawn = self.hud.info_last
        self.clock.ms += 300
        self.hud.tick()                                      # 没有新事件、关节没变：不重画文字
        self.assertEqual(self.hud.info_last, drawn)
        self.hud.event({"t": 300, "k": 1, "box": [150, 60, 80, 80], "e": [1, 1], "why": "adv"})
        self.hud.tick()
        self.assertGreater(self.hud.info_last, drawn)

    def test_result_card_and_expressions_are_ascii(self):
        record = {"status": "completed", "grasp_verdict": "likely_success", "place_verdict": "unknown"}
        title, lines, tone = servo_hud.result_card(record, "completed", None, "BLUE",
                                                   [{"status": "converged", "final_err_px": 1.0,
                                                     "offset_mm": [-1.8, 3.4]}], 78.2)
        self.assertEqual((title, tone), ("Task Completed", "mint"))
        self.assertIn("Correction  -1.8 / 3.4 mm", lines)
        title, _, tone = servo_hud.result_card({"status": "aborted"}, "aborted", "CHECK", "BLUE", [], 3.0)
        self.assertEqual((title, tone), ("Task Aborted", "coral"))
        expression = servo_hud.phase_expression("抓取 Grasping", "夹爪 1100 us")
        self.assertEqual(expression, expression.encode("ascii", "replace").decode())
        self.assertIn("_hud_phase", expression)

    def test_card_renders(self):
        self.hud.card_lines = ("Task Completed", ["Target  BLUE"], "mint")
        self.hud.tick(force=True)
        self.assertTrue(self.hud.ok, self.hud.error)
        self.assertIn("Task Completed", _texts(self.display))


class _Clock:
    def __init__(self):
        self.ms = 0

    def ticks_ms(self):
        return self.ms

    @staticmethod
    def ticks_diff(a, b):
        return a - b

    @staticmethod
    def ticks_add(a, b):
        return a + b

    def sleep_ms(self, ms):
        self.ms += ms


class BoardIoTests(unittest.TestCase):
    """板端 _ApIO：界面只在等待空档里画，dwell 不缩短；借来的相机结束时归还而不是关闭。"""

    def setUp(self):
        self.board = {}
        exec(compile(COMMON + ap.ALIGN + servo_hud.HUD + ap.BOARD_IO, "board", "exec"), self.board)
        self.clock = _Clock()
        api = mock.Mock()
        self.positions = iter([[0.0] * 6, [5.0] * 6, [9.0] * 6] + [[10.0] * 6] * 50)
        api.joint_angles.side_effect = lambda *a: next(self.positions)
        self.board["_vs_api"] = lambda: (None, mock.Mock(), api)
        self.hud = mock.Mock(cost=5, ok=True)

    def _time(self):
        return mock.patch.dict(sys.modules, {"time": types.SimpleNamespace(
            ticks_ms=self.clock.ticks_ms, ticks_diff=_Clock.ticks_diff,
            ticks_add=_Clock.ticks_add, sleep_ms=self.clock.sleep_ms)})

    def test_wait_draws_only_while_waiting_and_keeps_full_dwell(self):
        self.board["_hud_open"] = lambda: (mock.Mock(), self.hud, False)
        with self._time():
            io = self.board["_ApIO"]("BLUE", 5.0)
            io.move([10.0] * 6)
            start = self.clock.ms
            q = io.wait(250)
        self.assertEqual(q, [10.0] * 6)
        self.assertGreaterEqual(self.clock.ms - start, 250)
        self.assertEqual([c.args[0] for c in self.hud.set_stage.call_args_list], ["ACT", "FEEDBACK"])
        self.assertGreater(self.hud.tick.call_count, 2)

    def test_lent_camera_is_returned_not_closed(self):
        sensor = mock.Mock()
        vm = types.SimpleNamespace(lend_camera=mock.Mock(return_value=sensor), return_camera=mock.Mock())
        closed = mock.Mock()
        self.board.update(_vs_close=closed, _Hud=mock.Mock(return_value=self.hud))
        cam = types.ModuleType("media.sensor")
        cam.CAM_CHN_ID_2 = 2
        with mock.patch.dict(sys.modules, {"vision_main": vm, "media.sensor": cam}):
            s, hud, lent = self.board["_hud_open"]()
            self.assertEqual((s, lent), (sensor, True))
            self.assertEqual(sensor.snapshot.call_count, 3)          # 交接后先取几帧确认相机可用
            self.board["_hud_open"] = lambda: (s, hud, lent)
            with self._time():
                io = self.board["_ApIO"]("BLUE", 5.0)
            io.close()
            vm.return_camera.assert_called_once()
            closed.assert_not_called()
            # 保持（闭环在夹取位结束）→ 释放时同样归还
            with self._time():
                io = self.board["_ApIO"]("BLUE", 5.0)
            io.hold()
            self.assertTrue(self.board["_HUD"]["lent"])
            self.assertTrue(self.board["_hud_release"]())
            self.assertEqual(vm.return_camera.call_count, 2)
            closed.assert_not_called()

    def test_compacted_board_source_behaves_the_same(self):
        self.assertEqual(ap.compact_source("def f():\n    # 注释\n    x = '#a'  # 尾注释\n\n    return x\n"),
                         "def f():\n x = '#a'\n return x\n")
        source, tag = ap.board_source()
        self.assertLess(len(source.encode("utf-8")), 50000)     # 只在板上没有同版本时粘贴（按哈希缓存）
        ns = {}
        exec(compile(source, "board", "exec"), ns)
        preview, clock, display = servo_hud.preview_namespace(fonts=False)
        ns["_hmods"] = preview["_hmods"]
        hud = ns["_Hud"](True)
        hud.control(_params(), "BLUE")
        for ev in json.loads(RECORD.read_text(encoding="utf-8"))["servo"]["events"][:8]:
            hud.event(ev)
            hud.tick(force=True)
        self.assertTrue(hud.ok, hud.error)
        self.assertEqual(len(tag), 12)

    def test_repasting_keeps_a_held_session(self):
        # _ap_back 会再粘贴一遍代码：保持中的相机会话与 LCD 标志不能被清掉
        self.board["_HUD"] = {"s": "held", "hud": None, "lent": True}
        self.board["_vs_lcd_on"] = True
        exec(compile(COMMON + servo_hud.HUD, "board", "exec"), self.board)
        self.assertEqual(self.board["_HUD"], {"s": "held", "hud": None, "lent": True})
        self.assertTrue(self.board["_vs_lcd_on"])


class VisionMainLendTests(unittest.TestCase):
    """vision_main：借出期间识别循环不取帧、不画 OSD，归还后继续；会话关闭后不能再借。"""

    @classmethod
    def setUpClass(cls):
        sys.path.insert(0, str(VISION_ROOT))
        names = ("image", "media", "media.sensor", "media.display", "media.media")
        fake = {name: types.ModuleType(name) for name in names}
        with mock.patch.dict(sys.modules, fake):
            spec = importlib.util.spec_from_file_location("lend_color_detect", VISION_ROOT / "color_detect.py")
            detector = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(detector)
        fake["color_detect"] = detector
        with mock.patch.dict(sys.modules, fake):
            spec = importlib.util.spec_from_file_location("lend_vision_main", VISION_ROOT / "main.py")
            cls.Main = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(cls.Main)

    def test_lend_pauses_the_loop_and_return_resumes_it(self):
        main = self.Main

        class Detector:
            sensor = object()
            snaps = 0

            def snapshot(self):
                Detector.snaps += 1
                time.sleep(.005)
                return object()

            def detect(self, img, ts):
                return []

            def diagnostics(self):
                return {"stable_state": "SEARCH"}

            def draw(self, detections, fps):
                return None

            def show(self, osd):
                pass

            def deinit(self):
                pass

        class Fps:
            def tick(self):
                pass

            def fps(self):
                return 0.0

        session = main.VisionSession()
        session.prepared, session.detector = True, Detector()
        fake_time = types.SimpleNamespace(clock=Fps, sleep_ms=lambda ms: time.sleep(ms / 1000.0))
        fake_os = types.SimpleNamespace(exitpoint=lambda *a: None, EXITPOINT_ENABLE_SLEEP=0)
        stop = threading.Event()
        with mock.patch.object(main, "time", fake_time), mock.patch.object(main, "os", fake_os):
            worker = threading.Thread(target=session.run, kwargs={"stop_requested": stop.is_set})
            worker.start()
            try:
                deadline = time.monotonic() + 2
                while Detector.snaps < 3 and time.monotonic() < deadline:
                    time.sleep(.01)
                self.assertIs(main.lend_camera(1000), Detector.sensor)
                self.assertTrue(main.camera_lent())
                paused = Detector.snaps
                time.sleep(.1)
                self.assertEqual(Detector.snaps, paused)          # 借出期间识别循环不取帧
                main.return_camera()
                deadline = time.monotonic() + 2
                while Detector.snaps <= paused and time.monotonic() < deadline:
                    time.sleep(.01)
                self.assertGreater(Detector.snaps, paused)        # 归还后从下一帧继续
            finally:
                stop.set()
                worker.join(3)
        self.assertIsNone(main.lend_camera(100))                  # 会话已关闭


if __name__ == "__main__":
    unittest.main()
