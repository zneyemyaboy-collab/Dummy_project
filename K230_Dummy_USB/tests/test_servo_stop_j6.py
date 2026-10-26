"""10-24 晚：J6 偏差单独放宽后的 K230 / 上位机配套改动（不连设备）。

* 模式 B 实机 7 次保护停机全是 J6（直驱）被甩开：固件 J6 偏差上限单独 40°，K230 改回按起点角保持 J6；
* 回起点：J6 停在 −14° 时整条路线被跟踪安全检查拒绝 → 先只转 J6 回起点角；
* 停止按两次：第二次中断打断了板端退出流式 → 板端重发结束请求、电脑端与工作台都不再重复中断。
"""
import pathlib
import sys
import threading
import unittest
from unittest import mock

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.servo import track_servo as ts  # noqa: E402

FIRMWARE = ROOT / "firmware" / "dummy-ref-core-fw" / "Robot" / "instances"


class FirmwareLimitTests(unittest.TestCase):
    def test_j6_has_its_own_wider_tracking_limit(self):
        header = (FIRMWARE / "stream_controller.h").read_text(encoding="utf-8")
        source = (FIRMWARE / "stream_controller.cpp").read_text(encoding="utf-8")
        self.assertIn("float trackingLimit = 8.0f;", header)
        self.assertIn("float trackingLimitJ6 = 40.0f;", header)
        self.assertIn("j == kJoints - 1 ? config_.trackingLimitJ6 : config_.trackingLimit", source)

    def test_k230_holds_j6_at_the_start_angle_again(self):
        self.assertFalse(ts.TRACK_DEFAULTS["free_j6"])


class _Session:
    """StreamSession 替身：第一次 end() 在发出结束请求前被中断（与 dummy_stream.end 一样 finally 里清 active）。"""

    def __init__(self, interrupts):
        self.active, self.interrupts, self.sent_end = True, interrupts, 0

    def end(self):
        if not self.active:
            return None
        try:
            if self.interrupts:
                self.interrupts -= 1
                raise KeyboardInterrupt()
            self.sent_end += 1
        finally:
            self.active = False
        return None


class StreamEndTests(unittest.TestCase):
    def test_interrupted_end_is_resent(self):
        cls = ts.board_namespace()["_TkStreamIO"]
        io = cls.__new__(cls)
        io.ss = _Session(1)
        self.assertIsNone(io.end())
        self.assertEqual(io.ss.sent_end, 1)          # 被打断后重发了结束请求，不是空返回


class _Runner:
    def __init__(self):
        self.moves, self.armed = [], 0

    def value(self, expression, timeout=20):
        return None

    def arm(self):
        self.armed += 1

    def lock(self):
        pass

    def move(self, goal, speed, label, **kwargs):
        self.moves.append((label, [round(v, 3) for v in goal], kwargs))


class ReturnToStartTests(unittest.TestCase):
    def test_j6_is_turned_back_before_the_route(self):
        start = [0.0, -35.0, 155.0, 2.74, 5.0, 0.0]
        after = [-0.94, -42.11, 159.73, 2.74, 5.76, -13.89]        # 10-24 hold_183109 停下时
        feedback = [np.array(after), np.array(after[:5] + [0.0])]
        runner = _Runner()
        routes = []

        def route(p, a, s):
            routes.append(list(a))
            return [s]
        with mock.patch.object(ag, "_stable_joints", side_effect=lambda port: feedback.pop(0)), \
                mock.patch.object(ag, "_validate_swept_path"), \
                mock.patch.object(ts, "return_route", side_effect=route):
            ts.return_to_start(runner, None, {}, start, {}, np.eye(4))
        self.assertEqual(runner.moves[0][0], "回起点（先转回 J6）")
        self.assertEqual(runner.moves[0][1], [round(v, 3) for v in after[:5]] + [0.0])   # 只动 J6
        self.assertEqual(routes[0][5], 0.0)                         # 路线从 J6 已回正的姿态算
        self.assertEqual(runner.moves[-1][0], "回起点")

    def test_no_extra_move_when_j6_is_already_home(self):
        start = [0.0, -35.0, 155.0, 2.74, 5.0, 0.0]
        after = [-2.0, -30.0, 150.0, 2.74, 6.0, 0.2]
        runner = _Runner()
        with mock.patch.object(ag, "_stable_joints", return_value=np.array(after)), \
                mock.patch.object(ag, "_validate_swept_path"), \
                mock.patch.object(ts, "return_route", return_value=[start]):
            ts.return_to_start(runner, None, {}, start, {}, np.eye(4))
        self.assertEqual([m[0] for m in runner.moves], ["回起点"])


class _Port:
    def __init__(self):
        self.written = []

    def write(self, data):
        self.written.append(bytes(data))


class _Repl:
    """RawRepl 替身：exec 跑板端调用时交给 _board_call 设置的 _result（模拟等结果期间的中断）。"""

    def __init__(self, port):
        self.port = port

    def enter(self):
        pass

    def exit(self):
        pass

    def exec(self, code):
        if code.startswith("print('AP='"):
            return self._result(5)
        if "_TK_SRC_TAG" in code:
            return "V=%r" % ts.board_source()[1]
        return ""


class BoardCallStopTests(unittest.TestCase):
    def test_repeated_stop_sends_ctrl_c_only_once(self):
        port = _Port()
        calls = {"n": 0}

        def stream_result(repl, timeout, on_event):
            calls["n"] += 1
            if calls["n"] <= 3:                 # 第一次：用户停止；第二、三次：等结果时又按了两次
                raise KeyboardInterrupt()
            return "AP={'status': 'stopped'}"
        with mock.patch("tools.nn.fast_upload.RawRepl", _Repl), \
                mock.patch.object(ts.ap, "_stream_result", side_effect=stream_result), \
                mock.patch("builtins.print"):
            res = ts._board_call(port, "_tk_run({}, 'BLUE', 10)", timeout_s=5)
        self.assertEqual(res, {"status": "stopped"})
        self.assertEqual(port.written.count(b"\x03"), 1)


class CancelOnceTests(unittest.TestCase):
    def test_second_cancel_is_not_delivered(self):
        from workbench.link import RobotLink

        link = RobotLink.__new__(RobotLink)
        stop = threading.Event()
        thread = threading.Thread(target=stop.wait, daemon=True)
        thread.start()
        link._task_thread = thread
        delivered = []
        with mock.patch("ctypes.pythonapi.PyThreadState_SetAsyncExc",
                        side_effect=lambda ident, exc: delivered.append(ident) or 1):
            ok1, _ = link.cancel_task()
            ok2, message = link.cancel_task()
        stop.set()
        thread.join(1)
        self.assertTrue(ok1 and ok2)
        self.assertEqual(len(delivered), 1)
        self.assertIn("正在停止", message)


if __name__ == "__main__":
    unittest.main()
