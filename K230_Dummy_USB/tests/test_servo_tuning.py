"""10-24 实机后的改进（模式 B 自适应速度、J6 跟随实测、模式 A 放回原位 / J6 检查、恢复默认参数）离线测试。"""
import importlib.util
import math
import pathlib
import socket
import sys
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402
from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.servo import servo_modes as sm  # noqa: E402
from tools.servo import track_servo as ts  # noqa: E402

Q0 = list(ag.DEFAULT_BOARD_OBSERVATION_POSES[0])
BOX = {"paper_box_mm": [-120.0, -60.0, 215.0, 250.0]}
_RUNS = {}


def ahead(mm, dy=0.0):
    r5 = np.asarray(forward_kinematics(Q0)["T_base_wrist_before_j6"], float)[:3, :3]
    return ts.grip_center(Q0) + r5 @ (ts.reference_offset() + [0, 0, mm]) + np.array([0.0, dy, 0.0])


def hold_run(key, motion, adaptive):
    if key not in _RUNS:
        settings = sm.TrackSettings.for_mode(sm.MODE_HOLD, distance_mm=80.0, duration_s=10.0)
        if adaptive:
            kw = dict(settings.board_overrides(sm.MODE_HOLD), stream_max_vel=settings.max_speed_deg_s)
            cap = settings.max_speed_deg_s
        else:      # 10-24 实机时的设置：固定 8°/s、不限幅
            kw = dict(standoff_far_mm=80.0, standoff_final_mm=80.0, stream_max_vel=8.0, duration_s=10.0)
            cap = 8.0
        kw.pop("img_lag_ms", None)
        _RUNS[key] = ts.simulate(Q0, lambda t: (motion(t), 0.0), sim_kw={"speed_deg_s": cap}, **dict(BOX, **kw))
    return _RUNS[key]


class HoldTuningTests(unittest.TestCase):
    def test_defaults_differ_by_mode(self):
        self.assertEqual(sm.TrackSettings.for_mode(sm.MODE_GRASP).max_speed_deg_s, 8.0)
        hold = sm.TrackSettings.for_mode(sm.MODE_HOLD)
        self.assertEqual(hold.max_speed_deg_s, 25.0)
        self.assertEqual(hold.problems(sm.MODE_HOLD), [])
        overrides = hold.board_overrides(sm.MODE_HOLD)
        self.assertEqual((overrides["adapt_vmax"], overrides["max_axial_mm"]), (25.0, 15.0))
        self.assertTrue(set(overrides) <= set(ts.TRACK_DEFAULTS))
        self.assertNotIn("adapt_vmax", sm.TrackSettings.for_mode(sm.MODE_GRASP).board_overrides(sm.MODE_GRASP))

    def test_moving_cube_stays_in_view_with_adaptive_speed(self):
        c = ahead(80)

        def sway(t):
            return c + [0.0, 60.0 * math.sin(2 * math.pi * .3 * t / 1000.0), 0.0]

        def visible(io):
            late = [e for e in io.shown if e["t"] > 1500]
            return sum(1 for e in late if e.get("box") and e["why"] not in ("edge", "edge_follow", "miss")) / len(late)

        def median_error(io, k):
            values = sorted(abs(e["off"][k]) for e in io.shown if e["t"] > 1500 and e.get("off"))
            return values[len(values) // 2]

        old = hold_run("old", sway, False)[1]
        new = hold_run("new", sway, True)[1]
        self.assertGreater(visible(new), .95)
        # 中速横移（峰值 113 mm/s）：横向、距离误差都比固定 8°/s 小一半左右
        self.assertLess(median_error(new, 1), .7 * median_error(old, 1))
        self.assertLess(median_error(new, 0), .7 * median_error(old, 0))

    def test_still_cube_keeps_the_speed_cap_low(self):
        c = ahead(80, 10.0)
        res, io, p = hold_run("still", lambda t: c, True)
        late = [cmd for t, cmd, q in io.sent if t > 4000]
        steps = [max(abs(a - b) for a, b in zip(x, y)) for x, y in zip(late, late[1:])]
        self.assertLess(max(steps or [0.0]), 1.0)                 # 静止时每帧小步，不来回大动
        self.assertLess(res["vgov_max"], 26.0)


class _State:
    def __init__(self, joints):
        self.joints = joints


class _Session:
    def __init__(self, joints):
        self.last_state = _State(joints)
        self.sent = []

    def exchange(self, q, v=None):
        self.sent.append((list(q), None if v is None else list(v)))
        return type("S", (), {"rejected": False})()


class _Time:
    def ticks_us(self):
        return 1_000_000

    def ticks_diff(self, a, b):
        return a - b + 100_000


class FreeJ6Tests(unittest.TestCase):
    def _io(self, free):
        cls = ts.board_namespace()["_TkStreamIO"]
        io = cls.__new__(cls)
        io.p = {"free_j6": free, "stream_max_vel": 25.0, "stream_ff": .5, "joints": [0, 1, 2, 4]}
        io.ss = _Session([1.0, -30.0, 150.0, 2.7, 5.0, -9.5])
        io.time = _Time()
        io.q_send, io.v_send, io.t_send, io.t_x = [0.0, -30.0, 150.0, 2.7, 5.0, 0.0], [0.0] * 6, 0, 0
        io.sends = io.idles = io.rejects = io.fallbacks = io.keepalives = 0
        return io

    def test_j6_target_follows_the_measured_angle(self):
        io = self._io(True)
        io.send([1.5, -29.0, 149.0, 2.7, 5.5, 0.0])
        q, v = io.ss.sent[-1]
        self.assertEqual(q[5], -9.5)               # 不再硬拉回 0°（10-24 实机被甩到 −9～−11° 触发保护停机）
        self.assertEqual(v[5], 0.0)
        io.idle(None)
        self.assertEqual(io.ss.sent[-1][0][5], -9.5)

    def test_j6_can_still_be_commanded_when_not_free(self):
        io = self._io(False)
        io.send([1.5, -29.0, 149.0, 2.7, 5.5, 3.0])
        self.assertEqual(io.ss.sent[-1][0][5], 3.0)


class DirectGraspChecksTests(unittest.TestCase):
    def test_place_at_source_routing(self):
        with mock.patch.object(ag, "require_no_board_alignment_hold"), \
                mock.patch("serial.Serial", side_effect=AssertionError("不应打开串口")):
            with self.assertRaises(ValueError):
                ag.run("COM_NONE", "BLUE", execute=True, operator_override=True, place_at_source=True, acquire="track")
            with self.assertRaises(ValueError):
                ag.run("COM_NONE", "BLUE", execute=True, operator_override=True, place_at_source=True,
                       acquire="servo", place_joints_deg=[0, -75, 180, 0, 0, 0])

    def test_source_place_words(self):
        self.assertIn("原位", sm.PLACE_AT_SOURCE)


@unittest.skipUnless(importlib.util.find_spec("viser") is not None, "需要 viser（工作台虚拟环境）")
class ResetButtonTests(unittest.TestCase):
    def test_reset_restores_the_current_mode_defaults(self):
        from workbench.app import SERVO_MODES, WorkbenchApp
        from workbench.link import RobotLink
        from workbench.simulator import SimulatedK230Serial

        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        link = RobotLink("SIM", serial_factory=SimulatedK230Serial, simulated=True)
        try:
            app = WorkbenchApp(link, port=port)
            self.assertEqual(app.vs_speed.value, 8.0)                   # 模式 A 默认
            labels = dict((v, k) for k, v in SERVO_MODES)
            app.vs_mode.value = labels["hold"]
            app._on_servo_mode(None)
            self.assertEqual(app.vs_speed.value, 25.0)                  # 没改过：跟着换成模式 B 默认
            app.vs_speed.value, app.vs_stable.value = 12.0, 2.5
            with mock.patch.object(app, "_notify"):
                app._on_servo_reset(type("E", (), {"client": None})())
            self.assertEqual((app.vs_speed.value, app.vs_stable.value), (25.0, sm.TrackSettings().stable_s))
            self.assertEqual(app.vs_place.value, "原位")
            # 某块面板刷新出错：记一条日志、本帧跳过，渲染线程不退出
            self.assertFalse(app._guarded("测试面板", lambda: 1 / 0))
            self.assertTrue(any("界面刷新出错（测试面板）" in entry.text for entry in link.logs.since(0)))
            app.server.stop()
        finally:
            link.close()


if __name__ == "__main__":
    unittest.main()
