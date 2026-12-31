"""主动臂实时通道（tools/servo/tele_stream.py）离线测试：板端循环 + Python 版主控流式模型。"""
import ast
import math
import pathlib
import socket
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.servo import tele_stream as tl  # noqa: E402
from tools.servo import track_servo as ts  # noqa: E402
from workbench import leader as leader_arm  # noqa: E402
from workbench.app import WorkbenchApp  # noqa: E402
from workbench.link import RobotLink  # noqa: E402
from workbench.simulator import SimulatedK230Serial  # noqa: E402

Q0 = [float(v) for v in ag.DEFAULT_BOARD_OBSERVATION_POSES[0]]
NS = tl.board_namespace()
_CACHE = {}


def params(**overrides):
    if "board" not in _CACHE:
        _CACHE["board"] = ts.load_board_transform()
        _CACHE["profile"] = ts.sim_profile()
    settings = overrides.pop("settings", None) or tl.TeleSettings(duration_s=60.0)
    return tl.tele_params(overrides.pop("q0", Q0), _CACHE["board"], _CACHE["profile"], settings, **overrides)


class State:
    def __init__(self, joints, rejected=False, halted=False, fault=0, error=0.0):
        self.joints, self.rejected, self.halted, self.fault = list(joints), rejected, halted, fault
        self.tracking_error_deg = error


class Firmware:
    """主控流式模型：200 Hz 外推、限速限加速度、目标离参考 > 5° 拒收、看门狗、跟踪偏差停机、电机一阶滞后。"""

    DT = .005

    def __init__(self, q, p, tau=.08):
        self.ref = np.array(q, float)
        self.vel = np.zeros(6)
        self.meas = np.array(q, float)
        self.q_k, self.v_k = np.array(q, float), np.zeros(6)
        self.t, self.t_k, self.t_feed = 0.0, 0.0, 0.0
        self.max_vel, self.max_acc = p["stream_max_vel"], p["stream_max_acc"]
        self.timeout = p["stream_timeout_ms"] / 1000.0
        self.tau = tau
        self.halted, self.fault, self.rejects = False, 0, 0
        self.peak_vel = 0.0
        self.slip = None                   # (起始 s, 结束 s, °/s)：这段时间 J6 不听指令、被甩着走

    def advance(self, to_s):
        while self.t + self.DT <= to_s:
            self.t += self.DT
            goal = self.ref if self.halted else self.q_k + self.v_k * min(self.t - self.t_k, .05)
            err = goal - self.ref
            want = np.clip(np.sign(err) * np.sqrt(2.0 * self.max_acc * np.abs(err)), -self.max_vel, self.max_vel)
            if self.halted:
                want = np.zeros(6)
            self.vel += np.clip(want - self.vel, -self.max_acc * self.DT, self.max_acc * self.DT)
            self.ref += self.vel * self.DT
            self.peak_vel = max(self.peak_vel, float(np.max(np.abs(self.vel))))
            j6 = self.meas[5]
            self.meas += (self.ref - self.meas) * (1.0 - math.exp(-self.DT / self.tau))
            if self.slip is not None and self.slip[0] <= self.t < self.slip[1]:
                self.meas[5] = j6 + self.slip[2] * self.DT
            if self.halted:
                continue
            if self.t - self.t_feed > self.timeout:
                self.halted, self.fault = True, 1
            elif (np.max(np.abs(self.meas[:5] - self.ref[:5])) > 8.0 or abs(self.meas[5] - self.ref[5]) > 40.0):
                self.halted, self.fault = True, 3

    def state(self, rejected=False):
        return State(self.meas, rejected, self.halted, self.fault, float(np.max(np.abs(self.meas[:5] - self.ref[:5]))))

    def exchange(self, q, v):
        q = np.asarray(q, float)
        if np.max(np.abs(q - self.ref)) > 5.0:
            self.rejects += 1
            return self.state(rejected=True)
        self.q_k, self.v_k, self.t_k, self.t_feed = q, np.asarray(v, float), self.t, self.t
        return self.state()


class TightFirmware(Firmware):
    """跟得最紧的主控（最坏情况）：参考按目标自身的速度贴着目标走，目标突然停下才按加速度上限刹车，多走 v²/2a。
    默认模型的参考一直落后目标，挡住时不超调；11-05 现场面板 25 mm（板端 39.7）却实测到 32 mm。"""

    def __init__(self, q, p, tau=.08):
        super().__init__(q, p, tau)
        self.ff = p["stream_ff"]

    def advance(self, to_s):
        while self.t + self.DT <= to_s:
            self.t += self.DT
            goal = self.q_k + self.v_k * min(self.t - self.t_k, .05)
            want = np.zeros(6) if self.halted else np.clip(
                self.v_k / self.ff + 20.0 * (goal - self.ref), -self.max_vel, self.max_vel)
            self.vel += np.clip(want - self.vel, -self.max_acc * self.DT, self.max_acc * self.DT)
            self.ref += self.vel * self.DT
            self.meas += (self.ref - self.meas) * (1.0 - math.exp(-self.DT / self.tau))
            if not self.halted and self.t - self.t_feed > self.timeout:
                self.halted, self.fault = True, 1


def lowest(p, firmware):
    """记下主控参考和电机的最低离桌高度（与板端同一口径）。"""
    height = tl.grip_height_fn(p, NS)
    lows = {"ref": float("inf"), "meas": float("inf")}
    advance = firmware.advance

    def watched(to_s):
        advance(to_s)
        lows["ref"] = min(lows["ref"], height(firmware.ref))
        lows["meas"] = min(lows["meas"], height(firmware.meas))

    firmware.advance = watched
    return lows, height


class SimIO:
    """板端循环的 IO：source(t_ms) 给这一时刻到达的帧行，时间按读写开销前进。"""

    EXCHANGE_MS, EVENT_MS = 3, 6

    def __init__(self, p, source, firmware=None, **fw):
        self.p, self.source = p, source
        self.t = 0
        self.fw = firmware or Firmware(p["q0"], p, **fw)
        self.events, self.sent, self.grips = [], [], []
        self.armed = self.ended = self.drained = False

    def _spend(self, n):
        self.t += n
        self.fw.advance(self.t / 1000.0)

    def ms(self):
        return self.t

    def us(self):
        return self.t * 1000

    def sleep_ms(self, n):
        self._spend(n)

    def out(self, text):
        self.events.append(ast.literal_eval(text[len("APEV "):]))
        self._spend(self.EVENT_MS)

    def lines(self):
        return self.source(self.t)

    def begin(self):
        return self.fw.state()

    def exchange(self, q, v):
        self._spend(self.EXCHANGE_MS)
        self.sent.append((self.t, list(q), list(v)))
        return self.fw.exchange(q, v)

    def grip(self, us):
        self.grips.append((self.t, us))

    def arm(self):
        self.armed = True

    def disarm(self):
        self.armed = False

    def end(self):
        self.ended = True
        return "IDLE"

    def last_joints(self):
        return self.fw.meas.tolist()

    def drain(self):
        self.drained = True


def line(seq, q, grip=-1):
    return tl.encode_frame(seq, q, grip).decode().strip()


def stream(goal_at, *, rate_hz=40.0, until_ms=None, stop_ms=None, grip=-1):
    """帧源：goal_at(t 秒) → 关节；until_ms 后不再发帧（断线）；stop_ms 时发停止帧。"""
    state = {"next": 0.0, "seq": 0}

    def source(t):
        out = []
        while t >= state["next"]:
            at = state["next"]
            state["next"] += 1000.0 / rate_hz
            if stop_ms is not None and at >= stop_ms:
                out.append("X")
                break
            if until_ms is not None and at >= until_ms:
                continue
            state["seq"] += 1
            out.append(line(state["seq"], goal_at(at / 1000.0), grip(at) if callable(grip) else grip))
        return out

    return source


def run(source, p=None, **fw):
    p = p or params()
    io = SimIO(p, source, **fw)
    return NS["_tl_loop"](p, io), io


def offset(*d):
    return [Q0[i] + (d[i] if i < len(d) else 0.0) for i in range(6)]


class FrameTests(unittest.TestCase):
    def test_round_trip(self):
        q = [1.5, -75.0, 179.99, 0.0, -15.25, 360.0]
        seq, joints, grip = NS["_tl_parse"](line(77, q, 640))
        self.assertEqual((seq, grip), (77, 640))
        np.testing.assert_allclose(joints, q, atol=.005)

    def test_frame_keeps_clear_of_ctrl_c_and_ends_with_filler(self):
        frame = tl.encode_frame(1, Q0, -1)
        self.assertNotIn(b"\x03", frame)
        self.assertTrue(frame.endswith(b"\n" * 8), "补 4 个以上字节才不会卡在串口 FIFO 里")

    def test_damaged_frames_are_refused(self):
        good = line(5, Q0, 100)
        fields = good.split()
        fields[2] = str(int(fields[2]) + 1)
        for bad in (" ".join(fields), good[:-3], "", "hello", "1 2 3 4 5 6 7 8 x", good + " 1"):
            self.assertIsNone(NS["_tl_parse"](bad), bad)


class StepTests(unittest.TestCase):
    @staticmethod
    def step(q, goal, cap=20.0, acc=1e6, dt=.025, meas=None, lead=4.0, line=False, vc=None, vg=None, lead6=15.0):
        return NS["_tl_step"](q, vc or [0.0] * 6, goal, vg or [0.0] * 6, cap, acc, dt, q if meas is None else meas,
                              lead, line, lead6)

    def test_sync_step_keeps_the_straight_line_and_the_speed_limit(self):
        out, _ = self.step([0.0] * 6, [30.0, 15.0, 0.0, 0.0, 0.0, 0.0], line=True)
        self.assertAlmostEqual(out[0], .5)
        self.assertAlmostEqual(out[1], .25)

    def test_sync_stays_on_the_line_while_accelerating(self):
        out, _ = self.step([0.0] * 6, [30.0, 15.0, 0.0, 0.0, 0.0, 0.0], acc=100.0, line=True)
        self.assertAlmostEqual(out[1] / out[0], .5)

    def test_follow_step_limits_each_joint_on_its_own(self):
        out, _ = self.step([0.0] * 6, [30.0, .2, 0.0, 0.0, 0.0, -90.0])
        self.assertAlmostEqual(out[0], .5)
        self.assertAlmostEqual(out[1], .2, msg="落后的关节不拖慢别的关节")
        self.assertAlmostEqual(out[5], -.5)

    def test_j6_inside_its_window_ignores_the_measurement(self):
        out, _ = self.step([0.0] * 6, [0.0] * 6, meas=[0.0, 0.0, 0.0, 0.0, 0.0, -10.0])
        self.assertAlmostEqual(out[5], 0.0)

    def test_flung_j6_pulls_the_reference_along_at_the_speed_limit(self):
        out, vel = self.step([0.0] * 6, [0.0] * 6, cap=15.0, meas=[0.0, 0.0, 0.0, 0.0, 0.0, -40.0])
        self.assertAlmostEqual(out[5], -15.0 * .025, msg="不能一步跳过去：超 5° 主控拒收")
        self.assertAlmostEqual(vel[5], -15.0)

    def test_long_gap_does_not_turn_into_a_big_step(self):
        out, _ = self.step([0.0] * 6, [30.0, 0.0, 0.0, 0.0, 0.0, 0.0], dt=2.0)
        self.assertAlmostEqual(out[0], 1.0)

    def test_acceleration_is_limited(self):
        _, vel = self.step([0.0] * 6, [0.0] * 5 + [30.0], acc=100.0)
        self.assertAlmostEqual(vel[5], 2.5)
        _, vel = self.step([0.0] * 6, [0.0] * 5 + [-30.0], acc=100.0, vc=[0.0] * 5 + [15.0])
        self.assertAlmostEqual(vel[5], 12.5, msg="反向时也按加速度减速")

    def test_brakes_before_the_goal_without_overshoot(self):
        q, vc = [0.0] * 6, [0.0] * 6
        goal = [10.0] + [0.0] * 5
        peak = 0.0
        for _ in range(200):
            q, vc = self.step(q, goal, cap=20.0, acc=100.0, vc=vc)
            peak = max(peak, q[0])
        self.assertAlmostEqual(q[0], 10.0, places=3)
        self.assertLess(peak, 10.3)

    def test_goal_speed_removes_the_braking_lag(self):
        # 目标匀速 10 °/s：只按“刹得住”算会落后 v²/2a = 0.5°，叠加目标速度后贴住
        def chase(use_vg):
            q, vc, t = [0.0] * 6, [0.0] * 6, 0.0
            for _ in range(200):
                t += .025
                goal = [10.0 * t] + [0.0] * 5
                q, vc = self.step(q, goal, acc=100.0, vc=vc, lead=100.0, vg=[10.0 if use_vg else 0.0] + [0.0] * 5)
            return goal[0] - q[0]

        self.assertGreater(chase(False), .2)
        self.assertLess(chase(True), .05)

    def test_target_stays_within_the_lead_of_the_measurement(self):
        q, meas = [10.0] + [0.0] * 5, [5.0] + [0.0] * 5
        out, vel = self.step(q, [30.0, 0.0, 0.0, 0.0, 0.0, 0.0], dt=.05, meas=meas)
        self.assertAlmostEqual(out[0], 9.0)
        self.assertEqual(vel[0], 0.0, "lead 收紧把目标往回拉时不发反向前馈速度")

    def test_j6_is_not_pulled_back_to_its_measurement(self):
        q, meas = [0.0] * 5 + [30.0], [0.0] * 5 + [20.0]       # 窗口内不钳：J6 反馈一跳就是几度
        out, _ = self.step(q, [0.0] * 5 + [31.0], dt=.05, meas=meas)
        self.assertAlmostEqual(out[5], 31.0)

    def test_tiny_gap_is_safe(self):
        out, _ = self.step([0.0] * 6, [1.0] + [0.0] * 5, dt=0.0)
        self.assertLessEqual(abs(out[0]), .05)

    def test_joint_limit_only_clamps_that_joint(self):
        p = params()
        q = NS["_tl_clamp"](p, [0.0, -80.0, 185.0, 0.0, 0.0, 1000.0])
        self.assertAlmostEqual(q[1], -75.0 + 2.51)
        self.assertAlmostEqual(q[2], 180.0 - 2.51)
        self.assertAlmostEqual(q[5], 720.0 - 2.51)
        self.assertEqual(q[0], 0.0)


class LoopTests(unittest.TestCase):
    def test_syncs_slowly_then_follows(self):
        goal = offset(16.0)
        res, io = run(stream(lambda t: goal, stop_ms=4000))
        self.assertEqual((res["why"], res["status"]), ("stop", "done"))
        sync = [e for e in io.events if e["s"] == "S"]
        self.assertTrue(sync, "应当先同步")
        self.assertTrue(any(e["s"] == "F" for e in io.events))
        # 差 16°、到 2° 以内转跟随：按 8 °/s 约 1.75 s
        self.assertGreater(res["sync_ms"], 1500)
        self.assertLess(res["sync_ms"], 2300)
        self.assertLess(abs(io.fw.meas[0] - goal[0]), .3)
        self.assertEqual(res["rejects"], 0)
        self.assertFalse(io.fw.halted)

    def test_follow_never_exceeds_the_speed_limit(self):
        p = params(settings=tl.TeleSettings(max_speed_deg_s=15.0, duration_s=60.0))
        # 同步后目标突跳 25°：板端按 15 °/s 走，不随目标跳
        res, io = run(stream(lambda t: offset(0.0 if t < 1.0 else 25.0), stop_ms=4000), p)
        moves = [(b[0] - a[0], abs(b[1][0] - a[1][0])) for a, b in zip(io.sent, io.sent[1:])]
        self.assertLessEqual(max(d / max(ms, 1) * 1000.0 for ms, d in moves if ms >= 15), 15.0 * 1.05)
        self.assertLess(io.fw.peak_vel, p["stream_max_vel"] + 1e-6)
        self.assertEqual(res["rejects"], 0)

    def test_fast_j6_reversals_are_not_rejected(self):
        # 11-05 回放：J6 只限速时急加减速，主控参考落后目标超过 5° 被拒收
        p = params(settings=tl.TeleSettings(max_speed_deg_s=45.0, max_acc_deg_s2=200.0, duration_s=60.0))

        def goal(t):
            return offset(0.0, 0.0, 0.0, 0.0, 0.0, 60.0 * (1.0 if int(t / 1.5) % 2 else -1.0))

        res, io = run(stream(goal, stop_ms=15000), p)
        self.assertEqual(res["rejects"], 0)
        self.assertFalse(io.fw.halted)

    def flung_j6(self, **overrides):
        # 11-05 现场：J6 约 1.5 s 被甩开 44°，目标不动，差到 41° 主控保护停机
        p = dict(params(settings=tl.TeleSettings(duration_s=60.0)), **overrides)
        firmware = Firmware(p["q0"], p)
        firmware.slip = (1.0, 2.5, -30.0)
        return run(stream(lambda t: offset(0.0), stop_ms=6000), p, firmware=firmware)

    def test_flung_j6_does_not_halt_the_arm(self):
        res, io = self.flung_j6()
        self.assertFalse(io.fw.halted)
        self.assertEqual(res["rejects"], 0)
        self.assertLess(abs(io.fw.meas[5] - offset(0.0)[5]), .5, "甩完自己转回目标")

    def test_flung_j6_halts_without_the_window(self):
        # 模型自检：不钳时确实复现现场的停机
        _, io = self.flung_j6(j6_lead_deg=1e9)
        self.assertEqual(io.fw.fault, 3)

    def test_tracks_a_moving_target_with_small_lag(self):
        def goal(t):
            return offset(10.0 * math.sin(2.0 * math.pi * t / 6.0), 5.0 * math.sin(2.0 * math.pi * t / 4.0))

        res, io = run(stream(goal, stop_ms=12000))
        self.assertEqual(res["rejects"], 0)
        self.assertEqual(res["limits"], {})
        self.assertFalse(io.fw.halted)
        # 模型里电机滞后 80 ms、加上主控参考，共约 150 ms；末尾正是最高速（10.5 °/s）
        self.assertLess(float(np.max(np.abs(io.fw.meas[:2] - goal(12.0)[:2]))), 2.0)

    def test_link_loss_holds_then_ends_without_tripping_the_watchdog(self):
        res, io = run(stream(lambda t: offset(1.0 + 3.0 * t), until_ms=3000))
        self.assertEqual((res["why"], res["status"]), ("link", "aborted"))
        self.assertGreater(res["elapsed_ms"], 3900)
        self.assertLess(res["elapsed_ms"], 4200)
        self.assertGreater(res["holds"], 20)
        self.assertFalse(io.fw.halted)
        # 断线 stale_ms 之后目标不再动
        tail = [q for t, q, _ in io.sent if t > 3300]
        self.assertLess(max(abs(a[0] - tail[0][0]) for a in tail), 1e-9)

    def test_no_first_frame_ends_without_moving(self):
        res, io = run(lambda t: [])
        self.assertEqual(res["why"], "no_frame")
        self.assertEqual(max(abs(q[i] - Q0[i]) for _, q, _ in io.sent for i in range(6)), 0.0)
        self.assertFalse(io.fw.halted)

    def test_sync_timeout_ends(self):
        p = params(sync_timeout_ms=1000)
        res, _ = run(stream(lambda t: offset(60.0)), p)
        self.assertEqual(res["why"], "sync_timeout")

    def test_duration_ends_the_session(self):
        p = params(duration_ms=2000)
        res, _ = run(stream(lambda t: Q0), p)
        self.assertEqual((res["why"], res["status"]), ("time", "done"))

    def test_end_event_comes_out_before_the_loop_returns(self):
        _, io = run(stream(lambda t: Q0, stop_ms=500))
        self.assertEqual(io.events[0]["s"], "W")
        self.assertEqual((io.events[-1]["s"], io.events[-1]["why"]), ("E", "stop"))

    def test_bad_old_frames_do_not_move_the_arm(self):
        far = offset(40.0)
        lines = {0: [line(5, Q0)], 200: [line(5, far), line(3, far)],
                 400: ["1 2 3", line(6, far)[:-1] + "0"], 600: ["X"]}

        def source(t):
            out = []
            for at in sorted(lines):
                if at <= t:
                    out += lines.pop(at)
            return out

        res, io = run(source)
        self.assertEqual((res["frames"], res["old"], res["bad"]), (1, 2, 2))
        self.assertLess(max(abs(q[0] - Q0[0]) for _, q, _ in io.sent), 1e-9)

    def test_newest_of_a_burst_wins(self):
        burst = [line(1, offset(1.0)), line(2, offset(1.5)), line(3, Q0)]
        sent = {"done": False}

        def source(t):
            if not sent["done"]:
                sent["done"] = True
                return burst
            return ["X"] if t > 500 else []

        res, io = run(source)
        self.assertEqual(res["seq"], 3)
        self.assertLess(max(abs(q[0] - Q0[0]) for _, q, _ in io.sent), 1e-9)

    def test_rejected_target_gets_a_hold_straight_away(self):
        class Rejecting(Firmware):
            count = 0

            def exchange(self, q, v):
                Rejecting.count += 1
                if Rejecting.count == 30:
                    self.rejects += 1
                    return self.state(rejected=True)
                return Firmware.exchange(self, q, v)

        p = params()
        fw = Rejecting(Q0, p)
        io = SimIO(p, stream(lambda t: offset(10.0 * t), stop_ms=2000), firmware=fw)
        res = NS["_tl_loop"](p, io)
        self.assertEqual(res["rejects"], 1)
        hold = io.sent[30]
        self.assertEqual(hold[2], [0.0] * 6)
        self.assertLess(abs(hold[1][0] - io.sent[29][1][0]), 5.0, "保持包取实测，离刚被拒的目标不远")
        self.assertFalse(io.fw.halted)

    def test_firmware_halt_ends_the_session(self):
        class Halting(Firmware):
            def exchange(self, q, v):
                state = Firmware.exchange(self, q, v)
                if self.t > .5:
                    state.halted, state.fault = True, 3
                return state

        p = params()
        res = NS["_tl_loop"](p, SimIO(p, stream(lambda t: Q0), firmware=Halting(Q0, p)))
        self.assertEqual((res["why"], res["status"], res["fault"]), ("halted", "halted", 3))

    def test_arm_stays_above_the_table_when_the_target_dives(self):
        p = params()
        res, io = run(stream(lambda t: offset(0.0, 5.0 * t), stop_ms=14000), p)
        self.assertIn("height", res["limits"])
        for _, q, _ in io.sent:
            self.assertIsNone(NS["_tk_check"](p, q, q))
        last = list(io.sent[-1][1])
        lower = list(last)
        lower[1] += 1.0
        self.assertEqual(NS["_tk_check"](p, lower, last), "height", "应当一直走到高度下限附近才停")

    def press(self, floor, speed):
        """夹爪保持朝下（J2 加多少 J5 减多少）往桌面压，压到目标比桌面还低再按住不动；主控跟得最紧。"""
        settings = tl.TeleSettings(min_height_mm=floor, max_speed_deg_s=speed, duration_s=60.0)
        p = params(settings=settings)
        firmware = TightFirmware(p["q0"], p)
        lows, height = lowest(p, firmware)
        res = NS["_tl_loop"](p, SimIO(p, stream(lambda t: offset(0.0, min(speed * t, 100.0), 0.0, 0.0,
                                                                 -min(speed * t, 100.0)),
                                                stop_ms=14000), firmware=firmware))
        self.assertEqual((res["rejects"], res["why"]), (0, "stop"))
        return res, lows, height(firmware.ref)

    def test_brakes_onto_the_floor_even_when_the_firmware_tracks_tightly(self):
        # 板端按刹车落点停步：主控贴着目标走、目标一停按加速度上限刹车，也不穿过下限，而且贴着下限停。
        # 11-05 之前是固定余量：面板 60 mm 时真机停在约 75 mm
        for speed in (15.0, 30.0):
            res, lows, final = self.press(40.0, speed)
            self.assertIn("height", res["limits"])
            self.assertGreaterEqual(min(lows.values()), 39.0, speed)
            self.assertLess(final, 43.0, speed)

    def test_collision_envelope_still_guards_below_it(self):
        # 下限拉到最低时，手指包络离桌 10 mm（2 间隙 + 8 几何不确定度）先挡住：夹爪中心停在约 35 mm
        res, lows, final = self.press(tl.MIN_FLOOR_MM, 30.0)
        self.assertIn("clearance", res["limits"])
        self.assertGreaterEqual(min(lows.values()), tl.MIN_FLOOR_MM)
        self.assertLess(final, 45.0)

    def test_other_joints_keep_following_along_the_limit(self):
        p = params()
        res, io = run(stream(lambda t: offset(0.0, 5.0 * t) if t < 12.0 else offset(4.0 * (t - 12.0), 60.0),
                             stop_ms=17000), p)
        self.assertIn("height", res["limits"])
        self.assertGreater(io.sent[-1][1][0], 15.0, "J2 压在下限时 J1 仍要跟")

    def test_limit_clears_when_the_target_comes_back(self):
        p = params()

        def goal(t):
            return offset(0.0, 5.0 * t) if t < 10.0 else offset(0.0)

        res, io = run(stream(goal, stop_ms=18000), p)
        self.assertIn("height", res["limits"])
        self.assertLess(float(np.max(np.abs(io.fw.meas - np.array(Q0)))), .5)

    def test_brakes_onto_clearance_envelope_without_overshoot(self):
        from canmv import retreat_safety as rs
        settings = tl.TeleSettings(min_height_mm=10.0, max_speed_deg_s=40.0, max_acc_deg_s2=150.0, duration_s=60.0)
        p = params(settings=settings)
        fw = TightFirmware(p["q0"], p)
        min_clr = [999.0]
        orig = fw.advance

        def track_clr(to_s):
            orig(to_s)
            c = rs.check_pose(fw.ref.tolist(), p["board"], p["profile"], 0.0)["minimum_tool_board_clearance_mm"]
            if c < min_clr[0]:
                min_clr[0] = c

        fw.advance = track_clr
        goal = lambda t: [Q0[0], Q0[1] + min(40.0 * t, 110.0), Q0[2] - min(40.0 * t, 120.0),
                          Q0[3], Q0[4] + min(25.0 * t, 60.0), Q0[5]]
        res = NS["_tl_loop"](p, SimIO(p, stream(goal, stop_ms=8000), firmware=fw))
        self.assertEqual((res["rejects"], res["why"]), (0, "stop"))
        self.assertIn("clearance", res["limits"])
        self.assertGreaterEqual(min_clr[0], 9.8)

    def test_auto_recovers_when_starting_inside_clearance(self):
        from canmv import retreat_safety as rs
        q_stuck = [2.5, 67.5, 37.5, 8.0, 52.5, 8.5]
        leader_home = [4.1, -75.0, 180.0, 1.8, -14.0, -2.2]
        settings = tl.TeleSettings(min_height_mm=10.0, max_speed_deg_s=40.0, max_acc_deg_s2=150.0, duration_s=60.0)
        p = params(settings=settings)
        r0 = rs.check_pose(q_stuck, p["board"], p["profile"], 0.0)
        self.assertFalse(r0["safe"], "测试起点应确实侵入离纸包络余量")
        fw = Firmware(q_stuck, p)
        io = SimIO(p, stream(lambda t: leader_home, stop_ms=4000), firmware=fw)
        res = NS["_tl_loop"](p, io)
        self.assertEqual((res["rejects"], res["why"]), (0, "stop"))
        escape_t = next((t for t, q, _ in io.sent
                         if rs.check_pose(q, p["board"], p["profile"], 0.0)["safe"]), None)
        self.assertIsNotNone(escape_t, "回拉后必须自动脱离包络受限，不能死锁")
        self.assertLess(escape_t, 1000)
        self.assertGreater(rs.check_pose(fw.meas.tolist(), p["board"], p["profile"], 0.0)
                           ["minimum_tool_board_clearance_mm"], 80.0)

    def test_blocks_deeper_penetration_when_inside_clearance(self):
        from canmv import retreat_safety as rs
        q_stuck = [2.5, 67.5, 37.5, 8.0, 52.5, 8.5]
        deeper = [2.5, 77.5, 47.5, 8.0, 62.5, 8.5]
        settings = tl.TeleSettings(min_height_mm=10.0, max_speed_deg_s=40.0, max_acc_deg_s2=150.0, duration_s=60.0)
        p = params(settings=settings)
        c0 = rs.check_pose(q_stuck, p["board"], p["profile"], 0.0)["minimum_tool_board_clearance_mm"]
        fw = Firmware(q_stuck, p)
        io = SimIO(p, stream(lambda t: deeper, stop_ms=1500), firmware=fw)
        res = NS["_tl_loop"](p, io)
        self.assertEqual((res["rejects"], res["why"]), (0, "stop"))
        min_c = min(rs.check_pose(q, p["board"], p["profile"], 0.0)["minimum_tool_board_clearance_mm"]
                    for _, q, _ in io.sent)
        self.assertGreaterEqual(min_c, c0 - 1e-6)

    def test_move_to_start_recovers_from_low_extended_pose(self):
        from canmv import retreat_safety as rs
        from tools.servo import servo_modes as sm
        p = params()
        q_stuck = [2.5, 67.5, 37.5, 8.0, 52.5, 8.5]
        steps = sm._plan_recovery_to_start(q_stuck, Q0, p["profile"], p["board"], "回主观察位")
        self.assertIsNotNone(steps)
        self.assertGreaterEqual(len(steps), 2)
        c_lift = rs.check_pose(steps[0][1].tolist(), p["board"], p["profile"], 0.0)["minimum_tool_board_clearance_mm"]
        self.assertGreaterEqual(c_lift, 25.0)
        np.testing.assert_allclose(steps[-1][1], Q0)

    def test_high_speed_tuning_passes_limits_and_brakes_safely(self):
        from canmv import retreat_safety as rs
        settings = tl.TeleSettings(min_height_mm=10.0, max_speed_deg_s=56.0, max_acc_deg_s2=260.0, duration_s=60.0)
        self.assertEqual(settings.problems(), [])
        p = params(settings=settings)
        self.assertLessEqual(p["stream_max_vel"], 60.0)
        self.assertLessEqual(p["stream_max_acc"], 300.0)
        fw = TightFirmware(p["q0"], p)
        min_clr = [999.0]
        orig = fw.advance

        def track_clr(to_s):
            orig(to_s)
            c = rs.check_pose(fw.ref.tolist(), p["board"], p["profile"], 0.0)["minimum_tool_board_clearance_mm"]
            if c < min_clr[0]:
                min_clr[0] = c

        fw.advance = track_clr
        goal = lambda t: [Q0[0], Q0[1] + min(56.0 * t, 110.0), Q0[2] - min(56.0 * t, 120.0),
                          Q0[3], Q0[4] + min(35.0 * t, 60.0), Q0[5]]
        res = NS["_tl_loop"](p, SimIO(p, stream(goal, stop_ms=7000), firmware=fw))
        self.assertEqual((res["rejects"], res["why"]), (0, "stop"))
        self.assertIn("clearance", res["limits"])
        self.assertGreaterEqual(min_clr[0], 9.5)

    def test_near_table_upward_j5_not_throttled_by_sampling_margin(self):
        from canmv import retreat_safety as rs
        q_near = [8.1, 65.5, 37.5, 2.7, 56.8, 15.2]
        settings = tl.TeleSettings(min_height_mm=10.0, max_speed_deg_s=56.0, max_acc_deg_s2=260.0, duration_s=60.0)
        p = params(settings=settings)
        c0 = rs.check_pose(q_near, p["board"], p["profile"], 0.0)["minimum_tool_board_clearance_mm"]
        self.assertGreater(c0, 10.0)
        self.assertLess(c0, 16.0)
        to = list(q_near)
        to[4] -= 1.0
        v = [0.0, 0.0, 0.0, 0.0, -30.0, 0.0]
        nxt, _ = NS["_tl_safe"](p, q_near, to, v, .8 * p["stream_max_acc"])
        self.assertLess(nxt[4], q_near[4], "贴桌边缘时上抬 J5 不应被采样余量锁住")
        c1 = rs.check_pose(nxt, p["board"], p["profile"], 0.0)["minimum_tool_board_clearance_mm"]
        self.assertGreater(c1, c0)

    def test_multi_axis_near_table_lift_not_paralyzed_by_sampling_margin(self):
        # 12-06 实机复现（tele_20261206_015642 t=259.58s）：离桌 23 mm 时六轴 55 °/s 联动抬升，
        # segment_sampling_margin 曾叠出 44 mm 假余量锁死 J2/J5 长达 1.5 s；小步中点校验应直接放行
        q = [-4.1, 39.0, 83.0, 5.8, 44.5, 37.0]
        settings = tl.TeleSettings(min_height_mm=10.0, max_speed_deg_s=58.0, max_acc_deg_s2=240.0, duration_s=60.0)
        p = params(settings=settings)
        to = [-3.6, 37.9, 84.1, 4.7, 43.4, 35.9]
        v = [25.0, -55.0, 55.0, -55.0, -55.0, -55.0]
        nxt, _ = NS["_tl_safe"](p, q, to, v, .8 * p["stream_max_acc"])
        self.assertAlmostEqual(nxt[1], to[1], places=4, msg="近桌 23 mm 抬升时 J2 不应被假余量锁死")
        self.assertAlmostEqual(nxt[4], to[4], places=4, msg="近桌 23 mm 抬升时 J5 不应被假余量锁死")

    def test_clearance_boundary_fallback_feeds_watchdog_keepalive(self):
        # 12-08 实机复现（tele_20261208_015331）：低空擦过 clearance 边界时 _tl_safe 多轴试探累计耗时 472 ms，
        # 超过主控 300 ms 看门狗误触发故障码 1；keepalive 回调必须在多轴试探期间按 80 ms 间隔原地零速喂狗
        p = params(settings=tl.TeleSettings(min_height_mm=15.0, max_speed_deg_s=25.0, max_acc_deg_s2=100.0))
        q = [-4.0, 31.8, 78.6, -0.9, 24.2, 7.4]
        to = [-4.5, 32.5, 79.0, -1.0, 24.5, 7.0]
        v = [-10.0, 10.0, 10.0, -2.0, 5.0, -5.0]
        clock_us = [0]
        last_feed = [0]
        max_gap_us = [0]
        feeds = [0]
        orig_ok = NS["_tl_ok"]

        def slow_ok(*a, **kw):
            clock_us[0] += 55000  # 模拟板端一次 3D 包络检测耗时 55 ms
            return "clearance"

        def ka():
            gap = clock_us[0] - last_feed[0]
            if gap >= 80000:
                if gap > max_gap_us[0]:
                    max_gap_us[0] = gap
                last_feed[0] = clock_us[0]
                feeds[0] += 1

        NS["_tl_ok"] = slow_ok
        try:
            NS["_tl_safe"](p, q, to, v, 80.0, ka)
        finally:
            NS["_tl_ok"] = orig_ok
        self.assertGreaterEqual(feeds[0], 3, "多轴试探超过 300 ms 时必须多次触发零速喂狗")
        self.assertLess(max_gap_us[0], 200000, f"喂狗间隔必须远低于 300 ms 看门狗：{max_gap_us[0]/1000:.1f} ms")

    def test_gripper_i2c_oserror_does_not_abort_session(self):
        # 12-06 实机：PCA9685 偶发 OSError(1,) 不应抛出中断整场跟随
        io = object.__new__(NS["_TlIO"])
        io.time = SimpleNamespace(sleep_us=lambda _: None)
        calls = []

        def fake_write(us):
            calls.append(us)
            raise OSError(1)

        fake_local = SimpleNamespace(_write_pulse=fake_write)
        with mock.patch.dict(sys.modules, {"local_gripper": fake_local}):
            self.assertFalse(io.grip(1500))
        self.assertEqual(len(calls), 1, "遇 OSError 只能尝试一次，严禁同步二次重试拖垮看门狗")

    def test_fast_4byte_ai_bitbang_gripper_normal_nack_stuck_and_brownout(self):
        # 12-07 终极修复验证：4 字节 Auto-Increment 突发写（~3.8ms）、NACK(<1ms)、SDA 拉死解锁、欠压 SLEEP 自愈
        class FakePCA9685AI:
            def __init__(self, *, present=True, stuck_pulses=0, mode1=0x00):
                self.present = present
                self.stuck_pulses = stuck_pulses
                self.regs = {0x00: mode1, 0x01: 0x04, 0xFE: 121, 0xFD: 0x00, 0x06: 0, 0x07: 0, 0x08: 0, 0x09: 0}
                self.scl = 1
                self.sda_master_low = False
                self.sda_slave_low = stuck_pulses > 0
                self.fpioa_state = {}
                self.state = "IDLE"
                self.bit_idx = 0
                self.cur_byte = 0
                self.rw = 0
                self.reg_ptr = 0
                self.tx_byte = 0
                self.scl_edges = 0

            def sda_line(self):
                return 0 if (self.sda_master_low or self.sda_slave_low) else 1

            def _on_sda_change(self, old_sda, new_sda):
                if self.scl == 1:
                    if old_sda == 1 and new_sda == 0:
                        self.state = "ADDR"
                        self.bit_idx = 0
                        self.cur_byte = 0
                        self.sda_slave_low = False
                    elif old_sda == 0 and new_sda == 1:
                        self.state = "IDLE"
                        self.sda_slave_low = False

            def set_master_sda(self, low):
                old = self.sda_line()
                self.sda_master_low = low
                new = self.sda_line()
                if old != new:
                    self._on_sda_change(old, new)

            def set_scl(self, val):
                val = 1 if val else 0
                if val == self.scl:
                    return
                self.scl = val
                if val == 1:
                    self.scl_edges += 1
                    if self.stuck_pulses > 0:
                        self.stuck_pulses -= 1
                        if self.stuck_pulses == 0:
                            self.sda_slave_low = False
                        return
                    if self.state in ("ADDR", "REG", "DATA_W"):
                        self.cur_byte = (self.cur_byte << 1) | self.sda_line()
                        self.bit_idx += 1
                    elif self.state == "DATA_R":
                        self.bit_idx += 1
                else:
                    if self.stuck_pulses > 0:
                        return
                    if self.state == "ADDR" and self.bit_idx == 8:
                        addr = self.cur_byte >> 1
                        self.rw = self.cur_byte & 1
                        if self.present and addr == 0x40:
                            self.sda_slave_low = True
                            self.state = "ACK_ADDR"
                        else:
                            self.sda_slave_low = False
                            self.state = "IDLE"
                    elif self.state == "ACK_ADDR":
                        self.sda_slave_low = False
                        self.bit_idx = 0
                        self.cur_byte = 0
                        if self.rw == 0:
                            self.state = "REG"
                        else:
                            self.tx_byte = self.regs.get(self.reg_ptr, 0)
                            self.state = "DATA_R"
                            self.sda_slave_low = ((self.tx_byte & 0x80) == 0)
                    elif self.state == "REG" and self.bit_idx == 8:
                        self.reg_ptr = self.cur_byte
                        self.sda_slave_low = True
                        self.state = "ACK_REG"
                    elif self.state == "ACK_REG":
                        self.sda_slave_low = False
                        self.bit_idx = 0
                        self.cur_byte = 0
                        self.state = "DATA_W"
                    elif self.state == "DATA_W" and self.bit_idx == 8:
                        val_w = self.cur_byte
                        if self.reg_ptr == 0x00 and (val_w & 0x80):
                            val_w &= ~0x80
                        self.regs[self.reg_ptr] = val_w
                        if self.regs.get(0x00, 0) & 0x20:
                            self.reg_ptr = (self.reg_ptr + 1) & 0xFF
                        self.sda_slave_low = True
                        self.state = "ACK_DATA"
                    elif self.state == "ACK_DATA":
                        self.sda_slave_low = False
                        self.bit_idx = 0
                        self.cur_byte = 0
                        self.state = "DATA_W"
                    elif self.state == "DATA_R":
                        if self.bit_idx < 8:
                            bit = (self.tx_byte >> (7 - self.bit_idx)) & 1
                            self.sda_slave_low = (bit == 0)
                        elif self.bit_idx == 8:
                            self.sda_slave_low = False
                            self.state = "WAIT_MACK"
                    elif self.state == "WAIT_MACK":
                        self.state = "IDLE"

            def make_machine(self):
                bus = self
                bus.pin_inits = 0
                bus.fpioa_inits = 0

                class FakeFPIOA:
                    GPIO32 = "GPIO32"
                    GPIO33 = "GPIO33"
                    IIC0_SCL = "IIC0_SCL"
                    IIC0_SDA = "IIC0_SDA"

                    def __init__(self):
                        bus.fpioa_inits += 1

                    def set_function(self, pin, fn, pu=0):
                        bus.fpioa_state[pin] = (fn, pu)

                class FakePin:
                    IN = 0
                    OUT = 1

                    def __init__(self, pin, mode):
                        bus.pin_inits += 1
                        self.pin = pin
                        self._mode = mode
                        if pin == 33 and mode == FakePin.IN:
                            bus.set_master_sda(False)

                    def mode(self, m=None):
                        if m is None:
                            return self._mode
                        self._mode = m
                        if self.pin == 33 and m == FakePin.IN:
                            bus.set_master_sda(False)

                    def value(self, v=None):
                        if v is None:
                            return bus.scl if self.pin == 32 else bus.sda_line()
                        if self.pin == 32:
                            bus.set_scl(v)
                        elif self.pin == 33:
                            bus.set_master_sda(v == 0)

                return SimpleNamespace(FPIOA=FakeFPIOA, Pin=FakePin)

        us_tick = [0]

        def _ticks_us():
            us_tick[0] += 5
            return us_tick[0]

        def _forbid_sleep_us(_):
            raise AssertionError("禁止在存在 ticks_us 时调用 sleep_us")

        fake_time = SimpleNamespace(
            sleep_us=_forbid_sleep_us,
            sleep_ms=lambda _: None,
            ticks_ms=lambda: 1000,
            ticks_us=_ticks_us,
            ticks_diff=lambda a, b: a - b,
        )

        # 1) 首次 full_check=True：自动开启 AI(0x20) 并单帧写 0x06..0x09 (1500us -> 307)
        bus = FakePCA9685AI(present=True, mode1=0x00)
        bb = NS["_TlBBGrip"](bus.make_machine(), fake_time)
        self.assertTrue(bb.write(1500, True))
        self.assertEqual(bus.regs[0x00] & 0x20, 0x20)
        self.assertEqual(bus.regs[0x08] | (bus.regs[0x09] << 8), 307)
        self.assertEqual(bus.fpioa_state[32], ("IIC0_SCL", 1))

        # 2) 稳态 full_check=False：仅 4 字节突发写 (700us -> 143)，且零新构造 Pin/FPIOA（杜绝 GC 抖动）
        bus.scl_edges = 0
        pins_before, fpioa_before = bus.pin_inits, bus.fpioa_inits
        self.assertTrue(bb.write(700, False))
        self.assertEqual(bus.regs[0x08] | (bus.regs[0x09] << 8), 143)
        self.assertLessEqual(bus.scl_edges, 45)
        self.assertEqual(bus.pin_inits, pins_before, "稳态写夹爪不得重复 new Pin 触发 GC 卡顿")
        self.assertEqual(bus.fpioa_inits, fpioa_before, "稳态写夹爪不得重复 new FPIOA")

        # 3) 掉线 NACK：总时钟边沿 < 15（< 1ms），绝不阻塞
        bus_dead = FakePCA9685AI(present=False)
        bb_dead = NS["_TlBBGrip"](bus_dead.make_machine(), fake_time)
        self.assertFalse(bb_dead.write(700, False))
        self.assertLess(bus_dead.scl_edges, 15)

        # 4) 欠压 SLEEP(0x11)：自动唤醒 50Hz + 开启 AI + 写入 2000us (410)
        bus_por = FakePCA9685AI(present=True, mode1=0x11)
        bus_por.regs[0xFE] = 30
        bus_por.regs[0xFD] = 0x10
        bb_por = NS["_TlBBGrip"](bus_por.make_machine(), fake_time)
        self.assertTrue(bb_por.write(2000, True))
        self.assertEqual(bus_por.regs[0xFE], 121)
        self.assertEqual(bus_por.regs[0xFD], 0x00)
        self.assertEqual(bus_por.regs[0x00] & 0x30, 0x20)
        self.assertEqual(bus_por.regs[0x08] | (bus_por.regs[0x09] << 8), 410)

    def test_quantized_staircase_ramp_is_smooth(self):
        settings = tl.TeleSettings(min_height_mm=10.0, max_speed_deg_s=55.0, max_acc_deg_s2=240.0, duration_s=60.0)
        p = params(settings=settings)
        # 1) 33.3 Hz（30 ms 间隔）0.1° 量化台阶斜坡：用带速度前馈的 TightFirmware(tau=0.035) 模拟 STM32 ff=1.0，
        #    稳态巡航段应丝滑无高频抽动，终点误差小且零拒收
        ramp = lambda t: offset(0.0 if t < 0.2 else round(30.0 * (t - 0.2), 1))
        fw = TightFirmware(p["q0"], p, tau=0.035)
        res, io = run(stream(ramp, rate_hz=1000.0 / 30.0, stop_ms=4000), p, firmware=fw)
        self.assertEqual(res["rejects"], 0)
        self.assertFalse(fw.halted)
        cruise_v = [v[0] for t, _, v in io.sent if 1200 <= t <= 3500]
        self.assertGreater(len(cruise_v), 20)
        dv = [b - a for a, b in zip(cruise_v, cruise_v[1:])]
        flips = sum(1 for x, y in zip(dv, dv[1:]) if x * y < -0.5)
        self.assertLessEqual(flips, 3, f"巡航段命令速度不应高频抽动: flips={flips}")
        self.assertLess(max(abs(x) for x in dv), 1.0)
        self.assertLess(abs(fw.meas[0] - (Q0[0] + 30.0 * 3.8)), 1.5)

        # 2) 60 Hz 50 °/s 高速直冲 J1 软限位（167.49°）：应提前柔和减速停稳，零拒收、不冲过 170° 机械限位
        fast_ramp = lambda t: offset(0.0 if t < 0.2 else round(50.0 * (t - 0.2), 1))
        fw2 = TightFirmware(p["q0"], p, tau=0.035)
        max_ref = [Q0[0]]
        orig_adv = fw2.advance

        def watch(to_s):
            orig_adv(to_s)
            if fw2.ref[0] > max_ref[0]:
                max_ref[0] = float(fw2.ref[0])

        fw2.advance = watch
        res2, io2 = run(stream(fast_ramp, rate_hz=60.0, stop_ms=4000), p, firmware=fw2)
        self.assertEqual(res2["rejects"], 0)
        self.assertFalse(fw2.halted)
        self.assertLess(max_ref[0], 170.0, f"高速撞关节软限位不应冲过 170° 硬限位: max_ref={max_ref[0]:.2f}")
        self.assertLess(abs(fw2.meas[0] - 167.49), 0.3)
        cruise_v2 = [v[0] for t, _, v in io2.sent if 1000 <= t <= 3100]
        dv2 = [b - a for a, b in zip(cruise_v2, cruise_v2[1:])]
        flips2 = sum(1 for x, y in zip(dv2, dv2[1:]) if x * y < -0.5)
        self.assertLessEqual(flips2, 3, f"60 Hz 高速巡航不应抽动: flips={flips2}")

    def test_gripper_follows_only_after_sync_with_a_deadband(self):
        p = params()

        def grip(t):
            return 1000 if t < 3000 else (1002 if t < 4000 else 0)

        res, io = run(stream(lambda t: offset(8.0), stop_ms=5000, grip=grip), p)
        follow_at = next(i for i, e in enumerate(io.events) if e["s"] == "F")
        self.assertGreaterEqual(io.grips[0][0], io.events[follow_at]["t"] - 60)
        self.assertEqual([us for _, us in io.grips], [2000, p["grip_close_us"]])
        self.assertEqual(res["grips"], 2)

    def test_gripper_untouched_when_frames_say_so(self):
        _, io = run(stream(lambda t: Q0, stop_ms=1000))
        self.assertEqual(io.grips, [])


class RunTests(unittest.TestCase):
    def _run(self, exchange=None):
        p = params()
        io = SimIO(p, stream(lambda t: Q0, stop_ms=300))
        if exchange is not None:
            io.exchange = exchange
        ns = dict(NS)
        ns["_TlIO"] = lambda _: io
        exec(compile("def go(p):\n    return _tl_run(p)\n", "t", "exec"), ns)
        # _tl_run 的全局是 NS：临时换掉其中的 _TlIO
        saved = NS["_TlIO"]
        NS["_TlIO"] = ns["_TlIO"]
        try:
            return NS["_tl_run"](p), io
        finally:
            NS["_TlIO"] = saved

    def test_normal_run_ends_stream_disarms_and_drains(self):
        res, io = self._run()
        self.assertEqual(res["status"], "done")
        self.assertTrue(io.ended and io.drained)
        self.assertFalse(io.armed)
        self.assertEqual(res["end"], "IDLE")

    def test_ctrl_c_still_ends_the_stream(self):
        def boom(q, v):
            raise KeyboardInterrupt

        res, io = self._run(boom)
        self.assertEqual((res["status"], res["why"]), ("stopped", "interrupt"))
        self.assertTrue(io.ended and io.drained)
        self.assertFalse(io.armed)
        self.assertEqual((io.events[-1]["s"], io.events[-1]["why"]), ("E", "interrupt"))

    def test_board_error_still_ends_the_stream(self):
        def boom(q, v):
            raise RuntimeError("授权过期")

        res, io = self._run(boom)
        self.assertEqual(res["status"], "error")
        self.assertIn("授权过期", res["error"])
        self.assertTrue(io.ended)
        self.assertFalse(io.armed)


class FakePort:
    def __init__(self, fail=False):
        self.data, self.fail = [], fail

    def write(self, data):
        if self.fail:
            raise OSError("拔线")
        self.data.append(data)


class ChannelTests(unittest.TestCase):
    def channel(self, **kw):
        port = FakePort(**kw)
        channel = tl.TeleChannel()
        channel.attach(port)
        return channel, port

    def test_no_frames_before_the_board_is_listening(self):
        channel, port = self.channel()
        self.assertFalse(channel.send(Q0))
        self.assertEqual(port.data, [])
        channel.on_event({"s": "W"})
        self.assertTrue(channel.send(Q0, 500))
        self.assertEqual(len(port.data), 1)
        self.assertEqual(channel.frames[0][1], 1)

    def test_no_frames_after_the_board_ends(self):
        channel, port = self.channel()
        channel.on_event({"s": "W"})
        channel.on_event({"s": "E", "why": "link"})
        self.assertFalse(channel.send(Q0))
        self.assertEqual(port.data, [])

    def test_stop_writes_the_stop_frame_once(self):
        channel, port = self.channel()
        channel.on_event({"s": "W"})
        channel.stop()
        channel.stop()
        self.assertEqual(port.data, [tl.STOP_FRAME])
        self.assertFalse(channel.send(Q0))
        self.assertTrue(channel.return_home)

    def test_stop_before_ready_is_delivered_when_the_board_listens(self):
        channel, port = self.channel()
        channel.stop()
        self.assertEqual(port.data, [])
        channel.on_event({"s": "W"})
        self.assertEqual(port.data, [tl.STOP_FRAME])

    def test_emergency_stop_wins_over_a_normal_stop(self):
        channel, _ = self.channel()
        channel.on_event({"s": "W"})
        channel.stop()
        channel.stop(return_home=False)
        self.assertFalse(channel.return_home)

    def test_write_failure_closes_the_channel(self):
        channel, _ = self.channel(fail=True)
        channel.on_event({"s": "W"})
        self.assertFalse(channel.send(Q0))
        self.assertTrue(channel.closed)
        self.assertIn("拔线", channel.error)


class SettingsTests(unittest.TestCase):
    def test_defaults_pass(self):
        self.assertEqual(tl.TeleSettings().problems(), [])

    def test_floor_is_the_panel_value(self):
        # 刹车余量改由板端按刹车落点查（_tl_brake），下限不再随速度抬高：11-05 面板 60 mm 时真机停在约 75 mm
        slow = tl.TeleSettings(max_speed_deg_s=15.0, max_acc_deg_s2=60.0)
        fast = tl.TeleSettings(max_speed_deg_s=45.0, max_acc_deg_s2=60.0)
        self.assertEqual(slow.floor_mm(), slow.min_height_mm)
        self.assertEqual(fast.floor_mm(), slow.floor_mm())
        self.assertGreater(slow.lift_mm(), slow.floor_mm())
        self.assertEqual(params(settings=slow)["min_height_mm"], slow.floor_mm())
        self.assertEqual(tl.TeleSettings(min_height_mm=tl.MIN_FLOOR_MM).problems(), [])
        self.assertEqual(len(tl.TeleSettings(min_height_mm=tl.MIN_FLOOR_MM - 1.0).problems()), 1)

    def test_out_of_range_is_named(self):
        problems = tl.TeleSettings(max_speed_deg_s=100.0,
                                   min_height_mm=tl.MIN_FLOOR_MM - 1.0).problems()
        self.assertEqual(len(problems), 2)
        self.assertIn("最大关节速度", problems[0])

    def test_params_cover_what_the_safety_check_reads(self):
        p = params()
        self.assertEqual(tl.check_params(p, NS), [])
        self.assertEqual(p["window_deg"], [720.0] * 6)
        self.assertGreater(p["arm_s"], p["duration_ms"] / 1000.0)

    def test_firmware_limits_respected(self):
        p = params(settings=tl.TeleSettings(max_speed_deg_s=45.0, max_acc_deg_s2=200.0, duration_s=60.0))
        self.assertLessEqual(p["stream_max_vel"], 60.0)
        self.assertLessEqual(p["stream_max_acc"], 300.0)
        self.assertLessEqual(p["stream_timeout_ms"], 500)

    def test_bad_start_is_reported(self):
        q = list(Q0)
        q[1] = -90.0
        self.assertTrue(tl.check_params(params(q0=q), NS))

    def test_source_is_pasted_with_the_rest(self):
        source, _ = ts.board_source()
        self.assertIn("def _tl_run(p):", source)
        compile(source, "board", "exec")


class MapperClearanceTests(unittest.TestCase):
    def test_grip_is_lifted_above_the_board_check(self):
        # 手柄朝下压到桌面以下的姿势：贴桌时指尖约在桌面，真机模式夹爪中心抬到板端下限之上
        settings = tl.TeleSettings()
        p = params(settings=settings)
        servo = (0.0, 150.0, -140.0, 90.0, 0.0, 0.0)
        height = tl.grip_height_fn(p, NS)
        mapper = leader_arm.JointMapper(board_mm=np.asarray(p["board"]), max_speed_deg_s=1e6)
        mapper.engage(servo, Q0, 0.0)
        before = height(mapper.update(servo, 1.0).joints)
        mapper.clearance_mm, mapper.height_fn = settings.lift_mm(), height
        after = height(mapper.update(servo, 2.0).joints)
        self.assertLess(before, settings.floor_mm())
        self.assertGreaterEqual(after, settings.floor_mm())

    def test_height_matches_the_board_check(self):
        p = params()
        height = tl.grip_height_fn(p, NS)
        for q in (Q0, offset(30.0, 10.0), offset(-60.0, 25.0), offset(90.0, 30.0, 10.0)):
            h = height(q)
            self.assertEqual(NS["_tk_check"](dict(p, min_height_mm=h + .01), q, q), "height")
            self.assertNotEqual(NS["_tk_check"](dict(p, min_height_mm=h - .01), q, q), "height")


class FakeRunner:
    motion_count, timeline_s = 0, {}
    mode1 = 0x20                       # PCA9685 MODE1：在线且已唤醒
    unlock_heals = False               # 收到总线解锁表达式后，mode1 是否恢复成“在线”
    last = None                        # 最近一个实例，测试看它收到了什么

    def __new__(cls, *_, **__):
        FakeRunner.last = super().__new__(cls)
        return FakeRunner.last

    def __init__(self, *_, **__):
        self.calls = []

    def value(self, expression):
        self.calls.append(expression)
        if expression == tl.PREFLIGHT_CHECK:
            return ("READY", [], "stream")
        if expression == tl.GRIPPER_PROBE:
            if self.mode1 is OSError:
                raise OSError("I2C")
            return self.mode1 is not None, self.mode1 or 0
        if expression == tl.GRIPPER_UNLOCK:
            if self.unlock_heals:
                type(self).mode1 = 0x20        # 打完脉冲从设备放开 SDA，总线恢复
            return 1
        if expression == tl.GRIPPER_RESTORE_I2C:
            return "restored"
        if "controller().state" in expression:
            return "READY"
        if "protocol.profile" in expression:
            return "stream"
        if "listdir" in expression:
            return []
        if "status()" in expression or "set_pulse_us" in expression:
            return {"last_cli_pulse_us": 2000, "pwm_active": True}
        return None

    def arm(self):
        pass

    def lock(self):
        pass

    def mark(self, name):
        pass


class SessionTests(unittest.TestCase):
    """run_session 的流程分支：串口和板端调用换成假的。"""

    def run_session(self, result, *, before=None, channel=None, settings=None, **kw):
        channel = channel or tl.TeleChannel()
        stages, events = [], []

        def board(port, name, p, timeout_s, on_event):
            on_event({"s": "W", "q": None})
            on_event({"s": "E", "why": result.get("why"), "q": None})
            return result

        self.back = mock.Mock(return_value=([0.0] * 6, []))
        self.board = mock.Mock(side_effect=board)
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        with mock.patch.object(ag, "require_no_board_alignment_hold"), \
                mock.patch.object(ag, "require_operator_override_evidence", return_value=ts.sim_profile()), \
                mock.patch.object(ag, "GraspRunner", FakeRunner), \
                mock.patch("tools.servo.servo_modes.move_to_start", return_value=np.array(Q0)), \
                mock.patch("tools.upload_canmv_files.enter_friendly_repl"), \
                mock.patch("tools.upload_canmv_files.prepare_hot_deploy"), \
                mock.patch.object(ts, "call_packed", self.board), \
                mock.patch.object(ts, "return_to_start", self.back):
            if before is not None:
                before(channel)
            record = tl.run_session(object(), settings or tl.TeleSettings(), channel, emit=lambda text: None, on_stage=stages.append,
                                    on_event=events.append, record_dir=folder.name, **kw)
        return record, stages, channel

    def test_normal_stop_returns_to_the_observation_pose(self):
        record, stages, channel = self.run_session({"status": "done", "why": "stop", "frames": 10})
        self.assertEqual(stages, ["PREPARE", "MOVE_START", "CHECK", "FOLLOW", "RETURN"])
        self.assertEqual(record["status"], "completed")
        self.back.assert_called_once()
        self.assertTrue(channel.closed)
        self.assertEqual(self.board.call_args[0][1], "_tl_run")

    def test_estop_stays_in_place(self):
        record, stages, _ = self.run_session({"status": "done", "why": "stop"},
                                             before=lambda channel: setattr(channel, "return_home", False))
        self.assertEqual(record["status"], "stopped_in_place")
        self.assertNotIn("RETURN", stages)
        self.back.assert_not_called()

    def test_link_loss_stays_in_place(self):
        with self.assertRaises(ag.GraspPreflightError) as caught:
            self.run_session({"status": "aborted", "why": "link"})
        self.assertIn("电脑断线", str(caught.exception))
        self.back.assert_not_called()

    def test_bench_may_return_after_a_cut_link(self):
        record, _, _ = self.run_session({"status": "aborted", "why": "link"}, return_after_link=True)
        self.assertEqual(record["status"], "completed")
        self.back.assert_called_once()

    def test_firmware_halt_stays_in_place(self):
        with self.assertRaises(ag.GraspPreflightError) as caught:
            self.run_session({"status": "halted", "why": "halted", "fault": 3})
        self.assertIn("保护停机", str(caught.exception))
        self.back.assert_not_called()

    def test_board_error_stays_in_place(self):
        with self.assertRaises(ag.GraspPreflightError):
            self.run_session({"status": "error", "why": "error", "error": "x"})
        self.back.assert_not_called()

    def test_stop_before_following_never_starts_the_loop(self):
        with self.assertRaises(ag.GraspPreflightError):
            self.run_session({"status": "done", "why": "stop"}, before=lambda channel: channel.stop())
        self.board.assert_not_called()

    def test_record_is_written_even_when_it_fails(self):
        channel = tl.TeleChannel()
        with self.assertRaises(ag.GraspPreflightError):
            self.run_session({"status": "halted", "why": "halted", "fault": 1}, channel=channel)
        self.assertTrue(channel.closed)

    def gripper_session(self, mode1):
        with mock.patch.object(FakeRunner, "mode1", mode1):
            return self.run_session({"status": "done", "why": "stop", "frames": 10})

    def test_stale_gripper_status_does_not_hide_a_dead_board(self):
        # 11-05 现场：夹爪板没上电，板端状态还写着 2000 µs，到第一次写夹爪才 OSError，跟随中途中止
        with self.assertRaises(ag.GraspPreflightError) as caught:
            self.gripper_session(OSError)
        self.assertIn("夹爪板没有回应", str(caught.exception))
        self.board.assert_not_called()

    def test_dead_i2c_bus_is_unlocked_then_retried(self):
        """11-10 实机：PCA9685 挂死把 SDA 拉低，主机侧每次传输立即 EPERM，重启 K230 也解不开
        （从设备还在拉线）。预检现在先打 16 个 SCL 脉冲解锁、恢复 IIC0，再重试一次。"""
        with mock.patch.object(FakeRunner, "mode1", OSError):
            FakeRunner.unlock_heals = True
            try:
                record, _, _ = self.run_session({"status": "done", "why": "stop", "frames": 10})
            finally:
                FakeRunner.unlock_heals = False
        self.assertIn(tl.GRIPPER_UNLOCK, FakeRunner.last.calls)
        self.assertIn(tl.GRIPPER_RESTORE_I2C, FakeRunner.last.calls)
        self.assertEqual(record["status"], "completed")

    def test_unlock_that_does_not_help_still_reports_the_dead_board(self):
        with mock.patch.object(FakeRunner, "mode1", OSError):
            with self.assertRaises(ag.GraspPreflightError) as caught:
                self.run_session({"status": "done", "why": "stop", "frames": 10})
        self.assertIn("夹爪板没有回应", str(caught.exception))
        self.assertIn(tl.GRIPPER_UNLOCK, FakeRunner.last.calls)   # 试过解锁才放弃
        self.board.assert_not_called()

    def test_gripper_board_awake_needs_no_write(self):
        record, _, _ = self.gripper_session(0x20)
        self.assertEqual(record["gripper_commands"], 0)
        self.assertNotIn(tl.GRIPPER_REINIT, FakeRunner.last.calls)

    def test_repowered_gripper_board_is_initialized_and_opened(self):
        record, _, _ = self.gripper_session(0x11)      # PCA9685 上电默认：睡眠态
        self.assertEqual(record["gripper_commands"], 1)
        calls = FakeRunner.last.calls
        self.assertLess(calls.index(tl.GRIPPER_REINIT), [i for i, c in enumerate(calls) if "set_pulse_us" in c][0])

    def test_uninitialized_gripper_is_initialized_without_a_bus_scan(self):
        record, _, _ = self.gripper_session(None)
        self.assertEqual(record["gripper_commands"], 1)
        self.assertIn("scan=False", tl.GRIPPER_REINIT)

    def test_no_gripper_skips_the_board_check(self):
        with mock.patch.object(FakeRunner, "mode1", OSError):
            record, _, _ = self.run_session({"status": "done", "why": "stop", "frames": 10},
                                            settings=tl.TeleSettings(gripper=False))
        self.assertEqual(record["status"], "completed")

    def test_bad_settings_refused_before_touching_the_port(self):
        with self.assertRaises(ag.GraspPreflightError):
            tl.run_session(None, tl.TeleSettings(max_speed_deg_s=100.0), tl.TeleChannel())


class WorkbenchTests(unittest.TestCase):
    """真实的 WorkbenchApp + 模拟主动臂；独占任务换成假的（模拟链路不支持）。"""

    def setUp(self):
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        self.link = RobotLink("SIM", serial_factory=SimulatedK230Serial, simulated=True, autostart=False)
        self.addCleanup(self.link.close)
        self.app = WorkbenchApp(self.link, port=port)
        self.addCleanup(self.app.stop)
        self.app.leader_mapper.config = leader_arm.LeaderConfig()
        self.app._save_leader_record = mock.Mock(return_value="record.json")
        self.app._notify = mock.Mock()
        self.app.leader = leader_arm.SimulatedLeader()
        self.app.leader.start()
        time.sleep(.01)
        self.running = True
        self.link.task_state = lambda: SimpleNamespace(running=self.running)
        self.link.cancel_task = mock.Mock(return_value=(True, ""))
        self.settings = tl.TeleSettings()

    def start(self):
        self.link.start_tele = mock.Mock(return_value=(True, "任务已开始"))
        self.app._start_tele(None, self.settings)
        channel = self.link.start_tele.call_args[0][1]
        channel.attach(FakePort())
        return channel

    def wait_frames(self, channel, count=2):
        deadline = time.monotonic() + 3.0
        while len(channel.port.data) < count and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertGreaterEqual(len(channel.port.data), count)

    def test_floor_slider_matches_the_board_settings(self):
        self.assertEqual(self.app.tele_height.min, tl.MIN_FLOOR_MM)
        self.assertEqual(self.app.tele_height.value, tl.TeleSettings().min_height_mm)

    def test_channel_survives_the_gap_before_the_task_registers(self):
        # 11-05 现场：take_exclusive 的约 0.1 s 里还没有任务，60 fps 循环不能把通道清掉
        self.running = False

        def start(settings, channel):
            self.app._step_leader()                       # 任务登记之前跑到的一帧
            self.running = True
            return True, "任务已开始"

        self.link.start_tele = mock.Mock(side_effect=start)
        self.app._start_tele(None, self.settings)
        self.assertIs(self.app._tele, self.link.start_tele.call_args[0][1])
        self.assertEqual(self.app.leader_mapper.clearance_mm, self.settings.lift_mm())
        self.app._step_leader()
        self.assertIsNotNone(self.app._tele)

    def test_refused_task_leaves_the_mapper_untouched(self):
        self.app._start_tele(None, self.settings)             # 模拟链路：独占任务被拒
        self.assertIsNone(self.app._tele)
        self.assertEqual(self.app.leader_mapper.clearance_mm, 0.0)
        self.assertIsNone(self.app.leader_mapper.height_fn)
        self.assertIn("模拟模式", self.app._notify.call_args[0][2])

    def test_frames_reach_the_channel_once_the_board_listens(self):
        channel = self.start()
        self.assertTrue(self.app.leader_following, "真机跟随自动打开幽灵臂跟随")
        self.assertEqual(self.app.leader_mapper.clearance_mm, self.settings.lift_mm())
        channel.on_event({"s": "W"})
        self.wait_frames(channel)
        seq, joints, grip = NS["_tl_parse"](channel.port.data[0].decode().strip())
        self.assertEqual(seq, 1)
        self.assertEqual(len(joints), 6)
        self.assertTrue(0 <= grip <= 1000)

    def test_gripper_unticked_sends_no_grip(self):
        self.settings = tl.TeleSettings(gripper=False)
        channel = self.start()
        channel.on_event({"s": "W"})
        self.wait_frames(channel)
        self.assertEqual(NS["_tl_parse"](channel.port.data[0].decode().strip())[2], -1)

    def test_stop_button_sends_the_stop_frame_and_keeps_the_return(self):
        channel = self.start()
        channel.on_event({"s": "W"})
        self.app._on_tele(SimpleNamespace(target=SimpleNamespace(value="停止真机"), client=None))
        self.assertIn(tl.STOP_FRAME, channel.port.data)
        self.assertTrue(channel.return_home)
        self.link.cancel_task.assert_not_called()

    def test_double_click_does_not_cancel_the_return(self):
        channel = self.start()
        channel.on_event({"s": "W"})
        press = SimpleNamespace(target=SimpleNamespace(value="停止真机"), client=None)
        self.app._on_tele(press)
        channel.on_event({"s": "E", "why": "stop"})
        self.app._on_tele(press)
        self.link.cancel_task.assert_not_called()

    def test_stop_before_the_loop_starts_cancels_the_task(self):
        self.start()
        self.app._stop_tele()
        self.link.cancel_task.assert_called_once()

    def test_estop_button_stops_in_place_without_the_blocked_command(self):
        channel = self.start()
        channel.on_event({"s": "W"})
        self.app._send = mock.Mock()
        self.app._on_stop(SimpleNamespace(client=None))
        self.assertIn(tl.STOP_FRAME, channel.port.data)
        self.assertFalse(channel.return_home)
        self.app._send.assert_not_called()

    def test_estop_goes_to_the_firmware_when_not_following(self):
        self.app._send = mock.Mock()
        self.app._on_stop(SimpleNamespace(client=None))
        self.app._send.assert_called_once()

    def test_stopping_the_ghost_stops_the_arm(self):
        channel = self.start()
        channel.on_event({"s": "W"})
        self.app._stop_following()
        self.assertIn(tl.STOP_FRAME, channel.port.data)

    def test_limits_reset_when_the_task_ends(self):
        self.start()
        self.running = False
        self.app._step_leader()
        self.assertIsNone(self.app._tele)
        self.assertEqual(self.app.leader_mapper.clearance_mm, 0.0)
        self.assertIsNone(self.app.leader_mapper.height_fn)

    def test_panel_shows_the_session_state(self):
        channel = self.start()
        self.app._leader_status_at = 0.0
        self.app._step_leader()
        self.assertIn("准备中", self.app.leader_md.content)
        channel.on_event({"s": "S", "d": 123, "e": 5, "q": [0] * 6})
        self.app._leader_status_at = 0.0
        self.app._step_leader()
        self.assertIn("同步中，还差 12.3°", self.app.leader_md.content)
        channel.on_event({"s": "F", "w": "height", "e": 0, "q": [0] * 6})
        self.app._leader_status_at = 0.0
        self.app._step_leader()
        self.assertIn("受限：离桌高度", self.app.leader_md.content)


class ReportTests(unittest.TestCase):
    def test_lag_is_recovered(self):
        t = np.arange(0.0, 20.0, .025)
        wave = 10.0 * np.sin(2.0 * np.pi * t / 5.0)
        frames = [[1000.0 + a, i + 1, [float(b)] * 6, -1] for i, (a, b) in enumerate(zip(t, wave))]
        lag = .12
        te = np.arange(1.0, 19.0, .05)
        events = [{"s": "F", "pc_time": 1000.0 + a, "q": [int(round(100 * math.sin(2 * math.pi * (a - lag) / 5)))] * 6}
                  for a in te]
        got, rms = tl.follow_lag({"frames": frames, "events": events})
        self.assertAlmostEqual(got, 120, delta=10)
        self.assertLess(rms, .1)

    def test_summary_handles_an_aborted_record(self):
        self.assertIn("没有板端结果", "\n".join(tl.summarize({"status": "aborted", "error": "x"})))

    def test_summary_names_the_reason(self):
        result = {"why": "link", "frames": 10, "bad": 0, "old": 0, "max_gap_ms": 30, "ticks": 20, "holds": 3, "rejects": 0,
                  "limits": {"height": 4}, "max_lead": 1.2, "check_us": 2000, "check_us_max": 300, "x_us": 400,
                  "x_us_max": 30, "ev_us_max": 7000, "tick_us_max": 9000, "sync_ms": 1500, "elapsed_ms": 4000}
        text = "\n".join(tl.summarize({"status": "aborted", "result": result}))
        self.assertIn("电脑断线", text)
        self.assertIn("离桌高度 4 次", text)


if __name__ == "__main__":
    unittest.main()
