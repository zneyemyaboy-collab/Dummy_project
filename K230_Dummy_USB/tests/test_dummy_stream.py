#!/usr/bin/env python3
"""dummy_stream 离线测试：打包格式与固件逐字节一致、时钟对齐、插值、会话流程与安全门。"""

from pathlib import Path
import struct
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))

import dummy_stream as ds  # noqa: E402
from dummy_interface import (  # noqa: E402
    EP_STREAM_EXCHANGE,
    EP_STREAM_STATE,
    PROFILE_BASELINE,
    PROFILE_STREAM,
    RISK_MOTION,
    RISK_READ,
    STREAM_FUNCTIONS,
    unpack_value,
)
from dummy_robot import DummyRobotAPI  # noqa: E402


# firmware/dummy-ref-core-fw 的 stream::PackCommand / PackState 对同一组输入的输出
# （g++ 编译 stream_controller.cpp 生成，见该目录 host_tests）
GOLDEN_COMMAND = bytes.fromhex(
    "ffff40e201508ef440771bffffff7f4f128836921a0417f80000bc7f44800100")
GOLDEN_STATE = bytes.fromhex(
    "98badcfe3412037e000000508ef4c4761bb817fe15160584d96a070d0100")


def pack_state(timestamp_us, seq, flags, joints, age_ms=3, error_deg=0.0,
               state=ds.STATE_RUNNING, fault=ds.FAULT_NONE):
    """测试用：按固件 PackState 格式生成 30 字节状态。"""
    data = bytearray(struct.pack("<IHH", timestamp_us & 0xFFFFFFFF, seq, flags))
    for value in joints:
        raw = int(round(value * ds.ANGLE_SCALE)) & 0xFFFFFF
        data += bytes((raw & 0xFF, (raw >> 8) & 0xFF, (raw >> 16) & 0xFF))
    data += bytes((min(age_ms, 255), min(int(round(error_deg * 10)), 255),
                   state, fault))
    return bytes(data)


def test_command_matches_firmware_bytes():
    q = (12.3456, -75.0, 180.0, -0.0001, 119.9999, -719.5)
    v = (10.5, -20.25, 0.0, 327.0, -327.0, 0.01)
    assert ds.pack_command(65535, q, v) == GOLDEN_COMMAND
    seq, q_back, v_back = ds.unpack_command(GOLDEN_COMMAND)
    assert seq == 65535
    assert all(abs(a - b) < 6e-5 for a, b in zip(q, q_back))
    assert all(abs(a - b) < 6e-3 for a, b in zip(v, v_back))
    for bad in ((float("nan"),) + q[1:], (900.0,) + q[1:]):
        try:
            ds.pack_command(1, bad, v)
        except ValueError:
            pass
        else:
            raise AssertionError("invalid angle packed")


def test_state_matches_firmware_bytes():
    state = ds.unpack_state(GOLDEN_STATE)
    assert state.timestamp_us == 0xFEDCBA98
    assert state.seq == 4660
    assert state.flags == 0x7E03
    expected = (0.0, -75.0, 179.9876, -12.5, 33.3333, 700.25)
    assert all(abs(a - b) < 6e-5 for a, b in zip(state.joints, expected))
    assert state.reply_age_ms == 7
    assert abs(state.tracking_error_deg - 1.3) < 1e-9
    assert state.state == ds.STATE_RUNNING and state.fault == ds.FAULT_NONE
    assert state.enabled and state.streaming and not state.halted
    assert all(state.joint_finished(index) for index in range(6))
    assert pack_state(0xFEDCBA98, 4660, 0x7E03, expected, 7, 1.3) == GOLDEN_STATE
    try:
        ds.unpack_state(GOLDEN_STATE[:-1])
    except ds.StreamError:
        pass
    else:
        raise AssertionError("short state accepted")


def test_clock_sync_prefers_short_round_trips_and_unwraps():
    sync = ds.ClockSync(window=10, best=3)
    # 主控时钟 = 本地时钟 + base，约 50 ms 后在 2^32 处回绕
    base = 0xFFFFFFFF - 50000
    local = 1000
    device_raw = []
    # 长往返的样本里主控采样点偏向一端，偏移估计有误差，应被排除
    for rtt in (2000, 9000, 2100, 15000, 1900, 2050, 30000):
        t0, t1 = local, local + rtt
        skew = 0 if rtt < 3000 else rtt // 3
        raw = (base + (t0 + t1) // 2 + skew) & 0xFFFFFFFF
        device_raw.append(raw)
        sync.add(sync.local(t0), sync.local(t1), sync.device(raw))
        local += 20000
    assert device_raw[0] > device_raw[-1]   # 确实发生了回绕
    assert abs(sync.offset_us - base) <= 100
    assert sync.min_rtt_us == 1900
    # 换算往返一致
    assert abs(sync.device_to_local(sync.local_to_device(123456)) - 123456) < 1e-6


def test_joint_history_interpolation():
    history = ds.JointHistory(capacity=4)
    for index in range(6):
        history.add(index * 1000, tuple(float(index * 10 + j) for j in range(6)))
    assert len(history) == 4
    assert history.span() == (2000, 5000)
    q = history.at(2500)
    assert abs(q[0] - 25.0) < 1e-9 and abs(q[5] - 30.0) < 1e-9
    assert history.at(1999) is None and history.at(5001) is None
    history.add(5000, (0.0,) * 6)   # 重复时间戳忽略
    assert history.at(5000)[0] == 50.0


class FakeStreamDevice:
    """按固件行为模拟主控流式端点（只做协议层，不模拟动力学）。"""

    def __init__(self, profile=PROFILE_STREAM, accept_begin=True):
        self.profile = profile
        self.accept_begin = accept_begin
        self.args = {}
        self.state = ds.STATE_IDLE
        self.fault = ds.FAULT_NONE
        self.time_us = 1000000
        self.joints = [0.0, -75.0, 180.0, 0.0, -7.2, 0.0]
        self.last_seq = 0
        self.commands = []
        self.stop_polls = 0
        self.calls = []

    def _state(self):
        self.time_us += 1700
        flags = ds.FLAG_ENABLED
        if self.state != ds.STATE_IDLE:
            flags |= ds.FLAG_STREAMING
        if self.state == ds.STATE_HALTED:
            flags |= ds.FLAG_HALTED
        return pack_state(self.time_us, self.last_seq, flags, self.joints,
                          state=self.state, fault=self.fault)

    def call(self, endpoint, payload=b"", expected_length=0, timeout_ms=None,
             expect_ack=True):
        self.calls.append(endpoint)
        begin, begin_args, begin_result = STREAM_FUNCTIONS["stream_begin"]
        if endpoint in [item[0] for item in begin_args]:
            self.args[endpoint] = payload
            return b""
        if endpoint == begin:
            ok = self.accept_begin and self.state == ds.STATE_IDLE
            if ok:
                self.state = ds.STATE_RUNNING
            self.begin_ok = ok
            return b""
        if endpoint == begin_result[0]:
            return bytes((1 if self.begin_ok else 0,))
        if endpoint == STREAM_FUNCTIONS["stream_end"][0]:
            self.state = ds.STATE_STOPPING
            self.stop_polls = 2
            return b""
        if endpoint == EP_STREAM_EXCHANGE:
            seq, q, v = ds.unpack_command(payload)
            self.commands.append((seq, q, v))
            if self.state == ds.STATE_RUNNING:
                self.last_seq = seq
                self.joints = list(q)
            return self._state()
        if endpoint == EP_STREAM_STATE:
            if self.state == ds.STATE_STOPPING:
                self.stop_polls -= 1
                if self.stop_polls <= 0:
                    self.state = ds.STATE_IDLE
            return self._state()
        raise AssertionError("unexpected endpoint %d" % endpoint)


def make_robot(device):
    runs = []

    def executor(risk, stage, operation):
        runs.append((risk, stage))
        return operation()
    return DummyRobotAPI(device, executor), runs


class FakeClock:
    def __init__(self):
        self.now = 50000

    def __call__(self):
        self.now += 800
        return self.now


def test_session_flow_and_risk_levels():
    device = FakeStreamDevice()
    robot, runs = make_robot(device)
    with ds.StreamSession(robot, timeout_ms=100, max_vel=10, max_acc=30,
                          clock_us=FakeClock()) as session:
        assert session.last_state.streaming
        assert unpack_value("uint32", device.args[337]) == 100
        assert abs(unpack_value("float", device.args[338]) - 10.0) < 1e-6
        target = [1.0, -74.0, 179.0, 0.5, -7.0, 2.0]
        state = session.exchange(target, [1.0, 0, 0, 0, 0, 0])
        assert state.seq == device.commands[-1][0] == session.seq
        assert all(abs(a - b) < 1e-4 for a, b in zip(state.joints, target))
        assert session.clock.offset_us is not None
        assert len(session.history) == 2
        local_mid = FakeClock().now   # 早于记录范围
        assert session.joints_at_local(local_mid) is None
        try:
            session.exchange([0.0, -80.0, 180.0, 0, 0, 0])   # J2 越过硬限位
        except ValueError:
            pass
        else:
            raise AssertionError("out-of-limit target accepted")
    assert device.state == ds.STATE_IDLE
    assert not session.active
    stages = [stage for _risk, stage in runs]
    assert stages[0] == "STREAM_BEGIN"
    end_index = stages.index("STREAM_END")
    assert "STREAM_EXCHANGE" not in stages[end_index:]
    assert set(stages[end_index + 1:]) == {"STREAM_STATE"}   # 等主控回到 IDLE
    assert (RISK_MOTION, "STREAM_BEGIN") in runs
    assert (RISK_MOTION, "STREAM_EXCHANGE") in runs
    # 结束与只读状态不需要运动授权，授权过期时也能停
    assert (RISK_READ, "STREAM_END") in runs
    assert all(risk == RISK_READ for risk, stage in runs
               if stage in ("STREAM_END", "STREAM_STATE"))


def test_session_ends_on_exception():
    device = FakeStreamDevice()
    robot, _runs = make_robot(device)
    try:
        with ds.StreamSession(robot, clock_us=FakeClock()):
            raise RuntimeError("视觉丢失")
    except RuntimeError:
        pass
    assert device.state == ds.STATE_IDLE
    assert STREAM_FUNCTIONS["stream_end"][0] in device.calls


def test_begin_rejected_and_wrong_firmware():
    device = FakeStreamDevice(accept_begin=False)
    robot, _runs = make_robot(device)
    session = ds.StreamSession(robot, clock_us=FakeClock())
    try:
        session.begin()
    except ds.StreamError:
        pass
    else:
        raise AssertionError("rejected begin not reported")
    assert not session.active
    try:
        session.exchange([0.0] * 6)
    except ds.StreamError:
        pass
    else:
        raise AssertionError("exchange before begin accepted")

    robot, _runs = make_robot(FakeStreamDevice(profile=PROFILE_BASELINE))
    for call in (lambda: ds.StreamSession(robot), lambda: ds.read_state(robot)):
        try:
            call()
        except ds.StreamUnavailable:
            pass
        else:
            raise AssertionError("stream API used on baseline firmware")

    robot, _runs = make_robot(FakeStreamDevice())
    for kwargs in ({"timeout_ms": 10}, {"timeout_ms": 600}, {"max_vel": 61},
                   {"max_acc": 301}, {"timeout_ms": 100.0}):
        try:
            ds.StreamSession(robot, **kwargs)
        except ValueError:
            pass
        else:
            raise AssertionError("invalid session parameter accepted: %r" % kwargs)


def test_tuning_ranges():
    robot, runs = make_robot(FakeStreamDevice())
    for kwargs in ({"lead_s": 0.2}, {"catch_up_deg_s": 0.5}):
        try:
            ds.set_tuning(robot, **kwargs)
        except ValueError:
            pass
        else:
            raise AssertionError("invalid tuning accepted: %r" % kwargs)
    assert ds.set_tuning(robot) is None and not runs


def test_bench_sine_profile_and_limits():
    device = FakeStreamDevice()
    device.joints = [0.0, -40.0, 120.0, 0.0, 20.0, 0.0]
    robot, _runs = make_robot(device)
    clock = FakeClock()

    def sleep(delay_us):
        if delay_us > 0:
            clock.now += int(delay_us)

    result = ds.bench_sine(robot, joint=0, amplitude_deg=2.0, frequency_hz=0.5,
                           cycles=1, rate_hz=50, clock_us=clock, sleep_us=sleep)
    q_cmd = [sample[1] for sample in result["samples"]]
    assert 90 <= len(q_cmd) <= 110
    assert abs(q_cmd[0]) < 0.01 and max(q_cmd) <= 4.0 + 1e-9 and min(q_cmd) >= 0.0
    assert abs(result["samples"][0][2]) < 0.2     # 起步速度接近 0
    assert device.state == ds.STATE_IDLE
    assert all(command[1][1] == -40.0 for command in device.commands)  # 只动 J1
    try:
        ds.bench_sine(robot, amplitude_deg=4.0, frequency_hz=1.0)   # 峰值速度 25°/s
    except ValueError:
        pass
    else:
        raise AssertionError("over-limit sine accepted")


def test_joints_use_the_same_coordinates_as_move_j():
    # 10-24 实机：J5 零点补偿 −7.2° 时，流式读到固件坐标 12.2°、实际是 5°；回起点用它调 move_j 让 J5 多抬了 7.2°
    offsets = (0.0, 0.0, 0.0, 1.5, -7.2, 0.0)
    original = ds.zero_offsets
    ds.zero_offsets = lambda: offsets
    try:
        device = FakeStreamDevice()
        device.joints = [0.0, -35.0, 155.0, 1.242609, 12.2, 0.0]          # 固件坐标
        robot, _runs = make_robot(device)
        state = ds.read_state(robot)
        actual = (0.0, -35.0, 155.0, 2.742609, 5.0, 0.0)
        assert all(abs(a - b) < 1e-4 for a, b in zip(state.joints, actual))
        assert all(abs(a - b) < 1e-4 for a, b in zip(state.firmware_joints, device.joints))
        with ds.StreamSession(robot, clock_us=FakeClock()) as session:
            assert all(abs(a - b) < 1e-4 for a, b in zip(session.last_state.joints, actual))
            target = list(actual)
            target[4] += 1.0
            state = session.exchange(target)
            _seq, q_sent, _v = device.commands[-1]
            assert abs(q_sent[4] - 13.2) < 1e-4 and abs(q_sent[3] - 1.242609) < 1e-4   # 发出的是固件坐标
            assert all(abs(a - b) < 1e-4 for a, b in zip(state.joints, target))       # 读回的是实际角
            try:
                session.exchange([0.0, -35.0, 155.0, 2.742609, 120.0, 0.0])            # 固件 127.2° 越限
            except ValueError:
                pass
            else:
                raise AssertionError("limit not checked in firmware coordinates")
    finally:
        ds.zero_offsets = original


def main():
    test_command_matches_firmware_bytes()
    test_state_matches_firmware_bytes()
    test_clock_sync_prefers_short_round_trips_and_unwraps()
    test_joint_history_interpolation()
    test_session_flow_and_risk_levels()
    test_session_ends_on_exception()
    test_begin_rejected_and_wrong_firmware()
    test_tuning_ranges()
    test_bench_sine_profile_and_limits()
    test_joints_use_the_same_coordinates_as_move_j()
    print("PASS: dummy_stream offline tests")


if __name__ == "__main__":
    main()
