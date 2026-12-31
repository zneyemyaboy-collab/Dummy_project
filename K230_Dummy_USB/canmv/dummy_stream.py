"""流式伺服客户端：单包交换指令 + 带主控时间戳的关节角播报。

需要刷了流式伺服版主控固件（协议档案 PROFILE_STREAM，351 个端点）。协议与固件行为见
docs/FIRMWARE_STREAMING_SERVO_DESIGN.md §3～§5：

- ``read_state``：一次 USB 往返读回 6 个关节角 + 主控时间戳 + 状态位（任何模式可用，只读）；
- ``StreamSession``：进入流式模式后，每次 ``exchange`` 一包下发目标 (q, v)、一包取回状态；
  主控 200 Hz 外推、限速限加速度、软限位，``timeout_ms`` 内收不到新指令就自己减速停下。

本模块只在用户显式调用时发请求。开始流式与每次交换都经 DummyController 的锁和运动安全门
（RISK_MOTION）；结束（stream_end）和只读状态走 RISK_READ，授权过期时也一定能停。
"""

try:
    import ustruct as struct
except ImportError:
    import struct

import time

from dummy_interface import (
    EP_STREAM_EXCHANGE,
    EP_STREAM_STATE,
    JOINT_LIMITS_DEG,
    PROFILE_STREAM,
    PROFILE_POWER,
    PROFILE_RING,
    RISK_MOTION,
    RISK_READ,
    STREAM_COMMAND_BYTES,
    STREAM_FUNCTIONS,
    STREAM_PROPERTIES,
    STREAM_STATE_BYTES,
    TYPE_SIZES,
    pack_value,
    require_finite,
    unpack_value,
)


JOINTS = 6
ANGLE_SCALE = 10000.0      # int24，0.0001°
VELOCITY_SCALE = 100.0     # int16，0.01 °/s
ANGLE_RANGE_DEG = 838.8607
VELOCITY_RANGE_DEG_S = 327.67

# 状态位（与 firmware/.../stream_controller.h 的 Flag 一致）
FLAG_ENABLED = 1 << 0
FLAG_STREAMING = 1 << 1
FLAG_WATCHDOG = 1 << 2
FLAG_CLAMPED = 1 << 3
FLAG_REJECTED = 1 << 4
FLAG_MOTOR_STALE = 1 << 5
FLAG_TRACKING = 1 << 6
FLAG_STOPPING = 1 << 7
FLAG_HALTED = 1 << 8
FINISHED_SHIFT = 9

STATE_IDLE = 0
STATE_RUNNING = 1
STATE_STOPPING = 2
STATE_HALTED = 3
STATE_NAMES = ("IDLE", "RUNNING", "STOPPING", "HALTED")

FAULT_NONE = 0
FAULT_WATCHDOG = 1
FAULT_MOTOR_STALE = 2
FAULT_TRACKING = 3
FAULT_NAMES = ("无", "指令超时", "电机回包过旧", "跟踪偏差过大")

# 固件 StreamBegin 接受的范围；默认值按设计文档 §7 首测取保守值
TIMEOUT_RANGE_MS = (20, 500)
MAX_VEL_LIMIT_DEG_S = 60.0
MAX_ACC_LIMIT_DEG_S2 = 300.0
DEFAULT_TIMEOUT_MS = 100
DEFAULT_MAX_VEL_DEG_S = 10.0
DEFAULT_MAX_ACC_DEG_S2 = 30.0
JUMP_REJECT_DEG = 5.0      # 固件拒绝离当前参考超过此值的指令
LEAD_RANGE_S = (0.0, 0.1)
CATCH_UP_RANGE_DEG_S = (1.0, 20.0)

DEVICE_CLOCK_PERIOD = 1 << 32


class StreamError(Exception):
    pass


class StreamUnavailable(StreamError):
    """当前主控固件没有流式接口。"""


def _ticks_us():
    if hasattr(time, "ticks_us"):
        return time.ticks_us()
    if hasattr(time, "monotonic"):
        return int(time.monotonic() * 1000000)
    return int(time.time() * 1000000)


def _ticks_diff(new_value, old_value):
    if hasattr(time, "ticks_diff"):
        return time.ticks_diff(new_value, old_value)
    return new_value - old_value


def _sleep_us(delay_us):
    if delay_us <= 0:
        return
    if hasattr(time, "sleep_us"):
        time.sleep_us(int(delay_us))
    else:
        time.sleep(delay_us / 1000000.0)


def _put_i24(buffer, offset, value):
    raw = int(round(value))
    if raw < -0x800000 or raw > 0x7FFFFF:
        raise ValueError("int24 超出范围")
    raw &= 0xFFFFFF
    buffer[offset] = raw & 0xFF
    buffer[offset + 1] = (raw >> 8) & 0xFF
    buffer[offset + 2] = (raw >> 16) & 0xFF


def _get_i24(data, offset):
    raw = data[offset] | (data[offset + 1] << 8) | (data[offset + 2] << 16)
    if raw & 0x800000:
        raw -= 0x1000000
    return raw


def pack_command(seq, q, v):
    """打包 32 字节指令：seq(uint16) + q int24×6（0.0001°）+ v int16×6（0.01°/s）。"""
    if len(q) != JOINTS or len(v) != JOINTS:
        raise ValueError("q、v 都必须是 6 个关节")
    buffer = bytearray(STREAM_COMMAND_BYTES)
    struct.pack_into("<H", buffer, 0, seq & 0xFFFF)
    for index in range(JOINTS):
        angle = require_finite("q%d" % (index + 1), q[index],
                               -ANGLE_RANGE_DEG, ANGLE_RANGE_DEG)
        velocity = require_finite("v%d" % (index + 1), v[index],
                                  -VELOCITY_RANGE_DEG_S, VELOCITY_RANGE_DEG_S)
        _put_i24(buffer, 2 + 3 * index, angle * ANGLE_SCALE)
        struct.pack_into("<h", buffer, 20 + 2 * index,
                         int(round(velocity * VELOCITY_SCALE)))
    return bytes(buffer)


def unpack_command(data):
    """仅供测试与日志：解析 pack_command 的结果。"""
    if len(data) != STREAM_COMMAND_BYTES:
        raise ValueError("指令长度错误: %d" % len(data))
    seq = struct.unpack_from("<H", data, 0)[0]
    q = tuple(_get_i24(data, 2 + 3 * index) / ANGLE_SCALE
              for index in range(JOINTS))
    v = tuple(struct.unpack_from("<h", data, 20 + 2 * index)[0] / VELOCITY_SCALE
              for index in range(JOINTS))
    return seq, q, v


def zero_offsets():
    """K230 现场零点补偿（dummy_robot.JOINT_ZERO_OFFSETS_DEG）：实际角 = 固件读数 + 补偿。

    流式端点收发的是主控固件坐标（电机读数 + initPose）；move_j / joint_angles 用的是实际角。
    10-24 实机：J5 补偿 −7.2° 时流式读到 12.2°、实际 5°，不换算会让上层差一整圈。"""
    from dummy_robot import JOINT_ZERO_OFFSETS_DEG
    return tuple(float(value) for value in JOINT_ZERO_OFFSETS_DEG)


class StreamState:
    """主控一次状态快照（30 字节）。joints 是实际运动学关节角（°，已加零点补偿），与 move_j /
    joint_angles 同一坐标；firmware_joints 是主控固件原始坐标。"""

    def __init__(self, timestamp_us, seq, flags, joints, reply_age_ms,
                 tracking_error_deg, state, fault, firmware_joints=None):
        self.timestamp_us = timestamp_us
        self.seq = seq
        self.flags = flags
        self.joints = joints
        self.firmware_joints = joints if firmware_joints is None else firmware_joints
        self.reply_age_ms = reply_age_ms
        self.tracking_error_deg = tracking_error_deg
        self.state = state
        self.fault = fault

    @property
    def enabled(self):
        return bool(self.flags & FLAG_ENABLED)

    @property
    def streaming(self):
        return bool(self.flags & FLAG_STREAMING)

    @property
    def halted(self):
        return self.state == STATE_HALTED

    @property
    def rejected(self):
        return bool(self.flags & FLAG_REJECTED)

    @property
    def clamped(self):
        return bool(self.flags & FLAG_CLAMPED)

    def joint_finished(self, index):
        """index 为 0～5；电机回包里的“到位”标志。"""
        return bool(self.flags & (1 << (FINISHED_SHIFT + index)))

    def describe(self):
        state = (STATE_NAMES[self.state] if self.state < len(STATE_NAMES)
                 else str(self.state))
        fault = (FAULT_NAMES[self.fault] if self.fault < len(FAULT_NAMES)
                 else str(self.fault))
        return ("t=%dus seq=%d 状态=%s 故障=%s 使能=%d 回包年龄=%dms 偏差=%.1f° "
                "关节=%s" % (
                    self.timestamp_us, self.seq, state, fault,
                    1 if self.enabled else 0, self.reply_age_ms,
                    self.tracking_error_deg,
                    "/".join("%.3f" % value for value in self.joints)))


def unpack_state(data, offsets=None):
    """解析 30 字节状态：t(uint32 µs) seq flags q int24×6 age(ms) err(0.1°) state fault。

    offsets：零点补偿（见 zero_offsets）；给出时 joints 为实际角，不给时等于固件坐标。"""
    if len(data) != STREAM_STATE_BYTES:
        raise StreamError("状态长度错误: %d != %d" %
                          (len(data), STREAM_STATE_BYTES))
    timestamp_us, seq, flags = struct.unpack_from("<IHH", data, 0)
    firmware = tuple(_get_i24(data, 8 + 3 * index) / ANGLE_SCALE
                     for index in range(JOINTS))
    joints = firmware if offsets is None else tuple(
        firmware[index] + offsets[index] for index in range(JOINTS))
    return StreamState(timestamp_us, seq, flags, joints, data[26],
                       data[27] / 10.0, data[28], data[29], firmware)


class _Unwrap32:
    """把主控 32 位微秒时钟展开成单调整数（相邻两次读数间隔须小于约 35 分钟）。"""

    def __init__(self):
        self._last = None
        self._value = 0

    def __call__(self, raw):
        raw &= DEVICE_CLOCK_PERIOD - 1
        if self._last is None:
            self._value = raw
        else:
            delta = (raw - self._last) & (DEVICE_CLOCK_PERIOD - 1)
            if delta >= DEVICE_CLOCK_PERIOD // 2:
                delta -= DEVICE_CLOCK_PERIOD
            self._value += delta
        self._last = raw
        return self._value


class _UnwrapTicks:
    """把 K230 ticks_us（MicroPython 约 2^30 回绕）展开成单调整数。"""

    def __init__(self):
        self._last = None
        self._value = 0

    def __call__(self, raw):
        if self._last is None:
            self._value = raw
        else:
            self._value += _ticks_diff(raw, self._last)
        self._last = raw
        return self._value


class ClockSync:
    """K230 本地时钟 ↔ 主控时钟的偏移估计（设计文档 §3.4）。

    每次交换记下发送前 t0、收到后 t1（本地 µs）和主控时间戳 T：
    offset = T − (t0 + t1)/2。取最近 ``window`` 次里往返最短的 ``best`` 次的中位数，
    往返越短，主控采样时刻离中点越近。
    """

    def __init__(self, window=50, best=5):
        self.window = int(window)
        self.best = int(best)
        self._samples = []
        self._local = _UnwrapTicks()
        self._device = _Unwrap32()
        self.offset_us = None
        self.min_rtt_us = None

    def local(self, raw_ticks_us):
        return self._local(raw_ticks_us)

    def device(self, raw_device_us):
        return self._device(raw_device_us)

    def add(self, t0_local, t1_local, device_unwrapped):
        """t0/t1 为已展开的本地 µs，device 为已展开的主控 µs。"""
        rtt = t1_local - t0_local
        if rtt < 0:
            return self.offset_us
        offset = device_unwrapped - (t0_local + t1_local) / 2.0
        self._samples.append((rtt, offset))
        if len(self._samples) > self.window:
            self._samples.pop(0)
        ranked = sorted(self._samples)[:self.best]
        offsets = sorted(item[1] for item in ranked)
        self.offset_us = offsets[len(offsets) // 2]
        self.min_rtt_us = ranked[0][0]
        return self.offset_us

    def device_to_local(self, device_unwrapped):
        if self.offset_us is None:
            return None
        return device_unwrapped - self.offset_us

    def local_to_device(self, local_unwrapped):
        if self.offset_us is None:
            return None
        return local_unwrapped + self.offset_us


class JointHistory:
    """按主控时间戳保存最近的关节角，插值出任意时刻（如相机曝光时刻）的关节角。"""

    def __init__(self, capacity=64):
        self.capacity = int(capacity)
        self._items = []

    def add(self, device_unwrapped, joints):
        if self._items and device_unwrapped <= self._items[-1][0]:
            return   # 同一快照重复读到，或乱序
        self._items.append((device_unwrapped, tuple(joints)))
        if len(self._items) > self.capacity:
            self._items.pop(0)

    def __len__(self):
        return len(self._items)

    def span(self):
        if not self._items:
            return None
        return self._items[0][0], self._items[-1][0]

    def at(self, device_unwrapped):
        """线性插值；超出已记录范围返回 None（不外推）。"""
        items = self._items
        if not items or device_unwrapped < items[0][0] or device_unwrapped > items[-1][0]:
            return None
        low, high = 0, len(items) - 1
        while high - low > 1:
            middle = (low + high) // 2
            if items[middle][0] <= device_unwrapped:
                low = middle
            else:
                high = middle
        t0, q0 = items[low]
        t1, q1 = items[high]
        if t1 == t0:
            return q0
        ratio = (device_unwrapped - t0) / float(t1 - t0)
        return tuple(a + (b - a) * ratio for a, b in zip(q0, q1))


def _require_stream_profile(robot):
    profile = getattr(robot.protocol, "profile", None)
    if profile not in (PROFILE_STREAM, PROFILE_POWER, PROFILE_RING):
        raise StreamUnavailable(
            "主控固件没有流式接口（当前协议档案=%s），需要刷流式伺服版固件" % profile)


def _read_raw_state(protocol, offsets):
    return unpack_state(protocol.call(
        EP_STREAM_STATE, expected_length=STREAM_STATE_BYTES), offsets)


def read_state(robot):
    """只读：一次往返读回实际关节角 + 主控时间戳 + 状态位（任何模式可用）。"""
    _require_stream_profile(robot)
    offsets = zero_offsets()
    return robot._run(RISK_READ, "STREAM_STATE",
                      lambda: _read_raw_state(robot.protocol, offsets))


def read_stats(robot):
    """只读：流式参数与累计计数（主控上电后累计）。"""
    _require_stream_profile(robot)

    def operation():
        result = {}
        for name, endpoint, value_type, _access in STREAM_PROPERTIES:
            payload = robot.protocol.call(
                endpoint, expected_length=TYPE_SIZES[value_type])
            result[name] = unpack_value(value_type, payload)
        return result
    return robot._run(RISK_READ, "STREAM_STATS", operation)


def set_tuning(robot, lead_s=None, catch_up_deg_s=None):
    """设置给电机的目标超前量与限速余量；下一次 stream_begin 起生效。"""
    _require_stream_profile(robot)
    writes = []
    endpoints = {name: (endpoint, value_type)
                 for name, endpoint, value_type, _access in STREAM_PROPERTIES}
    if lead_s is not None:
        value = require_finite("lead_s", lead_s, *LEAD_RANGE_S)
        writes.append((endpoints["stream_lead_s"], value))
    if catch_up_deg_s is not None:
        value = require_finite("catch_up_deg_s", catch_up_deg_s,
                               *CATCH_UP_RANGE_DEG_S)
        writes.append((endpoints["stream_catch_up"], value))
    if not writes:
        return None

    def operation():
        for (endpoint, value_type), value in writes:
            robot.protocol.call(endpoint, pack_value(value_type, value))
    return robot._run(RISK_MOTION, "STREAM_TUNING", operation)


class StreamSession:
    """一次流式伺服会话。推荐用 with 语句，异常退出时也会 stream_end。

        with StreamSession(dc.robot_api(), max_vel=10, max_acc=30) as session:
            state = session.exchange(q, v)

    ``robot`` 是 DummyController.robot_api() 返回的 DummyRobotAPI。
    """

    def __init__(self, robot, timeout_ms=DEFAULT_TIMEOUT_MS,
                 max_vel=DEFAULT_MAX_VEL_DEG_S, max_acc=DEFAULT_MAX_ACC_DEG_S2,
                 clock_us=None, history=64):
        _require_stream_profile(robot)
        if (not isinstance(timeout_ms, int) or isinstance(timeout_ms, bool) or
                not TIMEOUT_RANGE_MS[0] <= timeout_ms <= TIMEOUT_RANGE_MS[1]):
            raise ValueError("timeout_ms 必须是 %d～%d 的整数" % TIMEOUT_RANGE_MS)
        self.robot = robot
        self.timeout_ms = timeout_ms
        self.max_vel = require_finite("max_vel", max_vel, 0.1, MAX_VEL_LIMIT_DEG_S)
        self.max_acc = require_finite("max_acc", max_acc, 0.1, MAX_ACC_LIMIT_DEG_S2)
        self._clock = clock_us or _ticks_us
        self.offsets = zero_offsets()       # 会话期间固定：收发都按同一份补偿换算
        self.clock = ClockSync()
        self.history = JointHistory(history)
        self.seq = 0
        self.active = False
        self.last_state = None
        self.exchanges = 0
        self.max_rtt_us = 0

    def begin(self):
        if self.active:
            raise StreamError("流式会话已经开始")

        def operation():
            spec = STREAM_FUNCTIONS["stream_begin"]
            return self.robot._invoke_spec(
                spec, (self.timeout_ms, self.max_vel, self.max_acc))
        accepted = self.robot._run(RISK_MOTION, "STREAM_BEGIN", operation)
        if not accepted:
            raise StreamError(
                "主控拒绝进入流式模式：须已使能、静止、处于点位模式，"
                "或上次故障后参考尚未停稳")
        self.active = True
        self.last_state = self._exchange_raw(EP_STREAM_STATE, b"", RISK_READ,
                                             "STREAM_STATE")
        self.seq = self.last_state.seq
        return self.last_state

    def _exchange_raw(self, endpoint, payload, risk, stage):
        protocol = self.robot.protocol

        def operation():
            t0 = self._clock()
            data = protocol.call(endpoint, payload, STREAM_STATE_BYTES)
            t1 = self._clock()
            return t0, t1, data
        t0, t1, data = self.robot._run(risk, stage, operation)
        state = unpack_state(data, self.offsets)
        local0 = self.clock.local(t0)
        local1 = self.clock.local(t1)
        device = self.clock.device(state.timestamp_us)
        self.clock.add(local0, local1, device)
        self.history.add(device, state.joints)
        rtt = local1 - local0
        if rtt > self.max_rtt_us:
            self.max_rtt_us = rtt
        self.last_state = state
        return state

    def exchange(self, q, v=None):
        """下发目标实际关节角 q（°，与 move_j 同一坐标）与速度前馈 v（°/s），返回主控最新状态。

        目标离主控当前参考超过 5° 会被主控拒绝（state.rejected）；v 超过 max_vel 会被钳制。
        """
        if not self.active:
            raise StreamError("流式会话尚未开始")
        if v is None:
            v = (0.0,) * JOINTS
        checked = []
        for index in range(JOINTS):
            minimum, maximum = JOINT_LIMITS_DEG[index]
            name = "q%d(度)" % (index + 1)
            # 与 move_j 相同：限位属于固件坐标，先把实际角换算成固件指令再检查
            checked.append(require_finite(
                name, require_finite(name, q[index]) - self.offsets[index],
                minimum, maximum))
        self.seq = (self.seq + 1) & 0xFFFF
        payload = pack_command(self.seq, checked, v)
        state = self._exchange_raw(
            EP_STREAM_EXCHANGE, payload, RISK_MOTION, "STREAM_EXCHANGE")
        self.exchanges += 1
        return state

    def poll(self):
        """只读一次状态（不发指令，不喂看门狗）。"""
        return self._exchange_raw(EP_STREAM_STATE, b"", RISK_READ, "STREAM_STATE")

    def end(self, wait_ms=3000):
        """请求按 max_acc 减速停下并退出流式模式；wait_ms>0 时等到主控回到 IDLE。"""
        if not self.active:
            return self.last_state

        def operation():
            self.robot._invoke_spec(STREAM_FUNCTIONS["stream_end"])
        try:
            self.robot._run(RISK_READ, "STREAM_END", operation)
        finally:
            self.active = False
        if wait_ms <= 0:
            return self.last_state
        started = self._clock()
        while True:
            state = self.poll()
            if state.state == STATE_IDLE:
                return state
            if _ticks_diff(self._clock(), started) > wait_ms * 1000:
                raise StreamError("stream_end 后 %d ms 仍未回到 IDLE：%s" %
                                  (wait_ms, state.describe()))
            _sleep_us(10000)

    def joints_at_local(self, local_raw_us):
        """按 K230 本地 ticks_us 时刻（如相机帧时间）插值关节角；时钟未对齐或超出范围返回 None。"""
        device = self.clock.local_to_device(self.clock.local(local_raw_us))
        if device is None:
            return None
        return self.history.at(device)

    def __enter__(self):
        self.begin()
        return self

    def __exit__(self, exc_type, exc, traceback):
        try:
            self.end()
        except Exception:
            if exc_type is None:
                raise
        return False


def bench_sine(robot, joint=0, amplitude_deg=2.0, frequency_hz=0.5,
               cycles=2, rate_hz=50, timeout_ms=DEFAULT_TIMEOUT_MS,
               max_vel=DEFAULT_MAX_VEL_DEG_S, max_acc=DEFAULT_MAX_ACC_DEG_S2,
               clock_us=None, sleep_us=None):
    """台架测试（在 K230 上跑）：单关节 q0 + A·(1 − cos ωt)，起止速度都为 0。

    返回逐拍记录，延迟和误差由电脑侧离线计算（主控时间戳对齐）。默认 J1、A=2°（0～4°）、
    0.5 Hz、两个周期，峰值速度 6.3°/s、峰值加速度 19.7°/s²，都在首测限值内。
    """
    import math

    if not isinstance(joint, int) or isinstance(joint, bool) or not 0 <= joint < JOINTS:
        raise ValueError("joint 必须是 0～5")
    amplitude = require_finite("amplitude_deg", amplitude_deg, 0.1, 5.0)
    frequency = require_finite("frequency_hz", frequency_hz, 0.05, 2.0)
    rate = require_finite("rate_hz", rate_hz, 5.0, 100.0)
    if not isinstance(cycles, int) or isinstance(cycles, bool) or not 1 <= cycles <= 10:
        raise ValueError("cycles 必须是 1～10")
    omega = 2.0 * math.pi * frequency
    if amplitude * omega > max_vel or amplitude * omega * omega > max_acc:
        raise ValueError("正弦峰值速度 / 加速度超过本次 max_vel / max_acc")
    clock = clock_us or _ticks_us
    sleep = sleep_us or _sleep_us
    period_us = int(1000000 / rate)
    duration_us = int(cycles * 1000000 / frequency)

    session = StreamSession(robot, timeout_ms, max_vel, max_acc, clock_us=clock)
    samples = []
    with session:
        start_state = session.last_state
        q0 = list(start_state.joints)
        minimum, maximum = JOINT_LIMITS_DEG[joint]
        if q0[joint] - session.offsets[joint] + 2 * amplitude > maximum - 2.0:
            raise ValueError("J%d 起点离上限太近" % (joint + 1))
        started = clock()
        next_tick = 0
        while True:
            elapsed = _ticks_diff(clock(), started)
            if elapsed > duration_us:
                break
            t = elapsed / 1000000.0
            q = list(q0)
            v = [0.0] * JOINTS
            q[joint] = q0[joint] + amplitude * (1.0 - math.cos(omega * t))
            v[joint] = amplitude * omega * math.sin(omega * t)
            state = session.exchange(q, v)
            samples.append((elapsed, q[joint], v[joint], state.timestamp_us,
                            state.joints[joint], state.flags, state.state,
                            state.fault, state.tracking_error_deg))
            if state.halted:
                break
            next_tick += period_us
            sleep(next_tick - _ticks_diff(clock(), started))
        if not session.last_state.halted:
            for _ in range(int(rate)):   # 停在起点保持 1 s（终点速度本来就是 0）
                session.exchange(q0, [0.0] * JOINTS)
                sleep(period_us)
    return {
        "joint": joint,
        "amplitude_deg": amplitude,
        "frequency_hz": frequency,
        "rate_hz": rate,
        "start_joints": tuple(q0),
        "clock_offset_us": session.clock.offset_us,
        "min_rtt_us": session.clock.min_rtt_us,
        "max_rtt_us": session.max_rtt_us,
        "exchanges": session.exchanges,
        "final_state": session.last_state.describe(),
        # (本地 µs, 指令角, 指令速度, 主控 µs, 实测角, flags, state, fault, 偏差)
        "samples": samples,
    }
