"""长期运行的 Dummy 控制器、状态机与带安全门的完整机器人 API。"""

import gc
import os
import sys
import time

from dummy_fibre import (
    DEVICE_PATH,
    DisconnectedError,
    DummyRGB,
    FibreProtocol,
    ProtocolError,
    ProtocolStats,
    RGB_MODE_NAMES,
    TimeoutError,
    USBSerialTransport,
)
from dummy_interface import (
    PROFILE_RING,
    RISK_MAINTENANCE,
    RISK_MOTION,
    RISK_READ,
    joint_function_spec,
    pack_value,
)
from dummy_robot import DummyRobotAPI
from protocol_cache import ProtocolCache
from status_logger import StatusLogger, format_elapsed, ticks_diff, ticks_ms


APP_VERSION = "2.4.0"
# 心跳只用于确认连接仍在工作；视觉摘要另有独立节流，默认不占用串口带宽。
HEARTBEAT_INTERVAL_MS = 10000
PROBE_INTERVAL_MS = 5000
RECONNECT_INTERVAL_MS = 2000
LOOP_INTERVAL_MS = 100
FAILURE_THRESHOLD = 3
MOTION_CONFIRM_TOKEN = "I_UNDERSTAND_MOTION"
MAINTENANCE_CONFIRM_TOKEN = "I_ACCEPT_MAINTENANCE"
DEFAULT_MOTION_ARM_SECONDS = 300
DEFAULT_MAINTENANCE_ARM_SECONDS = 120
DEFAULT_JOINT_CURRENT_LIMIT_A = 1.5
JOINT_COUNT = 6
# 这些阶段仍走锁和安全门，只是成功时不逐条记日志（dummy_stream 高频交换）
QUIET_STAGES = ("STREAM_EXCHANGE",)

BOOTING = "BOOTING"
WAIT_USB = "WAIT_USB"
ENUMERATING = "ENUMERATING"
OPENING = "OPENING"
VERIFYING = "VERIFYING"
READY = "READY"
DISCONNECTED = "DISCONNECTED"
RECONNECTING = "RECONNECTING"
FAULT = "FAULT"

STATE_LABELS = {
    BOOTING: "启动中",
    WAIT_USB: "等待 USB",
    ENUMERATING: "枚举中",
    OPENING: "打开设备",
    VERIFYING: "校验协议",
    READY: "就绪",
    DISCONNECTED: "已断开",
    RECONNECTING: "重连中",
    FAULT: "故障",
}


def _state_text(state):
    return "%s(%s)" % (state, STATE_LABELS.get(state, "未知状态"))


def _rgb_text(value):
    """返回便于阅读的中文值，同时保留稳定的英文标记。"""
    if value is None:
        return "unknown(未知)"
    return "enabled(已启用)" if value else "disabled(已关闭)"


def _rgb_short_text(value):
    """Return a short value for the periodic one-line heartbeat."""
    if value is None:
        return "未知"
    return "开启" if value else "关闭"


def _rgb_mode_text(value):
    """返回灯环模式编号和对应的中文效果名称。"""
    if value is None:
        return "未知"
    if 0 <= value < len(RGB_MODE_NAMES):
        return "%d(%s)" % (value, RGB_MODE_NAMES[value])
    return str(value)


def _sleep_ms(delay_ms):
    if hasattr(time, "sleep_ms"):
        time.sleep_ms(delay_ms)
    else:
        time.sleep(delay_ms / 1000.0)


def _ticks_add(value, delta):
    if hasattr(time, "ticks_add"):
        return time.ticks_add(value, delta)
    return value + delta


def _due(now, deadline):
    return deadline is None or ticks_diff(now, deadline) >= 0


def _path_exists(path):
    try:
        os.stat(path)
        return True
    except OSError:
        return False


class DummyController:
    """连接状态机；启动只监测，运动和维护命令必须显式授权。"""

    def __init__(self, logger=None, clock=None, path_exists=None,
                 transport_factory=None, protocol_factory=None,
                 protocol_cache=None,
                 heartbeat_interval_ms=HEARTBEAT_INTERVAL_MS,
                 probe_interval_ms=PROBE_INTERVAL_MS,
                 reconnect_interval_ms=RECONNECT_INTERVAL_MS,
                 failure_threshold=FAILURE_THRESHOLD):
        self.clock = clock or ticks_ms
        self.logger = logger or StatusLogger(clock=self.clock)
        self.path_exists = path_exists or _path_exists
        self.transport_factory = transport_factory or self._make_transport
        self.protocol_factory = protocol_factory or self._make_protocol
        self.protocol_cache = protocol_cache or ProtocolCache(
            logger=self.logger)
        self.heartbeat_interval_ms = heartbeat_interval_ms
        self.probe_interval_ms = probe_interval_ms
        self.reconnect_interval_ms = reconnect_interval_ms
        self.failure_threshold = failure_threshold

        self.state = BOOTING
        self.stats_data = ProtocolStats()
        self.transport = None
        self.protocol = None
        self.rgb = None
        self.robot = None
        self.rgb_enabled = None
        self.rgb_mode_value = None
        self.reconnect_attempts = 0
        self.protocol_verification = "未校验"
        self.dummy_serial_number = None
        self.last_error_stage = None
        self.last_error_uptime_ms = None
        self._last_heartbeat_ms = None
        self._next_probe_ms = None
        self._next_action_ms = None
        self._running = False
        self._worker_started = False
        self._cache_use_recorded = False
        self._motion_armed_until_ms = None
        self._maintenance_armed_until_ms = None
        self._lock = None
        self.joint_current_limits_a = None
        try:
            import _thread
            self._lock = _thread.allocate_lock()
        except ImportError:
            pass

    def _make_transport(self):
        return USBSerialTransport(logger=self.logger)

    def _make_protocol(self, transport, logger, stats_data):
        return FibreProtocol(
            transport, logger=logger, stats=stats_data,
            debug=logger.debug_enabled)

    def _acquire(self):
        if self._lock is not None:
            self._lock.acquire()

    def _release(self):
        if self._lock is not None:
            self._lock.release()

    def _transition(self, new_state):
        if new_state == self.state:
            return
        previous = self.state
        self.state = new_state
        # Keep the machine-readable state codes first; add Chinese for the
        # operator without breaking existing log parsers.
        self.logger.info(
            "STATE", "%s -> %s | %s -> %s" %
            (previous, new_state, STATE_LABELS.get(previous, "未知状态"),
             STATE_LABELS.get(new_state, "未知状态")))

    def _close(self):
        if self.transport is not None:
            try:
                self.transport.close()
            except Exception as error:
                self.logger.warn("USB", "关闭设备失败: %s" % repr(error))
        self.transport = None
        self.protocol = None
        self.rgb = None
        self.robot = None
        self.rgb_enabled = None
        self.rgb_mode_value = None
        self.joint_current_limits_a = None
        self.protocol_verification = "未校验"
        self.dummy_serial_number = None
        self._disarm_unlocked(log=False)

    def _save_protocol_cache(self, serial_number, fast_boots):
        try:
            self.protocol_cache.save(
                serial_number, self.protocol.descriptor_fingerprint,
                fast_boots, self.protocol.profile)
            return True
        except Exception as error:
            self.logger.warn(
                "PROTO", "协议缓存写入失败，下次将完整校验: %s" %
                str(error))
            return False

    def _verify_protocol_with_cache(self):
        """优先快速校验；传输故障保留缓存，确认不匹配才完整校验。"""
        record = self.protocol_cache.load()
        if record is not None:
            self.logger.info(
                "PROTO", "发现可信缓存，执行快速校验（快速启动计数=%d/%d）" %
                (record["fast_boots"],
                 self.protocol_cache.full_verify_interval))
            try:
                self.protocol.fast_verify_descriptor(
                    record["fingerprint"], record["fingerprint_version"],
                    record["profile"])
                serial_number = self.protocol.read_reference_serial_number()
                if serial_number != record["serial_number"]:
                    raise ProtocolError(
                        "设备序列号变化: 当前=%d 缓存=%d" %
                        (serial_number, record["serial_number"]))
            except (DisconnectedError, TimeoutError) as error:
                # USB 瞬断/超时不代表协议或设备身份发生变化。保留已由完整
                # 校验生成的缓存，让状态机重连后重新尝试快速校验；此处若删
                # 缓存会把一次链路抖动放大成数分钟的完整描述读取。
                self.protocol.reset_verification()
                self.logger.warn(
                    "PROTO", "快速校验遇到临时通信故障，保留缓存并等待重连: %s" %
                    str(error))
                raise
            except Exception as error:
                self.protocol.reset_verification()
                self.protocol_cache.invalidate()
                self.logger.warn(
                    "PROTO", "快速校验未通过，将自动完整校验: %s" %
                    str(error))
            else:
                self.protocol_verification = "快速缓存校验"
                self.dummy_serial_number = serial_number
                if not self._cache_use_recorded:
                    self._cache_use_recorded = self._save_protocol_cache(
                        serial_number, record["fast_boots"] + 1)
                self.logger.ok(
                    "PROTO", "快速校验通过，设备序列号=%d" %
                    serial_number)
                return
        else:
            self.logger.info(
                "PROTO", "%s，执行完整协议校验" %
                self.protocol_cache.last_reason)

        self.protocol.read_and_verify_descriptor(keep_descriptor=False)
        self.protocol_verification = "完整校验"
        try:
            serial_number = self.protocol.read_reference_serial_number()
        except Exception as error:
            # 完整 CRC 与全部端点 schema 已通过，控制功能可以安全运行；
            # 但缺少设备身份时绝不生成快速启动缓存。
            self.protocol_cache.invalidate()
            self.logger.warn(
                "PROTO", "设备序列号读取失败，未生成快速缓存: %s" %
                str(error))
            self.dummy_serial_number = None
        else:
            self.dummy_serial_number = serial_number
            self._cache_use_recorded = self._save_protocol_cache(
                serial_number, 0)
            if self._cache_use_recorded:
                self.logger.info(
                    "PROTO", "完整校验结果已缓存，后续启动可快速校验")

    def _apply_default_joint_current_limits(self):
        """协议校验后、READY 前为 J1～J6 写入默认 1.5A 电流上限。

        这里只调用六个关节的 set_current_limit 端点，不使能电机、不下发
        位置或速度。任一关节写入失败都会阻止控制器进入 READY，避免部分
        关节仍沿用未知电流上限。
        """
        applied = []
        for index in range(1, JOINT_COUNT + 1):
            trigger, inputs, output = joint_function_spec(
                index, "set_current_limit")
            if output is not None or len(inputs) != 1:
                raise RuntimeError("关节电流上限协议定义异常")
            endpoint, value_type = inputs[0]
            self.protocol.call(
                endpoint,
                pack_value(value_type, DEFAULT_JOINT_CURRENT_LIMIT_A))
            self.protocol.call(trigger)
            applied.append(DEFAULT_JOINT_CURRENT_LIMIT_A)
        self.joint_current_limits_a = tuple(applied)
        self.logger.ok(
            "CURRENT",
            "J1～J6 默认电流上限均已设置为 %.3fA；未改变电机使能与位置" %
            DEFAULT_JOINT_CURRENT_LIMIT_A)

    def _record_error(self, stage, error, failures_before=None):
        if failures_before is None or self.stats_data.failures == failures_before:
            self.stats_data.record_failure(error)
        self.last_error_stage = stage
        self.last_error_uptime_ms = self.logger.uptime_ms()
        self.logger.error(stage, "异常类型=%s，原因=%s" %
                          (error.__class__.__name__, str(error)))

    def _schedule_reconnect(self, now):
        self._next_action_ms = _ticks_add(now, self.reconnect_interval_ms)

    def _handle_error(self, stage, error, failures_before=None):
        now = self.clock()
        self._record_error(stage, error, failures_before)
        if isinstance(error, DisconnectedError):
            self._close()
            self._transition(DISCONNECTED)
            self._schedule_reconnect(now)
            return
        if (self.state == READY and
                self.stats_data.consecutive_failures < self.failure_threshold):
            self.logger.warn(
                "PROTO", "协议失败，仍可重试；连续失败=%d/%d" %
                (self.stats_data.consecutive_failures, self.failure_threshold))
            return
        self._close()
        self._transition(FAULT)
        self._schedule_reconnect(now)

    def _heartbeat(self, now, force=False):
        if (not force and self._last_heartbeat_ms is not None and
                ticks_diff(now, self._last_heartbeat_ms) <
                self.heartbeat_interval_ms):
            return
        self._last_heartbeat_ms = now
        online = self.state == READY
        ack = "ok" if online and self.stats_data.last_ack_sequence is not None else "none"
        message = (
            "K230%s | Dummy%s | %s | ACK%s | RGB%s | 模式%s | 计数%d/%d/%d" %
            ("运行" if self._running else "停止",
             "在线" if online else "离线",
             _state_text(self.state),
             "正常" if ack == "ok" else "无",
             _rgb_short_text(self.rgb_enabled),
             _rgb_mode_text(self.rgb_mode_value),
             self.stats_data.requests, self.stats_data.successes,
             self.stats_data.failures))
        if online:
            self.logger.ok("STATUS", message)
        else:
            self.logger.info("STATUS", message)

    def step(self):
        """Advance the state machine once; safe for deterministic tests."""
        self._acquire()
        try:
            self._step_unlocked()
        finally:
            self._release()

    def _step_unlocked(self):
        now = self.clock()

        if self.state == BOOTING:
            platform = "unknown"
            try:
                platform = "%s %s" % (sys.implementation.name,
                                       sys.implementation.version)
            except Exception:
                pass
            self.logger.info("BOOT", "K230 控制器启动，版本=%s" % APP_VERSION)
            self.logger.info("K230", "运行时=%s" % platform)
            self._transition(WAIT_USB)
            self._heartbeat(now, True)
            return

        if self.state == WAIT_USB:
            if self.path_exists(DEVICE_PATH):
                self.logger.info("USB", "检测到设备节点 %s" % DEVICE_PATH)
                self._transition(ENUMERATING)
            else:
                self._heartbeat(now)
            return

        if self.state == ENUMERATING:
            self._transition(OPENING)
            return

        if self.state == OPENING:
            failures_before = self.stats_data.failures
            try:
                self.transport = self.transport_factory()
                self.protocol = self.protocol_factory(
                    self.transport, self.logger, self.stats_data)
                self.protocol.set_debug(self.logger.debug_enabled)
                self._transition(VERIFYING)
            except Exception as error:
                self._handle_error("OPENING", error, failures_before)
            return

        if self.state == VERIFYING:
            failures_before = self.stats_data.failures
            try:
                self._verify_protocol_with_cache()
                gc.collect()
                self.rgb = DummyRGB(self.protocol, logger=self.logger)
                verified_protocol = self.protocol
                self.robot = DummyRobotAPI(
                    verified_protocol,
                    lambda risk, stage, operation:
                    self._execute_robot_api(
                        risk, stage, operation, verified_protocol),
                    logger=self.logger)
                self._apply_default_joint_current_limits()
                self.reconnect_attempts = 0
                self._next_probe_ms = _ticks_add(now, self.probe_interval_ms)
                self._transition(READY)
                self.logger.ok(
                    "PROTO", "Fibre 全接口就绪，方式=%s，档案=%s，端点=%d，CRC=0x%04X" %
                    (self.protocol_verification, self.protocol.profile,
                     self.protocol.endpoint_count,
                     self.protocol.interface_json_crc))
                self._heartbeat(now, True)
            except Exception as error:
                self._handle_error("VERIFYING", error, failures_before)
            return

        if self.state == READY:
            if not self.path_exists(DEVICE_PATH):
                self.logger.warn("USB", "Dummy 设备节点消失")
                self._close()
                self._transition(DISCONNECTED)
                self._schedule_reconnect(now)
                self._heartbeat(now, True)
                return
            if _due(now, self._next_probe_ms):
                failures_before = self.stats_data.failures
                try:
                    self.protocol.probe()
                    self._next_probe_ms = _ticks_add(now, self.probe_interval_ms)
                except Exception as error:
                    self._next_probe_ms = _ticks_add(now, self.probe_interval_ms)
                    self._handle_error("PROTO", error, failures_before)
            self._heartbeat(now)
            return

        if self.state in (DISCONNECTED, FAULT):
            self._heartbeat(now)
            if _due(now, self._next_action_ms):
                self._transition(RECONNECTING)
            return

        if self.state == RECONNECTING:
            self.reconnect_attempts += 1
            self.logger.info("USB", "正在重连，第 %d 次尝试" %
                             self.reconnect_attempts)
            if self.path_exists(DEVICE_PATH):
                self._transition(ENUMERATING)
            else:
                self._transition(WAIT_USB)
            return

    def _worker(self):
        while self._running:
            try:
                self.step()
            except Exception as error:
                self._acquire()
                try:
                    self._record_error("WORKER", error)
                    self._close()
                    self._transition(FAULT)
                    self._schedule_reconnect(self.clock())
                finally:
                    self._release()
            _sleep_ms(LOOP_INTERVAL_MS)
        self._worker_started = False

    def start(self):
        if self._running:
            self.logger.debug("BOOT", "控制器已在运行")
            return True
        try:
            import _thread
        except ImportError:
            self.logger.error(
                "BOOT", "后台线程不可用，请调用 run_forever()")
            return False
        self._running = True
        self._worker_started = True
        _thread.start_new_thread(self._worker, ())
        return True

    def run_forever(self):
        self._running = True
        self._worker_started = True
        self._worker()

    def stop(self):
        self._running = False
        self.logger.info("BOOT", "已请求停止控制器")

    def set_debug(self, enabled):
        if not isinstance(enabled, bool):
            raise ValueError("debug 参数必须是 bool")
        result = self.logger.set_debug(enabled)
        if self.protocol is not None:
            self.protocol.set_debug(enabled)
        return result

    def status(self):
        now = self.clock()
        last_ack = ("none" if self.stats_data.last_ack_sequence is None
                    else "0x%04X" % self.stats_data.last_ack_sequence)
        last_ack_age = ("none" if self.stats_data.last_ack_ms is None else
                        str(max(0, ticks_diff(ticks_ms(),
                                              self.stats_data.last_ack_ms))))
        rgb_enabled = _rgb_text(self.rgb_enabled)
        mode = _rgb_mode_text(self.rgb_mode_value)
        crc = ("none" if self.protocol is None or
               not self.protocol.descriptor_verified else
               "0x%04X" % self.protocol.interface_json_crc)
        level_logger = self.logger.ok if self.state == READY else self.logger.info
        level_logger("STATUS", "状态=%s | 设备%s | 节点%s | 打开%s" %
                     (_state_text(self.state),
                      "在线" if self.state == READY else "离线",
                      "存在" if self.path_exists(DEVICE_PATH) else "缺失",
                      "是" if self.transport is not None else "否"))
        level_logger("STATUS", "运行时间=%dms | CRC=%s | ACK=%s | 距今=%sms" %
                     (self.logger.uptime_ms(), crc, last_ack, last_ack_age))
        level_logger(
            "STATUS", "协议校验=%s | 设备序列号=%s" %
            (self.protocol_verification,
             "未知" if self.dummy_serial_number is None else
             str(self.dummy_serial_number)))
        level_logger(
            "STATUS", "RGB=%s | 模式=%s | 请求%d | 成功%d | 失败%d | 连续失败%d" %
            (_rgb_short_text(self.rgb_enabled), mode,
             self.stats_data.requests, self.stats_data.successes,
             self.stats_data.failures, self.stats_data.consecutive_failures))
        current_limits = self.joint_current_limits_a
        level_logger(
            "STATUS", "关节电流上限=%s" %
            ("未知" if current_limits is None else
             ", ".join("J%d=%.3fA" % (index + 1, value)
                       for index, value in enumerate(current_limits))))
        authorization = self.authorization_status(log=False)
        level_logger(
            "STATUS", "运动授权=%s | 维护授权=%s" %
            ("有效" if authorization["motion_armed"] else "锁定",
             "有效" if authorization["maintenance_armed"] else "锁定"))
        return {
            "state": self.state,
            "uptime_ms": self.logger.uptime_ms(),
            "dummy_online": self.state == READY,
            "last_ack_sequence": self.stats_data.last_ack_sequence,
            "rgb_enabled": self.rgb_enabled,
            "rgb_mode": self.rgb_mode_value,
            "motion_armed": authorization["motion_armed"],
            "maintenance_armed": authorization["maintenance_armed"],
            "protocol_verification": self.protocol_verification,
            "dummy_serial_number": self.dummy_serial_number,
            "joint_current_limits_a": self.joint_current_limits_a,
            "now_ms": now,
        }

    def note_joint_current_limit(self, index, current):
        """记录已由公开 API 成功写入的电流上限，供状态查询使用。"""
        self._acquire()
        try:
            current = float(current)
            values = (list(self.joint_current_limits_a)
                      if self.joint_current_limits_a is not None else
                      [None] * JOINT_COUNT)
            if index == 0:
                values = [current] * JOINT_COUNT
            elif 1 <= index <= JOINT_COUNT:
                values[index - 1] = current
            self.joint_current_limits_a = tuple(values)
        finally:
            self._release()

    def stats(self):
        last_ack_age = ("none" if self.stats_data.last_ack_ms is None else
                        str(max(0, ticks_diff(ticks_ms(),
                                              self.stats_data.last_ack_ms))))
        last_error = "none"
        if self.stats_data.last_error_type is not None:
            error_time = ("unknown" if self.last_error_uptime_ms is None else
                          format_elapsed(self.last_error_uptime_ms))
            last_error = "%s at=%s %s: %s" % (
                self.last_error_stage or "PROTO",
                error_time,
                self.stats_data.last_error_type,
                self.stats_data.last_error_message)
            if len(last_error) > 48:
                last_error = last_error[:45] + "..."
        self.logger.info(
            "STATS", "请求%d | 成功%d | 失败%d | 连续失败%d" %
            (self.stats_data.requests, self.stats_data.successes,
             self.stats_data.failures, self.stats_data.consecutive_failures))
        self.logger.info(
            "STATS", "最近 ACK=%s | 距今=%sms" %
            ("none" if self.stats_data.last_ack_sequence is None else
             "0x%04X" % self.stats_data.last_ack_sequence, last_ack_age))
        self.logger.info("STATS", "最近错误=%s" % last_error)
        return self.stats_data

    def _require_ready(self):
        if (self.state != READY or self.protocol is None or
                self.rgb is None or self.robot is None):
            raise RuntimeError("Dummy 尚未就绪(state=%s)" % self.state)

    def _deadline_active(self, deadline):
        return deadline is not None and ticks_diff(deadline, self.clock()) > 0

    def _disarm_unlocked(self, log=True):
        was_armed = (self._motion_armed_until_ms is not None or
                     self._maintenance_armed_until_ms is not None)
        self._motion_armed_until_ms = None
        self._maintenance_armed_until_ms = None
        if log and was_armed:
            self.logger.warn("SAFETY", "运动与维护授权已锁定")

    def _validate_arm_seconds(self, timeout_s, maximum):
        if (not isinstance(timeout_s, int) or isinstance(timeout_s, bool) or
                timeout_s < 10 or timeout_s > maximum):
            raise ValueError("timeout_s 必须是 10～%d 的整数秒" % maximum)
        return timeout_s

    def arm_motion(self, token, timeout_s=DEFAULT_MOTION_ARM_SECONDS):
        if token != MOTION_CONFIRM_TOKEN:
            raise ValueError("运动确认口令不匹配")
        timeout_s = self._validate_arm_seconds(timeout_s, 3600)
        self._acquire()
        try:
            self._require_ready()
            if self.protocol.static_fallback_active:
                raise RuntimeError("静态协议回退状态下禁止运动")
            self._motion_armed_until_ms = _ticks_add(
                self.clock(), timeout_s * 1000)
            self._maintenance_armed_until_ms = None
            self.logger.warn(
                "SAFETY", "运动接口已临时解锁，有效期=%d 秒" % timeout_s)
            return True
        finally:
            self._release()

    def arm_maintenance(self, token,
                        timeout_s=DEFAULT_MAINTENANCE_ARM_SECONDS):
        if token != MAINTENANCE_CONFIRM_TOKEN:
            raise ValueError("维护确认口令不匹配")
        timeout_s = self._validate_arm_seconds(timeout_s, 600)
        self._acquire()
        try:
            self._require_ready()
            if not self._deadline_active(self._motion_armed_until_ms):
                raise RuntimeError("请先解锁运动接口")
            self._maintenance_armed_until_ms = _ticks_add(
                self.clock(), timeout_s * 1000)
            self.logger.warn(
                "SAFETY", "高危维护接口已临时解锁，有效期=%d 秒" % timeout_s)
            return True
        finally:
            self._release()

    def disarm(self):
        self._acquire()
        try:
            self._disarm_unlocked(log=True)
            return True
        finally:
            self._release()

    def authorization_status(self, log=True):
        motion = self._deadline_active(self._motion_armed_until_ms)
        maintenance = (motion and
                       self._deadline_active(
                           self._maintenance_armed_until_ms))
        if not motion:
            self._motion_armed_until_ms = None
            self._maintenance_armed_until_ms = None
        elif not maintenance:
            self._maintenance_armed_until_ms = None
        result = {
            "motion_armed": motion,
            "maintenance_armed": maintenance,
        }
        if log:
            self.logger.info(
                "SAFETY", "运动授权=%s | 维护授权=%s" %
                ("有效" if motion else "锁定",
                 "有效" if maintenance else "锁定"))
        return result

    def _require_risk_authorization(self, risk):
        if risk == RISK_READ:
            return
        if self.protocol.static_fallback_active:
            raise RuntimeError("静态协议回退状态下禁止控制机械臂")
        if not self._deadline_active(self._motion_armed_until_ms):
            self._disarm_unlocked(log=False)
            raise RuntimeError(
                "运动接口未解锁；先调用 dc.arm_motion(%r)" %
                MOTION_CONFIRM_TOKEN)
        if (risk == RISK_MAINTENANCE and
                not self._deadline_active(
                    self._maintenance_armed_until_ms)):
            self._maintenance_armed_until_ms = None
            raise RuntimeError(
                "维护接口未解锁；先调用 dc.arm_maintenance(%r)" %
                MAINTENANCE_CONFIRM_TOKEN)

    def _execute_robot_api(self, risk, stage, operation,
                           expected_protocol=None):
        """在同一把 USB 锁中执行一个完整多端点事务。"""
        self._acquire()
        try:
            self._require_ready()
            if (expected_protocol is not None and
                    self.protocol is not expected_protocol):
                raise RuntimeError("接口对象已因 USB 重连失效，请重新获取")
            self._require_risk_authorization(risk)
            failures_before = self.stats_data.failures
            try:
                result = operation()
                # 流式交换每秒几十次，逐条记“ACK 已确认”会拖慢日志与 SD 卡
                if risk != RISK_READ and stage not in QUIET_STAGES:
                    if stage in ("REBOOT", "CALIBRATE_HOME"):
                        self.logger.warn(
                            "ROBOT", "%s 请求已写入；设备复位路径不等待 ACK" %
                            stage)
                    else:
                        self.logger.ok(
                            "ROBOT",
                            "%s 请求已被 Dummy 接收，ACK 已确认；"
                            "不代表机械臂物理动作已经完成" % stage)
                return result
            except Exception as error:
                self._handle_error(stage, error, failures_before)
                raise
        finally:
            self._release()

    def robot_api(self):
        self._acquire()
        try:
            self._require_ready()
            return self.robot
        finally:
            self._release()

    def rgb_enable(self, enabled):
        if not isinstance(enabled, bool):
            raise ValueError("enabled 参数必须是 bool")
        self._acquire()
        try:
            self._require_ready()
            failures_before = self.stats_data.failures
            try:
                self.rgb.rgb_enable(enabled)
                if getattr(self.protocol, "profile", None) == PROFILE_RING:
                    self.rgb_enabled = self.rgb.rgb_brightness()["enabled"]
                    if self.rgb_enabled != enabled:
                        raise ValueError("主控未确认灯环开关，请检查休眠状态")
                self.rgb_enabled = enabled
                self.logger.ok("RGB", "RGB 开关=%d，ACK 已确认" %
                               (1 if enabled else 0))
            except ValueError:
                raise
            except Exception as error:
                self._handle_error("RGB", error, failures_before)
                raise
        finally:
            self._release()

    def rgb_mode(self, mode):
        if (not isinstance(mode, int) or isinstance(mode, bool) or
                mode < 0 or mode >= len(RGB_MODE_NAMES)):
            raise ValueError("mode 必须是 0～7 的整数")
        self._acquire()
        try:
            self._require_ready()
            failures_before = self.stats_data.failures
            try:
                self.rgb.rgb_mode(mode)
                if getattr(self.protocol, "profile", None) == PROFILE_RING:
                    status = self.rgb.rgb_brightness()
                    self.rgb_mode_value, self.rgb_enabled = status["mode"], status["enabled"]
                    if ((mode == 6 and self.rgb_enabled) or
                            (mode != 6 and (self.rgb_mode_value != mode or status["power"])) or
                            (mode == 7 and not self.rgb_enabled)):
                        raise ValueError("主控未确认灯环模式，请检查休眠状态")
                else:
                    self.rgb_mode_value = mode
                self.logger.ok(
                    "RGB", "灯环模式=%d（%s），ACK 已确认" %
                    (mode, RGB_MODE_NAMES[mode]))
            except ValueError:
                raise
            except Exception as error:
                self._handle_error("RGB", error, failures_before)
                raise
        finally:
            self._release()

    def rgb_brightness(self, percent=None):
        self._acquire()
        try:
            self._require_ready()
            failures_before = self.stats_data.failures
            try:
                status = self.rgb.rgb_brightness(percent)
                self.rgb_enabled = status["enabled"]
                self.rgb_mode_value = status["mode"]
                return status
            except ValueError:
                raise
            except Exception as error:
                self._handle_error("RGB", error, failures_before)
                raise
        finally:
            self._release()

    def reconnect(self):
        self._acquire()
        try:
            self.logger.info("USB", "收到手动重连请求")
            self._close()
            self._next_action_ms = self.clock()
            self._transition(RECONNECTING)
        finally:
            self._release()

    def protocol_cache_status(self):
        result = self.protocol_cache.status()
        record = result["record"]
        if record is None:
            self.logger.info(
                "PROTO", "协议缓存不可用 | 原因=%s | 路径=%s" %
                (result["reason"], result["path"]))
        else:
            self.logger.info(
                "PROTO", "协议缓存有效 | 序列号=%d | 快速启动=%d/%d" %
                (record["serial_number"], record["fast_boots"],
                 result["full_verify_interval"]))
        return result

    def invalidate_protocol_cache(self):
        self._acquire()
        try:
            removed = self.protocol_cache.invalidate()
            self._cache_use_recorded = False
            self.logger.warn(
                "PROTO", "协议缓存已清除；下次连接将执行完整校验")
            return removed
        finally:
            self._release()


_controller = None


def get_controller():
    global _controller
    if _controller is None:
        _controller = DummyController()
    return _controller


def start():
    return get_controller().start()


def run_forever():
    return get_controller().run_forever()


def help(topic=None):
    """打印 K230 侧公开接口；topic 可为 robot、joint 或 maintenance。"""
    if topic not in (None, "robot", "joint", "maintenance"):
        raise ValueError("topic 仅支持 robot、joint、maintenance")
    print("Dummy K230 全接口控制器命令（启动默认不动作）：")
    print("  import dummy_controller as dc")
    print("  dc.status()")
    print("  dc.stats()")
    print("  dc.debug(True) / dc.debug(False)")
    print("  dc.device_info()                  # 序列号、主控温度、电压")
    print("  dc.controller_temperature() / dc.controller_voltage()")
    print("  dc.joint_angles()                 # 只读 6 轴运动学角（可用于 FK/MoveJ）")
    print("  dc.motor_angles()                 # 只读电机相对零位角")
    print("  dc.rgb_enable(True) / dc.rgb_enable(False)")
    print("  dc.rgb_mode(0..7)                # 彩色/渐变/闪动/红/绿/蓝/关闭/白色常亮")
    print("  dc.rgb_brightness(0..100)        # 不带参数读取灯环状态")
    if topic is None:
        print("  dc.help('robot') / dc.help('joint') / dc.help('maintenance')")
        print("  所有运动与维护命令默认锁定；解锁后才会发送。")
        return
    if topic == "robot":
        print("  dc.arm_motion('I_UNDERSTAND_MOTION', 300)")
        print("  dc.robot_enable(True) / dc.emergency_stop()")
        print("  dc.set_joint_speed(速度) / dc.set_joint_acc(加速度百分比)")
        print("  dc.all_joint_current_limit(电流)  # J1～J6统一设置，默认1.5A")
        print("  dc.set_command_mode(1|2|3|4)")
        print("  dc.move_j(j1,j2,j3,j4,j5,j6)     # 单位：度")
        print("  dc.move_l(x,y,z,a,b,c)            # XYZ=mm，ABC=度")
        print("  dc.homing() / dc.resting()")
        print("  dc.hand_angle(角度) / dc.hand_enable(True|False)")
        print("  dc.hand_current_limit(电流)")
        print("  dc.disarm()                        # 立即重新锁定")
        return
    if topic == "joint":
        print("  dc.joint_angle(关节号, True)       # 0=全部，1～6=单轴")
        print("  dc.joint_temperature(关节号) / dc.joint_update_angle(关节号)")
        print("  dc.joint_enable(关节号, True|False)")
        print("  dc.joint_position_with_time(关节号, 位置, 速度限制)")
        print("  dc.joint_position(关节号, 位置) / dc.joint_velocity(关节号, 速度)")
        print("  dc.joint_velocity_limit(关节号, 速度限制)")
        print("  dc.joint_current(关节号, 电流) / dc.joint_current_limit(关节号, 电流)")
        print("  dc.joint_acceleration(关节号, 加速度)")
        return
    print("  dc.arm_motion('I_UNDERSTAND_MOTION', 300)")
    print("  dc.arm_maintenance('I_ACCEPT_MAINTENANCE', 120)")
    print("  dc.joint_temperature_monitor(关节号, True|False)")
    print("  dc.joint_node_id(关节号, ID)")
    print("  dc.joint_enable_on_boot(关节号, True|False)")
    print("  dc.joint_stall_protect(关节号, True|False)")
    print("  dc.joint_dce_kp/kv/ki/kd(关节号, 整数)")
    print("  dc.joint_apply_home_offset(关节号) / dc.joint_calibrate(关节号)")
    print("  dc.joint_erase_configs(关节号) / dc.joint_reboot(关节号)")
    print("  dc.tuning_freq_amp(频率, 幅度) / dc.tuning_flag(位掩码)")
    print("  dc.calibrate_home_offset() / dc.reboot_dummy()")


def status():
    return get_controller().status()


def debug(enabled):
    return get_controller().set_debug(enabled)


def rgb_enable(enabled):
    return get_controller().rgb_enable(enabled)


def rgb_mode(mode):
    return get_controller().rgb_mode(mode)


def rgb_brightness(percent=None):
    return get_controller().rgb_brightness(percent)


def stats():
    return get_controller().stats()


def reconnect():
    return get_controller().reconnect()


def protocol_cache_status():
    return get_controller().protocol_cache_status()


def invalidate_protocol_cache():
    return get_controller().invalidate_protocol_cache()


def authorization_status():
    return get_controller().authorization_status(log=True)


def arm_motion(token, timeout_s=DEFAULT_MOTION_ARM_SECONDS):
    return get_controller().arm_motion(token, timeout_s)


def arm_maintenance(token, timeout_s=DEFAULT_MAINTENANCE_ARM_SECONDS):
    return get_controller().arm_maintenance(token, timeout_s)


def disarm():
    return get_controller().disarm()


def robot():
    """返回完整机器人接口；其方法仍会经过控制器安全门。"""
    return get_controller().robot_api()


def device_info():
    return robot().device_info()


def serial_number():
    return robot().serial_number()


def controller_temperature():
    return robot().controller_temperature()


def controller_voltage():
    return robot().controller_voltage()


def joint_angles(refresh=True, wait_ms=60):
    return robot().joint_angles(refresh, wait_ms)


def motor_angles(refresh=True, wait_ms=60):
    return robot().motor_angles(refresh, wait_ms)


def joint(index):
    return robot().joint(index)


def hand():
    return robot().hand


def tuning():
    return robot().tuning


def joint_angle(index, refresh=False, wait_ms=30):
    return joint(index).angle(refresh, wait_ms)


def joint_temperature(index):
    return joint(index).get_temperature()


def joint_update_angle(index):
    return joint(index).update_angle()


def joint_enable(index, enabled):
    return joint(index).set_enable(enabled)


def joint_temperature_monitor(index, enabled):
    return joint(index).set_enable_temperature(enabled)


def joint_position_with_time(index, position, time_value):
    return joint(index).set_position_with_time(position, time_value)


def joint_position(index, position):
    return joint(index).set_position(position)


def joint_velocity(index, velocity):
    return joint(index).set_velocity(velocity)


def joint_velocity_limit(index, velocity):
    return joint(index).set_velocity_limit(velocity)


def joint_current(index, current):
    return joint(index).set_current(current)


def joint_current_limit(index, current):
    result = joint(index).set_current_limit(current)
    get_controller().note_joint_current_limit(index, current)
    return result


def all_joint_current_limit(current=DEFAULT_JOINT_CURRENT_LIMIT_A):
    """通过固件 joint_all 端点统一设置 J1～J6 电流上限。"""
    return joint_current_limit(0, current)


def joint_node_id(index, node_id):
    return joint(index).set_node_id(node_id)


def joint_acceleration(index, acceleration):
    return joint(index).set_acceleration(acceleration)


def joint_enable_on_boot(index, enabled):
    return joint(index).set_enable_on_boot(enabled)


def joint_stall_protect(index, enabled):
    return joint(index).set_enable_stall_protect(enabled)


def joint_dce_kp(index, value):
    return joint(index).set_dce_kp(value)


def joint_dce_kv(index, value):
    return joint(index).set_dce_kv(value)


def joint_dce_ki(index, value):
    return joint(index).set_dce_ki(value)


def joint_dce_kd(index, value):
    return joint(index).set_dce_kd(value)


def joint_apply_home_offset(index):
    return joint(index).apply_home_offset()


def joint_calibrate(index):
    return joint(index).do_calibration()


def joint_erase_configs(index):
    return joint(index).erase_configs()


def joint_reboot(index):
    return joint(index).reboot()


def hand_angle(angle):
    return hand().set_angle(angle)


def hand_enable(enabled):
    return hand().set_enable(enabled)


def hand_current_limit(current):
    return hand().set_current_limit(current)


def tuning_freq_amp(frequency, amplitude):
    return tuning().set_tuning_freq_amp(frequency, amplitude)


def tuning_flag(flag):
    return tuning().set_tuning_flag(flag)


def robot_enable(enabled):
    result = robot().set_enable(enabled)
    if enabled is False:
        get_controller().disarm()
    return result


def emergency_stop():
    """发送全关节失能；此安全操作不要求事先解锁。"""
    return robot_enable(False)


def move_j(j1, j2, j3, j4, j5, j6):
    return robot().move_j(j1, j2, j3, j4, j5, j6)


def move_l(x, y, z, a, b, c):
    return robot().move_l(x, y, z, a, b, c)


def homing():
    return robot().homing()


def resting():
    return robot().resting()


def set_joint_speed(speed):
    return robot().set_joint_speed(speed)


def set_joint_acc(acceleration):
    return robot().set_joint_acc(acceleration)


def set_command_mode(mode):
    return robot().set_command_mode(mode)


def reboot_dummy():
    return robot().reboot()


def calibrate_home_offset():
    result = robot().calibrate_home_offset()
    controller = get_controller()
    controller._next_probe_ms = _ticks_add(controller.clock(), 120000)
    return result
