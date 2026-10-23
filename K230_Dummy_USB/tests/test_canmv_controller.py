#!/usr/bin/env python3

from pathlib import Path
import struct
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))

from dummy_controller import (  # noqa: E402
    DISCONNECTED,
    ENUMERATING,
    FAULT,
    OPENING,
    READY,
    RECONNECTING,
    VERIFYING,
    WAIT_USB,
    DummyController,
)
from dummy_fibre import (  # noqa: E402
    EP_JSON,
    EP_RGB_ENABLE_ARGUMENT,
    EP_RGB_ENABLE_TRIGGER,
    EP_RGB_MODE_ARGUMENT,
    EP_RGB_MODE_TRIGGER,
    DisconnectedError,
    TimeoutError as FibreTimeoutError,
)
from status_logger import StatusLogger  # noqa: E402


class FakeClock:
    def __init__(self):
        self.value = 0

    def __call__(self):
        return self.value

    def advance(self, milliseconds):
        self.value += milliseconds


class FakeTransport:
    def __init__(self):
        self.closed = False

    def close(self):
        self.closed = True


class FakeProtocol:
    def __init__(self, transport, logger, stats_data):
        self.transport = transport
        self.logger = logger
        self.stats = stats_data
        self.debug_enabled = False
        self.interface_json_crc = 0xD9E9
        self.descriptor_verified = False
        self.static_fallback_active = False
        self.cached_verification_active = False
        self.descriptor_fingerprint = "a" * 64
        self.calls = []
        self.probe_error = None
        self.full_verifications = 0
        self.fast_verifications = 0
        self.fast_error = None
        self.serial_number = 123456789
        self.profile = None
        self.endpoint_count = 336

    def set_debug(self, enabled):
        self.debug_enabled = bool(enabled)

    def read_and_verify_descriptor(self, keep_descriptor=True):
        assert keep_descriptor is False
        self.full_verifications += 1
        self.descriptor_verified = True
        self.cached_verification_active = False
        self.profile = "baseline"
        self.stats.requests += 1
        self.stats.record_success(0x0081)

    def fast_verify_descriptor(self, expected_fingerprint,
                               fingerprint_version, profile="baseline"):
        assert expected_fingerprint == "a" * 64
        assert fingerprint_version == 2
        assert profile == "baseline"
        self.fast_verifications += 1
        if self.fast_error is not None:
            raise self.fast_error
        self.descriptor_verified = True
        self.cached_verification_active = True
        self.profile = profile
        return "fingerprint"

    def reset_verification(self):
        self.descriptor_verified = False
        self.cached_verification_active = False
        self.profile = None

    def read_reference_serial_number(self):
        assert self.descriptor_verified
        return self.serial_number

    def call(self, endpoint, payload=b"", expected_length=0,
             timeout_ms=None, expect_ack=True):
        self.calls.append((endpoint, bytes(payload), expected_length,
                           timeout_ms, expect_ack))
        self.stats.requests += 1
        self.stats.record_success(0x0080 + self.stats.requests)
        return b""

    def probe(self):
        if self.probe_error is not None:
            self.stats.requests += 1
            self.stats.record_failure(self.probe_error)
            raise self.probe_error
        self.calls.append((EP_JSON, b"", 1))
        self.stats.requests += 1
        self.stats.record_success(0x0080 + self.stats.requests)
        return True


class FakeCache:
    def __init__(self):
        self.record = None
        self.last_reason = "缓存不存在"
        self.full_verify_interval = 20
        self.invalidate_count = 0

    def load(self):
        if (self.record is not None and
                self.record["fast_boots"] < self.full_verify_interval):
            self.last_reason = "可信缓存可用"
            return dict(self.record)
        return None

    def save(self, serial_number, fingerprint, fast_boots=0,
             profile="baseline"):
        assert fingerprint == "a" * 64
        assert profile == "baseline"
        self.record = {
            "profile": profile,
            "serial_number": serial_number,
            "fingerprint_version": 2,
            "fingerprint": fingerprint,
            "fast_boots": fast_boots,
        }
        return self.record

    def invalidate(self):
        self.invalidate_count += 1
        existed = self.record is not None
        self.record = None
        self.last_reason = "缓存已清除"
        return existed

    def status(self):
        return {
            "path": "fake-cache.json",
            "record": self.record,
            "reason": self.last_reason,
            "full_verify_interval": self.full_verify_interval,
        }


def make_controller(present, clock, output, protocols, cache=None):
    logger = StatusLogger(clock=clock, output=output.append)

    def make_protocol(transport, protocol_logger, stats_data):
        protocol = FakeProtocol(transport, protocol_logger, stats_data)
        protocols.append(protocol)
        return protocol

    return DummyController(
        logger=logger,
        clock=clock,
        path_exists=lambda path: present["value"],
        transport_factory=FakeTransport,
        protocol_factory=make_protocol,
        protocol_cache=cache or FakeCache(),
        heartbeat_interval_ms=3000,
        probe_interval_ms=5000,
        reconnect_interval_ms=2000,
        failure_threshold=3,
    )


def drive_ready(controller, present):
    controller.step()
    assert controller.state == WAIT_USB
    present["value"] = True
    controller.step()
    assert controller.state == ENUMERATING
    controller.step()
    assert controller.state == OPENING
    controller.step()
    assert controller.state == VERIFYING
    controller.step()
    assert controller.state == READY


def test_logger_format_and_debug_gate():
    clock = FakeClock()
    output = []
    logger = StatusLogger(clock=clock, output=output.append)
    logger.info("BOOT", "starting")
    assert output == ["[00:00:00.000][BOOT][INFO] starting"]
    clock.advance(1234)
    logger.debug("USB", "hidden")
    assert len(output) == 1
    logger.set_debug(True)
    logger.debug("USB", "visible")
    assert output[-1] == "[00:00:01.234][USB][DEBUG] visible"


def test_state_machine_explicit_rgb_and_reconnect():
    present = {"value": False}
    clock = FakeClock()
    output = []
    protocols = []
    controller = make_controller(present, clock, output, protocols)
    drive_ready(controller, present)

    protocol = protocols[-1]
    assert [call[0] for call in protocol.calls] == [
        30, 29, 71, 70, 112, 111, 153, 152, 194, 193, 235, 234]
    for argument_call in protocol.calls[::2]:
        assert struct.unpack("<f", argument_call[1])[0] == 1.5
    assert controller.joint_current_limits_a == (1.5,) * 6
    assert any("J1～J6 默认电流上限均已设置为 1.500A" in line
               for line in output)
    assert controller.rgb_enabled is None
    assert controller.rgb_mode_value is None

    controller.rgb_enable(True)
    assert [call[0] for call in protocol.calls[-2:]] == [
        EP_RGB_ENABLE_ARGUMENT, EP_RGB_ENABLE_TRIGGER]
    controller.rgb_mode(5)
    assert [call[0] for call in protocol.calls[-2:]] == [
        EP_RGB_MODE_ARGUMENT, EP_RGB_MODE_TRIGGER]
    assert controller.rgb_mode_value == 5

    before = len(protocol.calls)
    try:
        controller.rgb_mode(6)
    except ValueError:
        pass
    else:
        raise AssertionError("invalid RGB mode accepted")
    assert len(protocol.calls) == before

    present["value"] = False
    controller.step()
    assert controller.state == DISCONNECTED
    assert controller.transport is None
    clock.advance(2000)
    controller.step()
    assert controller.state == RECONNECTING
    controller.step()
    assert controller.state == WAIT_USB

    # 状态码是稳定的机器接口；中文标签随日志本地化保留在同一行。
    assert any(
        "[STATE][INFO]" in line and
        ("VERIFYING -> READY" in line or "校验协议 -> 就绪" in line)
        for line in output)
    assert any(
        "[STATUS][OK]" in line and
        ("Dummy在线" in line or "dummy=online" in line)
        for line in output)


def test_timeout_threshold_enters_fault_and_recovers():
    present = {"value": False}
    clock = FakeClock()
    output = []
    protocols = []
    controller = make_controller(present, clock, output, protocols)
    drive_ready(controller, present)
    protocol = protocols[-1]
    protocol.calls.clear()
    protocol.probe_error = FibreTimeoutError("response timeout")

    for expected_failures in (1, 2):
        clock.advance(5000)
        controller.step()
        assert controller.state == READY
        assert controller.stats_data.consecutive_failures == expected_failures

    clock.advance(5000)
    controller.step()
    assert controller.state == FAULT
    assert controller.stats_data.consecutive_failures == 3

    protocol.probe_error = None
    clock.advance(2000)
    controller.step()
    assert controller.state == RECONNECTING
    controller.step()
    assert controller.state == ENUMERATING


def test_motion_and_maintenance_authorization():
    present = {"value": False}
    clock = FakeClock()
    output = []
    protocols = []
    controller = make_controller(present, clock, output, protocols)
    drive_ready(controller, present)
    protocol = protocols[-1]
    protocol.calls.clear()

    try:
        controller.robot.set_joint_speed(20)
    except RuntimeError:
        pass
    else:
        raise AssertionError("motion API was unlocked at boot")
    assert protocol.calls == []

    controller.arm_motion("I_UNDERSTAND_MOTION", 30)
    controller.robot.set_joint_speed(20)
    assert [call[0] for call in protocol.calls[-2:]] == [326, 325]

    try:
        controller.robot.joint(1).set_current_limit(1.0)
    except RuntimeError:
        pass
    else:
        raise AssertionError("maintenance API bypassed second safety gate")

    controller.arm_maintenance("I_ACCEPT_MAINTENANCE", 30)
    controller.robot.joint(1).set_current_limit(1.0)
    assert [call[0] for call in protocol.calls[-2:]] == [30, 29]

    present["value"] = False
    controller.step()
    authorization = controller.authorization_status(log=False)
    assert authorization == {
        "motion_armed": False,
        "maintenance_armed": False,
    }


def test_default_current_limits_are_reapplied_after_reconnect():
    present = {"value": False}
    clock = FakeClock()
    output = []
    protocols = []
    controller = make_controller(present, clock, output, protocols)
    drive_ready(controller, present)

    present["value"] = False
    controller.step()
    clock.advance(2000)
    controller.step()
    present["value"] = True
    controller.step()
    controller.step()
    controller.step()
    controller.step()
    assert controller.state == READY
    assert len(protocols) == 2
    assert [call[0] for call in protocols[-1].calls] == [
        30, 29, 71, 70, 112, 111, 153, 152, 194, 193, 235, 234]
    assert controller.joint_current_limits_a == (1.5,) * 6


def test_first_boot_full_then_fast_cached_verification():
    present = {"value": False}
    cache = FakeCache()

    first_clock = FakeClock()
    first_output = []
    first_protocols = []
    first = make_controller(
        present, first_clock, first_output, first_protocols, cache=cache)
    drive_ready(first, present)
    assert first_protocols[-1].full_verifications == 1
    assert first_protocols[-1].fast_verifications == 0
    assert first.protocol_verification == "完整校验"
    assert cache.record["fast_boots"] == 0

    second_clock = FakeClock()
    second_output = []
    second_protocols = []
    second = make_controller(
        present, second_clock, second_output, second_protocols, cache=cache)
    # present 已经为 True，按状态机推进到 READY。
    drive_ready(second, present)
    assert second_protocols[-1].full_verifications == 0
    assert second_protocols[-1].fast_verifications == 1
    assert second.protocol_verification == "快速缓存校验"
    assert cache.record["fast_boots"] == 1
    assert any("快速校验通过" in line for line in second_output)


def test_cached_device_identity_mismatch_falls_back_to_full():
    present = {"value": False}
    cache = FakeCache()
    cache.record = {
        "profile": "baseline",
        "serial_number": 999,
        "fingerprint_version": 2,
        "fingerprint": "a" * 64,
        "fast_boots": 3,
    }
    clock = FakeClock()
    output = []
    protocols = []
    controller = make_controller(
        present, clock, output, protocols, cache=cache)
    drive_ready(controller, present)
    protocol = protocols[-1]
    assert protocol.fast_verifications == 1
    assert protocol.full_verifications == 1
    assert controller.protocol_verification == "完整校验"
    assert cache.record["serial_number"] == protocol.serial_number
    assert any("设备序列号变化" in line for line in output)


def test_transient_fast_verify_failure_preserves_cache():
    for transient_error, expected_state in (
            (DisconnectedError("USB disconnected"), DISCONNECTED),
            (FibreTimeoutError("response timeout"), FAULT)):
        present = {"value": False}
        cache = FakeCache()
        cache.record = {
            "profile": "baseline",
            "serial_number": 123456789,
            "fingerprint_version": 2,
            "fingerprint": "a" * 64,
            "fast_boots": 3,
        }
        clock = FakeClock()
        output = []
        protocols = []
        controller = make_controller(
            present, clock, output, protocols, cache=cache)

        controller.step()
        present["value"] = True
        controller.step()
        controller.step()
        controller.step()
        assert controller.state == VERIFYING
        protocols[-1].fast_error = transient_error
        controller.step()

        assert controller.state == expected_state
        assert cache.record is not None
        assert cache.invalidate_count == 0
        assert protocols[-1].full_verifications == 0
        assert any("保留缓存并等待重连" in line for line in output)


def main():
    test_logger_format_and_debug_gate()
    test_state_machine_explicit_rgb_and_reconnect()
    test_timeout_threshold_enters_fault_and_recovers()
    test_motion_and_maintenance_authorization()
    test_default_current_limits_are_reapplied_after_reconnect()
    test_first_boot_full_then_fast_cached_verification()
    test_cached_device_identity_mismatch_falls_back_to_full()
    test_transient_fast_verify_failure_preserves_cache()
    print("PASS: CanMV controller state/log/reconnect tests")


if __name__ == "__main__":
    main()
