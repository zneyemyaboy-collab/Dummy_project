#!/usr/bin/env python3

from pathlib import Path
import sys
import types


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))

from dummy_fibre import (  # noqa: E402
    DummyRGB,
    FibreProtocol,
    ProtocolError,
    SafetyError,
    TimeoutError,
    DisconnectedError,
    USBSerialTransport,
    EP_JSON,
    EP_RGB_ENABLE_ARGUMENT,
    EP_RGB_ENABLE_TRIGGER,
    EP_RGB_MODE_ARGUMENT,
    EP_RGB_MODE_TRIGGER,
    DESCRIPTOR_READ_CHUNK_SIZE,
    MAX_RESPONSE_PAYLOAD,
    crc16,
)
from dummy_interface import (  # noqa: E402
    ENDPOINT_COUNT,
    REFERENCE_FINGERPRINT_SHA256,
    REFERENCE_JSON_CRC,
    REFERENCE_JSON_LENGTH,
    pack_value,
    unpack_value,
)
from descriptor_fixture import build_descriptor  # noqa: E402


DESCRIPTOR = build_descriptor()


def read_u16(data):
    return data[0] | (data[1] << 8)


def read_u32(data):
    return (data[0] | (data[1] << 8) | (data[2] << 16) |
            (data[3] << 24))


class MockTransport:
    def __init__(self):
        self.sent = []
        self.pending = b""
        self.bad_ack = False
        self.descriptor = DESCRIPTOR
        self.serial_number = 0x123456789ABCDEF0
        self.response_limit = None
        self.read_capacities = []

    def write(self, data):
        self.sent.append(bytes(data))
        sequence = read_u16(data)
        endpoint = read_u16(data[2:4]) & 0x7FFF
        if self.bad_ack:
            sequence += 1
        payload = b""
        if endpoint == EP_JSON:
            offset = read_u32(data[6:10])
            requested = read_u16(data[4:6])
            if self.response_limit is not None:
                requested = min(requested, self.response_limit)
            payload = self.descriptor[offset:offset + requested]
        elif endpoint == 1:
            payload = self.serial_number.to_bytes(8, "little")
        self.pending = bytes((
            (sequence | 0x8000) & 0xFF,
            ((sequence | 0x8000) >> 8) & 0xFF,
        )) + payload
        return len(data)

    def read(self, capacity):
        self.read_capacities.append(capacity)
        assert len(self.pending) <= capacity
        return self.pending


class LongCommandTransport:
    """模拟底层每 200ms 返回一次空读，最后才收到动作 ACK。"""

    def __init__(self):
        self.sequence = None
        self.read_count = 0

    def write(self, data):
        self.sequence = read_u16(data)
        return len(data)

    def read(self, capacity):
        del capacity
        self.read_count += 1
        if self.read_count <= 3:
            raise TimeoutError("底层 200ms 空读")
        if self.read_count == 4:
            stale = ((self.sequence - 1) | 0x8000) & 0xFFFF
            return bytes((stale & 0xFF, stale >> 8))
        ack = (self.sequence | 0x8000) & 0xFFFF
        return bytes((ack & 0xFF, ack >> 8))


class MockSerial:
    read_error = None

    def __init__(self, path, timeout_ms):
        assert path == "/dev/dummyusb0"
        assert timeout_ms == 100

    def open(self):
        return True

    def read(self, capacity):
        del capacity
        raise OSError(self.read_error)

    def close(self):
        pass


class CaptureLogger:
    def __init__(self):
        self.lines = []

    def log(self, module, level, message):
        self.lines.append((module, level, message))


def test_serialization():
    protocol = FibreProtocol()
    protocol.enable_static_fallback()
    _, packet = protocol.build_request(EP_RGB_ENABLE_ARGUMENT, b"\x01")
    assert packet == bytes((
        0x81, 0x00, 0x32, 0x81, 0x00, 0x00, 0x01, 0xE9, 0xD9,
    ))
    protocol.sequence_counter = 0
    _, packet = protocol.build_request(
        EP_RGB_MODE_ARGUMENT, bytes((0x78, 0x56, 0x34, 0x12)))
    assert packet == bytes((
        0x81, 0x00, 0x34, 0x81, 0x00, 0x00,
        0x78, 0x56, 0x34, 0x12, 0xE9, 0xD9,
    ))


def test_safety():
    protocol = FibreProtocol()
    protocol.enable_static_fallback()
    try:
        protocol.build_request(ENDPOINT_COUNT)
    except SafetyError:
        pass
    else:
        raise AssertionError("unsafe endpoint accepted")


def test_descriptor_and_rgb():
    transport = MockTransport()
    protocol = FibreProtocol(transport)
    assert protocol.read_and_verify_descriptor() == DESCRIPTOR
    assert protocol.descriptor_verified
    assert len(DESCRIPTOR) == REFERENCE_JSON_LENGTH
    assert crc16(1, DESCRIPTOR) == REFERENCE_JSON_CRC
    assert transport.sent
    descriptor_requests = [read_u16(packet[4:6])
                           for packet in transport.sent]
    assert all(1 <= length <= DESCRIPTOR_READ_CHUNK_SIZE
               for length in descriptor_requests)
    assert descriptor_requests[-2:] == [1, 1]
    assert transport.read_capacities == [length + 2
                                         for length in descriptor_requests]
    before = len(transport.sent)
    robot = DummyRGB(protocol)
    robot.rgb_enable(True)
    assert len(transport.sent) == before + 2
    assert read_u16(transport.sent[before][2:4]) & 0x7FFF == 306
    assert transport.sent[before][6] == 1
    assert read_u16(transport.sent[before + 1][2:4]) & 0x7FFF == 305
    before = len(transport.sent)
    robot.rgb_mode(5)
    assert len(transport.sent) == before + 2
    assert read_u16(transport.sent[before][2:4]) & 0x7FFF == 308
    assert read_u32(transport.sent[before][6:10]) == 5
    assert read_u16(transport.sent[before + 1][2:4]) & 0x7FFF == 307
    try:
        robot.rgb_mode(6)
    except ValueError:
        pass
    else:
        raise AssertionError("invalid RGB mode accepted")


def test_fast_descriptor_fingerprint_and_device_identity():
    transport = MockTransport()
    protocol = FibreProtocol(transport)
    fingerprint = protocol.fast_verify_descriptor(
        REFERENCE_FINGERPRINT_SHA256, 2)
    assert fingerprint == REFERENCE_FINGERPRINT_SHA256
    assert protocol.descriptor_verified
    assert protocol.cached_verification_active
    assert not protocol.static_fallback_active
    assert protocol.read_reference_serial_number() == transport.serial_number
    # 16 个片段 + 1 次末尾检查 + 1 次序列号，远少于完整扫描。
    assert len(transport.sent) == 18


def test_legacy_cache_migrates_across_real_30_byte_transport():
    transport = MockTransport()
    transport.response_limit = 30
    protocol = FibreProtocol(transport)
    legacy = (
        "0a15049edaa28870477e1657f1f63b7b"
        "31ce889d898498ba412f69393d65f3af")
    assert protocol.fast_verify_descriptor(legacy, 1) == legacy
    assert protocol.descriptor_fingerprint == REFERENCE_FINGERPRINT_SHA256
    assert protocol.read_reference_serial_number() == transport.serial_number
    # 16 个旧 62 字节片段各拆为 30+30+2，再加末尾和序列号。
    assert len(transport.sent) == 50


def test_fast_descriptor_mismatch_fails_closed():
    transport = MockTransport()
    changed = bytearray(DESCRIPTOR)
    changed[1498] ^= 1
    transport.descriptor = bytes(changed)
    protocol = FibreProtocol(transport)
    try:
        protocol.fast_verify_descriptor(REFERENCE_FINGERPRINT_SHA256, 2)
    except ProtocolError:
        pass
    else:
        raise AssertionError("changed descriptor fingerprint was accepted")
    assert not protocol.descriptor_verified
    assert not protocol.cached_verification_active
    assert protocol.interface_json_crc == 0


def test_scalar_types_and_no_ack():
    assert unpack_value("bool", pack_value("bool", True)) is True
    assert unpack_value("uint8", pack_value("uint8", 255)) == 255
    assert unpack_value("int32", pack_value("int32", -1234)) == -1234
    assert unpack_value("uint32", pack_value("uint32", 0xFEDCBA98)) == 0xFEDCBA98
    assert unpack_value("uint64", pack_value("uint64", 0x123456789ABCDEF0)) == 0x123456789ABCDEF0
    assert abs(unpack_value("float", pack_value("float", 1.25)) - 1.25) < 1e-6

    transport = MockTransport()
    protocol = FibreProtocol(transport)
    protocol.enable_static_fallback()
    before_ack = protocol.stats.last_ack_sequence
    protocol.call(302, expect_ack=False)
    assert read_u16(transport.sent[-1][2:4]) == 302
    assert protocol.stats.successes == 1
    assert protocol.stats.last_ack_sequence == before_ack


def test_call_reads_only_expected_response_size():
    transport = MockTransport()
    protocol = FibreProtocol(transport)
    protocol.call(EP_JSON, b"\x00\x00\x00\x00", 1)
    protocol.call(EP_JSON, b"\x00\x00\x00\x00", MAX_RESPONSE_PAYLOAD)
    assert transport.read_capacities == [3, 64]


def test_long_command_waits_for_same_ack():
    transport = LongCommandTransport()
    protocol = FibreProtocol(transport)
    protocol.enable_static_fallback()
    response = protocol.call(7, timeout_ms=5000)
    assert response == b""
    assert transport.read_count == 5
    assert protocol.stats.requests == 1
    assert protocol.stats.successes == 1
    assert protocol.stats.failures == 0


def test_bad_ack():
    transport = MockTransport()
    transport.bad_ack = True
    protocol = FibreProtocol(transport)
    try:
        protocol.call(
            EP_JSON, b"\x00\x00\x00\x00", MAX_RESPONSE_PAYLOAD)
    except ProtocolError:
        assert protocol.stats.requests == 1
        assert protocol.stats.failures == 1
        assert protocol.stats.consecutive_failures == 1
    else:
        raise AssertionError("bad ACK accepted")


def test_debug_hex_gate():
    logger = CaptureLogger()
    protocol = FibreProtocol(MockTransport(), logger=logger)
    protocol.call(EP_JSON, b"\x00\x00\x00\x00", 1)
    assert not [line for line in logger.lines if line[1] == "DEBUG"]

    protocol.set_debug(True)
    protocol.call(EP_JSON, b"\x00\x00\x00\x00", 1)
    debug_messages = [line[2] for line in logger.lines if line[1] == "DEBUG"]
    assert any(message.startswith("TX HEX:") for message in debug_messages)
    assert any(message.startswith("RX HEX:") for message in debug_messages)
    assert any(message.startswith("ACK sequence=") for message in debug_messages)


def test_serial_error_mapping():
    original_usb = sys.modules.get("usb")
    sys.modules["usb"] = types.SimpleNamespace(Serial=MockSerial)
    try:
        transport = USBSerialTransport()
        MockSerial.read_error = 11
        try:
            transport.read(64)
        except TimeoutError:
            pass
        else:
            raise AssertionError("EAGAIN was not mapped to timeout")
        MockSerial.read_error = 5
        try:
            transport.read(64)
        except DisconnectedError:
            pass
        else:
            raise AssertionError("EIO was not mapped to disconnect")
        transport.close()
    finally:
        if original_usb is None:
            del sys.modules["usb"]
        else:
            sys.modules["usb"] = original_usb


def test_boot_is_monitor_only():
    boot_source = (ROOT / "canmv" / "boot.py").read_text(encoding="utf-8")
    main_source = (ROOT / "canmv" / "main.py").read_text(encoding="utf-8")
    for source in (boot_source, main_source):
        assert "dummy_controller.start()" in source
        assert "rgb_test" not in source
        assert ".rgb_enable(" not in source
        assert ".rgb_mode(" not in source

    controller_source = (ROOT / "canmv" / "dummy_controller.py").read_text(
        encoding="utf-8")
    step_start = controller_source.index("    def _step_unlocked(self):")
    step_end = controller_source.index("    def _worker(self):", step_start)
    automatic_source = controller_source[step_start:step_end]
    assert ".rgb_enable(" not in automatic_source
    assert ".rgb_mode(" not in automatic_source


def test_rt_smart_fops_installed_after_registration():
    source = (ROOT / "rt-smart" / "usbh_dummy_fibre.c").read_text(
        encoding="utf-8")
    function_start = source.index("static int dummy_device_register(")
    function_end = source.index(
        "static void dummy_device_unregister(", function_start)
    function_source = source[function_start:function_end]

    register_call = function_source.index("rt_device_register(")
    fops_install = function_source.index(
        "wrapper->device.fops = &g_dummy_file_ops;")
    assert register_call < fops_install, (
        "rt_device_register() clears device.fops; installing fops before it "
        "causes a NULL device.ops dereference in rt_device_open()"
    )


def main():
    assert crc16(1, b"123456789") == 0xB0BC
    test_serialization()
    test_safety()
    test_descriptor_and_rgb()
    test_fast_descriptor_fingerprint_and_device_identity()
    test_legacy_cache_migrates_across_real_30_byte_transport()
    test_fast_descriptor_mismatch_fails_closed()
    test_scalar_types_and_no_ack()
    test_call_reads_only_expected_response_size()
    test_long_command_waits_for_same_ack()
    test_bad_ack()
    test_debug_hex_gate()
    test_serial_error_mapping()
    test_boot_is_monitor_only()
    test_rt_smart_fops_installed_after_registration()
    print("PASS: CanMV Fibre/RGB offline tests")


if __name__ == "__main__":
    main()
