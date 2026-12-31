"""Dummy V2 REF Fibre client for CanMV K230 and /dev/dummyusb0."""

try:
    import ujson as json
except ImportError:
    import json

try:
    import errno
except ImportError:
    errno = None

try:
    import hashlib
except ImportError:
    import uhashlib as hashlib

from dummy_interface import (
    ALL_ENDPOINTS,
    DESCRIPTOR_PROFILES,
    EP_JSON,
    EP_RGB_BRIGHTNESS,
    PROFILE_RING,
    EP_SERIAL_NUMBER,
    LEGACY_FINGERPRINT_CHUNK_SIZE_V1,
    LEGACY_FINGERPRINT_OFFSETS_V1,
    PROFILE_BASELINE,
    REFERENCE_FINGERPRINT_CHUNK_SIZE,
    REFERENCE_FINGERPRINT_VERSION,
    REFERENCE_JSON_CRC,
    TYPE_SIZES,
    descriptor_profile,
    unpack_value,
    verify_descriptor_tree,
)

try:
    from status_logger import ticks_diff, ticks_ms
except ImportError:
    import time

    def ticks_ms():
        if hasattr(time, "ticks_ms"):
            return time.ticks_ms()
        if hasattr(time, "monotonic"):
            return int(time.monotonic() * 1000)
        return int(time.time() * 1000)

    def ticks_diff(newer, older):
        if hasattr(time, "ticks_diff"):
            return time.ticks_diff(newer, older)
        return newer - older


VID = 0x1209
PID = 0x0D32
DEVICE_PATH = "/dev/dummyusb0"

EP_RGB_ENABLE_TRIGGER = 305
EP_RGB_ENABLE_ARGUMENT = 306
EP_RGB_MODE_TRIGGER = 307
EP_RGB_MODE_ARGUMENT = 308
RGB_MODE_NAMES = (
    "彩色流动", "白色渐变", "白色闪动", "红色", "绿色", "蓝色", "关闭", "白色常亮")
ALLOWED_ENDPOINTS = ALL_ENDPOINTS

# Verified against the real Dummy V2 REF descriptor on 2026-09-26.
PROTOCOL_VERSION = 1
ACK_FLAG = 0x8000
SEQUENCE_MARKER = 0x0080
MAX_PACKET = 64
MAX_RESPONSE_PAYLOAD = MAX_PACKET - 2
# Dummy V2 endpoint 0 在真机上单次最多返回 30 字节描述数据。
# 按 30 字节请求可让 usb.Serial.read() 精确读取 2 字节 ACK + 30 字节数据，
# 避免它为凑满 64 字节而在每个事务后额外等待一次底层超时。
DESCRIPTOR_READ_CHUNK_SIZE = 30
MAX_JSON = 65536


class DummyError(Exception):
    pass


class SafetyError(DummyError):
    pass


class ProtocolError(DummyError):
    pass


class TimeoutError(DummyError):
    pass


class DisconnectedError(DummyError):
    pass


def _u16(value):
    return bytes((value & 0xFF, (value >> 8) & 0xFF))


def _u32(value):
    return bytes((
        value & 0xFF,
        (value >> 8) & 0xFF,
        (value >> 16) & 0xFF,
        (value >> 24) & 0xFF,
    ))


def _read_u16(data):
    return data[0] | (data[1] << 8)


def crc16(initial, data):
    remainder = initial
    for value in data:
        remainder ^= value << 8
        for _ in range(8):
            if remainder & 0x8000:
                remainder = ((remainder << 1) ^ 0x3D65) & 0xFFFF
            else:
                remainder = (remainder << 1) & 0xFFFF
    return remainder


def hex_dump(prefix, data):
    print(prefix, " ".join("%02X" % value for value in data))


def _hex_text(prefix, data):
    return prefix + " " + " ".join("%02X" % value for value in data)


def _finish_sha256(digest):
    return "".join("%02x" % value for value in digest.digest())


def descriptor_fingerprint(descriptor, profile=PROFILE_BASELINE):
    """计算与快速启动一致的分布式片段指纹。"""
    digest = hashlib.sha256()
    for offset in descriptor_profile(profile)["fingerprint_offsets"]:
        chunk = descriptor[
            offset:offset + REFERENCE_FINGERPRINT_CHUNK_SIZE]
        if len(chunk) != REFERENCE_FINGERPRINT_CHUNK_SIZE:
            raise ProtocolError("协议描述不足以生成快速指纹")
        digest.update(_u32(offset))
        digest.update(chunk)
    return _finish_sha256(digest)


def _log(logger, module, level, message):
    if logger is not None:
        logger.log(module, level, message)
    else:
        print("[%s] %s" % (module, message))


class ProtocolStats:
    """Counters retained across USB reconnects by DummyController."""

    def __init__(self):
        self.requests = 0
        self.successes = 0
        self.failures = 0
        self.consecutive_failures = 0
        self.last_ack_ms = None
        self.last_ack_sequence = None
        self.last_error_ms = None
        self.last_error_type = None
        self.last_error_message = None

    def record_success(self, sequence):
        self.successes += 1
        self.consecutive_failures = 0
        self.last_ack_ms = ticks_ms()
        self.last_ack_sequence = sequence

    def record_unacknowledged_success(self):
        """记录明确不要求 ACK 的写入，不伪造最近 ACK 信息。"""
        self.successes += 1
        self.consecutive_failures = 0

    def record_failure(self, error):
        self.failures += 1
        self.consecutive_failures += 1
        self.last_error_ms = ticks_ms()
        self.last_error_type = error.__class__.__name__
        self.last_error_message = str(error)


class USBSerialTransport:
    """Use CanMV's stream wrapper with the custom RT-Smart char device."""

    def __init__(self, path=DEVICE_PATH, timeout_ms=100, logger=None):
        self._path = path
        self._timeout_ms = timeout_ms
        self._logger = logger
        _log(logger, "USB", "INFO",
             "正在查找 USB 设备 VID=%04X PID=%04X" % (VID, PID))
        self._stream = None
        self._open_stream(timeout_ms)
        _log(logger, "USB", "INFO", "Dummy 已连接")
        _log(logger, "DUMMY", "INFO",
             "设备=%s 接口=2 OUT=0x03 IN=0x83" % path)

    def _open_stream(self, timeout_ms):
        from usb import Serial

        stream = Serial(self._path, timeout_ms)
        if not stream.open():
            raise DisconnectedError("Dummy 设备打开失败")
        self._stream = stream
        self._timeout_ms = timeout_ms

    def write(self, data):
        try:
            count = self._stream.write(data)
        except OSError:
            raise DisconnectedError("Dummy 在写入期间断开")
        if count != len(data):
            raise ProtocolError("USB 写入长度不足")
        return count

    def read(self, capacity):
        try:
            data = self._stream.read(capacity)
        except OSError as error:
            error_number = error.args[0] if error.args else None
            again = getattr(errno, "EAGAIN", 11) if errno else 11
            would_block = getattr(errno, "EWOULDBLOCK", again) if errno else again
            if error_number in (again, would_block):
                raise TimeoutError("等待响应超时")
            raise DisconnectedError("Dummy 在读取期间断开")
        if not data:
            raise TimeoutError("等待响应超时")
        return bytes(data)

    def close(self):
        if self._stream is not None:
            self._stream.close()
            self._stream = None


class FibreProtocol:
    def __init__(self, transport=None, logger=None, stats=None, debug=False):
        self.transport = transport
        self.logger = logger
        self.stats = stats or ProtocolStats()
        self.debug_enabled = bool(debug)
        self.sequence_counter = 0
        self.interface_json_crc = 0
        self.descriptor_verified = False
        self.static_fallback_active = False
        self.cached_verification_active = False
        self.descriptor_fingerprint = None
        # 已识别的协议档案（PROFILE_BASELINE / PROFILE_STREAM）；未校验时为 None
        self.profile = None
        self._profile_endpoints = ALLOWED_ENDPOINTS

    def set_debug(self, enabled):
        self.debug_enabled = bool(enabled)

    def _set_profile(self, profile):
        self.profile = profile
        self._profile_endpoints = (
            ALLOWED_ENDPOINTS if profile is None else
            frozenset(range(descriptor_profile(profile)["endpoint_count"])))

    @property
    def endpoint_count(self):
        return len(self._profile_endpoints)

    def enable_static_fallback(self):
        # 静态回退只认原版描述；流式固件的 CRC 不同，回退请求会被主控丢弃
        self.interface_json_crc = REFERENCE_JSON_CRC
        self.descriptor_verified = True
        self.static_fallback_active = True
        self.cached_verification_active = False
        self.descriptor_fingerprint = None
        self._set_profile(PROFILE_BASELINE)
        _log(self.logger, "PROTO", "WARN", "静态 CRC 回退已启用")

    def reset_verification(self):
        """撤销当前校验状态；失败回退完整校验前调用。"""
        self.interface_json_crc = 0
        self.descriptor_verified = False
        self.static_fallback_active = False
        self.cached_verification_active = False
        self.descriptor_fingerprint = None
        self._set_profile(None)

    def build_request(self, endpoint, payload=b"", expected_length=0,
                      expect_ack=True):
        # 原版目录内的端点总是允许；流式端点只在已识别为流式描述时允许
        if (endpoint not in ALLOWED_ENDPOINTS and
                endpoint not in self._profile_endpoints):
            _log(self.logger, "SAFETY", "ERROR",
                 "已阻止不允许的端点=%d" % endpoint)
            raise SafetyError("端点不在已验证的 Dummy 接口目录中")
        if endpoint != EP_JSON and not self.descriptor_verified:
            raise SafetyError("RGB 协议描述尚未验证")
        if len(payload) >= 128:
            raise ProtocolError("数据负载过大")
        self.sequence_counter = (self.sequence_counter + 1) & 0x7FFF
        sequence = self.sequence_counter | SEQUENCE_MARKER
        trailer = (PROTOCOL_VERSION if endpoint == EP_JSON
                   else self.interface_json_crc)
        packet = (self._put_header(
                      sequence, endpoint, expected_length, expect_ack) +
                  bytes(payload) + _u16(trailer))
        if len(packet) > MAX_PACKET:
            raise ProtocolError("数据包过大")
        return sequence, packet

    @staticmethod
    def _put_header(sequence, endpoint, expected_length, expect_ack=True):
        endpoint_field = endpoint | ACK_FLAG if expect_ack else endpoint
        return (_u16(sequence) + _u16(endpoint_field) +
                _u16(expected_length))

    def call(self, endpoint, payload=b"", expected_length=0,
             timeout_ms=None, expect_ack=True):
        if self.transport is None:
            raise ProtocolError("USB 传输尚未打开")
        if not expect_ack and expected_length:
            raise ProtocolError("不要求 ACK 时不能读取响应数据")
        if (timeout_ms is not None and
                (not isinstance(timeout_ms, int) or
                 isinstance(timeout_ms, bool) or timeout_ms <= 0)):
            raise ValueError("timeout_ms 必须是正整数")
        sequence, packet = self.build_request(
            endpoint, payload, expected_length, expect_ack=expect_ack)
        self.stats.requests += 1
        try:
            if self.debug_enabled:
                if self.logger is None:
                    hex_dump("TX HEX:", packet)
                else:
                    _log(self.logger, "PROTO", "DEBUG",
                         _hex_text("TX HEX:", packet))
            self.transport.write(packet)
            if not expect_ack:
                self.stats.record_unacknowledged_success()
                if self.debug_enabled:
                    _log(self.logger, "PROTO", "DEBUG",
                         "请求已写入（本调用不等待 ACK）")
                return b""
            started_ms = ticks_ms()
            next_progress_ms = 5000
            while True:
                try:
                    # CanMV usb.Serial.read() 会尝试凑满请求长度。按 Fibre
                    # 响应的预期长度读取，避免短 ACK/数据包后固定等待超时。
                    response = self.transport.read(expected_length + 2)
                except TimeoutError:
                    if timeout_ms is None:
                        raise
                    elapsed_ms = max(
                        0, ticks_diff(ticks_ms(), started_ms))
                    if elapsed_ms >= timeout_ms:
                        raise TimeoutError(
                            "等待长指令 ACK 超时(%dms)" % timeout_ms)
                    if elapsed_ms >= next_progress_ms:
                        _log(
                            self.logger, "PROTO", "INFO",
                            "长指令仍在执行，已等待 %.1f 秒" %
                            (elapsed_ms / 1000.0))
                        next_progress_ms += 5000
                    continue
                if self.debug_enabled:
                    if self.logger is None:
                        hex_dump("RX HEX:", response)
                    else:
                        _log(self.logger, "PROTO", "DEBUG",
                             _hex_text("RX HEX:", response))
                if len(response) < 2:
                    raise ProtocolError("响应长度不足")
                ack_sequence = _read_u16(response)
                if ack_sequence == (sequence | ACK_FLAG):
                    break
                if timeout_ms is None:
                    raise ProtocolError("ACK 序号不匹配")
                _log(
                    self.logger, "PROTO", "WARN",
                    "丢弃迟到 ACK=0x%04X，继续等待=0x%04X" %
                    (ack_sequence, sequence | ACK_FLAG))
        except Exception as error:
            self.stats.record_failure(error)
            raise
        self.stats.record_success(sequence)
        if self.debug_enabled:
            _log(self.logger, "PROTO", "DEBUG",
                 "ACK sequence=0x%04X" % ack_sequence)
        return response[2:]

    def probe(self):
        """Read one harmless byte from endpoint 0 to verify liveness."""
        response = self.call(EP_JSON, _u32(0), 1)
        if not response:
            raise ProtocolError("端点 0 探测返回为空")
        return True

    def _read_descriptor_slice(self, offset, length):
        """按真机单包上限读取描述片段，避免 62 字节请求产生短读等待。"""
        result = bytearray()
        while len(result) < length:
            remaining = length - len(result)
            chunk = self.call(
                EP_JSON, _u32(offset + len(result)),
                min(DESCRIPTOR_READ_CHUNK_SIZE, remaining))
            if not chunk:
                raise ProtocolError(
                    "协议指纹片段提前结束: offset=%d length=%d" %
                    (offset, len(result)))
            if len(chunk) > remaining:
                raise ProtocolError("协议指纹响应超过请求长度")
            result.extend(chunk)
        return bytes(result)

    def fast_verify_descriptor(self, expected_fingerprint=None,
                               fingerprint_version=None,
                               profile=PROFILE_BASELINE):
        """校验分布式只读指纹和描述末尾，供可信缓存快速启动。"""
        self.reset_verification()
        expected = descriptor_profile(profile)
        if (not isinstance(expected_fingerprint, str) or
                len(expected_fingerprint) != 64):
            raise ValueError("缺少有效的缓存协议指纹")
        if fingerprint_version not in (1, REFERENCE_FINGERPRINT_VERSION):
            raise ValueError("缓存协议指纹版本无效")
        if fingerprint_version == 1 and profile != PROFILE_BASELINE:
            raise ValueError("v1 协议指纹只用于原版描述")
        current_offsets = expected["fingerprint_offsets"]
        _log(self.logger, "PROTO", "INFO",
             "正在执行协议快速指纹校验，档案=%s，片段=%d" %
             (profile, len(current_offsets)))
        digest = hashlib.sha256()
        current_digest = hashlib.sha256()
        if fingerprint_version == 1:
            offsets = LEGACY_FINGERPRINT_OFFSETS_V1
            chunk_size = LEGACY_FINGERPRINT_CHUNK_SIZE_V1
        else:
            offsets = current_offsets
            chunk_size = REFERENCE_FINGERPRINT_CHUNK_SIZE
        try:
            for index, offset in enumerate(offsets):
                chunk = self._read_descriptor_slice(offset, chunk_size)
                digest.update(_u32(offset))
                digest.update(chunk)
                if fingerprint_version == 1:
                    current_offset = current_offsets[index]
                    delta = current_offset - offset
                    current_chunk = chunk[
                        delta:delta + REFERENCE_FINGERPRINT_CHUNK_SIZE]
                else:
                    current_offset = offset
                    current_chunk = chunk
                current_digest.update(_u32(current_offset))
                current_digest.update(current_chunk)
            tail = self.call(
                EP_JSON, _u32(expected["json_length"]), 1)
            if tail:
                raise ProtocolError("协议长度超过参考值")
            actual = _finish_sha256(digest)
            if actual != expected_fingerprint:
                raise ProtocolError(
                    "协议快速指纹不匹配: %s" % actual)
        except Exception:
            self.reset_verification()
            raise
        self.interface_json_crc = expected["json_crc"]
        self.descriptor_verified = True
        self.cached_verification_active = True
        self.descriptor_fingerprint = _finish_sha256(current_digest)
        self._set_profile(profile)
        _log(self.logger, "PROTO", "INFO",
             "协议快速指纹通过，SHA256=%s..." % actual[:12])
        return actual

    def read_reference_serial_number(self):
        """读取已验证接口中的只读设备序列号，用于绑定可信缓存。"""
        if not self.descriptor_verified:
            raise SafetyError("读取设备身份前必须先校验协议")
        payload = self.call(
            EP_SERIAL_NUMBER,
            expected_length=TYPE_SIZES["uint64"])
        return unpack_value("uint64", payload)

    def read_and_verify_descriptor(self, keep_descriptor=True):
        _log(self.logger, "PROTO", "INFO", "正在读取协议描述端点 0")
        descriptor = bytearray()
        next_progress = 4096
        # 按已登记的描述长度由短到长逐段精确读取：读到一个长度后探 1 字节末尾，
        # 为空即在此结束；还有数据就接着读到下一个已登记长度。每次请求都等于
        # 剩余字节数，真机 usb.Serial.read() 不会因短读而额外等待超时。
        profile = None
        for name, item in sorted(DESCRIPTOR_PROFILES.items(),
                                 key=lambda pair: pair[1]["json_length"]):
            target_length = item["json_length"]
            if len(descriptor) > target_length:
                continue
            while len(descriptor) < target_length:
                expected = min(
                    DESCRIPTOR_READ_CHUNK_SIZE,
                    target_length - len(descriptor))
                chunk = self.call(
                    EP_JSON, _u32(len(descriptor)), expected)
                if len(chunk) != expected:
                    raise ProtocolError(
                        "JSON 协议描述提前结束: offset=%d expected=%d actual=%d" %
                        (len(descriptor), expected, len(chunk)))
                if len(descriptor) + len(chunk) > MAX_JSON:
                    raise ProtocolError("JSON 协议描述过大")
                descriptor.extend(chunk)
                if len(descriptor) >= next_progress:
                    _log(self.logger, "PROTO", "INFO",
                         "已读取协议描述=%d 字节" % len(descriptor))
                    next_progress += 4096
            tail = self.call(
                EP_JSON, _u32(target_length), 1)
            if not tail:
                profile = name
                break
            descriptor.extend(tail)
        if profile is None:
            raise ProtocolError("JSON 长度超过所有已知固件的参考值")
        expected = descriptor_profile(profile)
        self.interface_json_crc = crc16(PROTOCOL_VERSION, descriptor)
        _log(self.logger, "PROTO", "INFO",
             "JSON 长度=%d CRC=0x%04X 档案=%s" %
             (len(descriptor), self.interface_json_crc, profile))
        if len(descriptor) != expected["json_length"]:
            raise ProtocolError("JSON 长度与真机参考值不匹配: %d != %d" %
                                (len(descriptor), expected["json_length"]))
        if self.interface_json_crc != expected["json_crc"]:
            raise ProtocolError(
                "JSON CRC 与真机参考值不匹配: 0x%04X != 0x%04X" %
                (self.interface_json_crc, expected["json_crc"]))
        verify_full_schema(descriptor, profile)
        self.descriptor_fingerprint = descriptor_fingerprint(
            descriptor, profile)
        self.descriptor_verified = True
        self.static_fallback_active = False
        self.cached_verification_active = False
        self._set_profile(profile)
        _log(self.logger, "PROTO", "INFO",
             "全部 %d 个端点验证通过" % expected["endpoint_count"])
        if keep_descriptor:
            return bytes(descriptor)
        return None


def _members(value):
    if not isinstance(value, dict):
        return []
    members = value.get("members", [])
    return members if isinstance(members, list) else []


def _find_named(items, name):
    for item in items:
        if isinstance(item, dict) and item.get("name") == name:
            return item
    return None


def _verify_function(robot, name, function_id, argument_name,
                     argument_id, argument_type):
    function = _find_named(_members(robot), name)
    if (function is None or function.get("id") != function_id or
            function.get("type") != "function"):
        raise ProtocolError("端点描述不匹配")
    inputs = function.get("inputs", [])
    if not isinstance(inputs, list):
        raise ProtocolError("端点描述不匹配")
    argument = _find_named(inputs, argument_name)
    if (argument is None or argument.get("id") != argument_id or
            argument.get("type") != argument_type):
        raise ProtocolError("端点描述不匹配")


def verify_rgb_schema(descriptor):
    try:
        root = json.loads(descriptor.decode("utf-8"))
    except (ValueError, UnicodeError):
        raise ProtocolError("JSON 协议描述无效")
    if not isinstance(root, list):
        raise ProtocolError("JSON 根节点无效")
    robot = _find_named(root, "robot")
    if robot is None:
        raise ProtocolError("端点描述不匹配")
    _verify_function(robot, "set_rgb_enable", EP_RGB_ENABLE_TRIGGER,
                     "enable", EP_RGB_ENABLE_ARGUMENT, "bool")
    _verify_function(robot, "set_rgb_mode", EP_RGB_MODE_TRIGGER,
                     "mode", EP_RGB_MODE_ARGUMENT, "uint32")


def verify_full_schema(descriptor, profile=PROFILE_BASELINE):
    try:
        root = json.loads(descriptor.decode("utf-8"))
        verify_descriptor_tree(root, profile)
    except (ValueError, UnicodeError) as error:
        raise ProtocolError("完整端点描述无效: %s" % error)
    return True


class DummyRGB:
    def __init__(self, protocol, logger=None):
        self.protocol = protocol
        self.logger = logger

    def rgb_enable(self, enabled):
        if not isinstance(enabled, bool):
            raise ValueError("enabled 必须是 bool")
        _log(self.logger, "RGB", "INFO",
             "设置 RGB 开关=%d" % (1 if enabled else 0))
        self.protocol.call(
            EP_RGB_ENABLE_ARGUMENT, bytes((1 if enabled else 0,)))
        self.protocol.call(EP_RGB_ENABLE_TRIGGER)

    def rgb_mode(self, mode):
        if (not isinstance(mode, int) or isinstance(mode, bool) or
                mode < 0 or mode >= len(RGB_MODE_NAMES)):
            raise ValueError("mode 必须是 0～7 的整数")
        if mode >= 6 and getattr(self.protocol, "profile", None) != PROFILE_RING:
            raise ValueError("当前固件仅支持模式 0～5，请用 rgb off 关闭灯环")
        _log(self.logger, "RGB", "INFO", "设置灯环模式=%d（%s）" %
             (mode, RGB_MODE_NAMES[mode]))
        self.protocol.call(EP_RGB_MODE_ARGUMENT, _u32(mode))
        self.protocol.call(EP_RGB_MODE_TRIGGER)

    def rgb_brightness(self, percent=None):
        if getattr(self.protocol, "profile", None) != PROFILE_RING:
            raise ValueError("当前固件没有灯环亮度接口")
        if percent is not None and (type(percent) is not int or not 0 <= percent <= 100):
            raise ValueError("亮度必须是 0～100 的整数")
        payload = b"" if percent is None else bytes((percent,))
        data = self.protocol.call(EP_RGB_BRIGHTNESS, payload, 4)
        if len(data) != 4 or data[0] > 100 or data[1] > 7 or data[2] > 1 or data[3] > 2:
            raise ProtocolError("灯环状态回读无效")
        if percent is not None and (data[3] or data[0] != percent):
            raise ValueError("灯环未确认亮度设置，请检查休眠状态")
        return {"brightness": data[0], "mode": data[1], "enabled": bool(data[2]), "power": data[3]}
