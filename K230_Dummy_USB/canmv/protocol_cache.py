"""Dummy 协议可信缓存；损坏或不匹配时始终安全回退完整校验。"""

import os

try:
    import ujson as json
except ImportError:
    import json

from dummy_interface import (
    PROFILE_BASELINE,
    REFERENCE_FINGERPRINT_VERSION,
    descriptor_profile,
)


CACHE_VERSION = 1
FINGERPRINT_VERSION = REFERENCE_FINGERPRINT_VERSION
CACHE_PATH = "/sdcard/dummy_protocol_cache.json"
FULL_VERIFY_INTERVAL = 20


def _log(logger, level, message):
    if logger is not None:
        logger.log("PROTO", level, message)


class ProtocolCache:
    """保存完整校验结果；缓存文件本身不能绕过快速指纹检查。"""

    def __init__(self, path=CACHE_PATH, logger=None,
                 full_verify_interval=FULL_VERIFY_INTERVAL):
        self.path = path
        self.logger = logger
        self.full_verify_interval = int(full_verify_interval)
        self.record = None
        self.last_reason = "尚未读取"

    def _validate(self, value):
        if not isinstance(value, dict):
            raise ValueError("缓存根节点不是对象")
        # 流式固件之前写的缓存没有 profile 字段，按原版描述处理
        profile_name = value.get("profile", PROFILE_BASELINE)
        try:
            profile = descriptor_profile(profile_name)
        except ValueError:
            raise ValueError("缓存协议档案无效")
        expected = {
            "version": CACHE_VERSION,
            "json_length": profile["json_length"],
            "json_crc": profile["json_crc"],
            "endpoint_count": profile["endpoint_count"],
        }
        for key, reference in expected.items():
            if value.get(key) != reference:
                raise ValueError("缓存字段 %s 不匹配" % key)
        serial_number = value.get("serial_number")
        fast_boots = value.get("fast_boots")
        fingerprint = value.get("fingerprint")
        fingerprint_version = value.get("fingerprint_version")
        if fingerprint_version not in (1, FINGERPRINT_VERSION):
            raise ValueError("缓存协议指纹版本无效")
        if fingerprint_version == 1 and profile_name != PROFILE_BASELINE:
            raise ValueError("缓存协议指纹版本无效")
        if (not isinstance(fingerprint, str) or len(fingerprint) != 64 or
                any(character not in "0123456789abcdef"
                    for character in fingerprint)):
            raise ValueError("缓存协议指纹无效")
        if (not isinstance(serial_number, int) or
                isinstance(serial_number, bool) or serial_number < 0):
            raise ValueError("缓存设备序列号无效")
        if (not isinstance(fast_boots, int) or isinstance(fast_boots, bool) or
                fast_boots < 0):
            raise ValueError("缓存启动计数无效")
        value["profile"] = profile_name
        return value

    def load(self):
        try:
            with open(self.path, "r") as cache_file:
                record = self._validate(json.load(cache_file))
        except OSError:
            self.record = None
            self.last_reason = "缓存不存在"
            return None
        except (ValueError, TypeError) as error:
            self.record = None
            self.last_reason = "缓存无效: %s" % error
            _log(self.logger, "WARN", self.last_reason + "，将执行完整校验")
            return None
        self.record = record
        if record["fast_boots"] >= self.full_verify_interval:
            self.last_reason = "已达到周期性完整校验次数"
            return None
        self.last_reason = "可信缓存可用"
        return record

    def save(self, serial_number, fingerprint, fast_boots=0,
             profile=PROFILE_BASELINE):
        expected = descriptor_profile(profile)
        record = {
            "version": CACHE_VERSION,
            "profile": profile,
            "json_length": expected["json_length"],
            "json_crc": expected["json_crc"],
            "endpoint_count": expected["endpoint_count"],
            "fingerprint_version": FINGERPRINT_VERSION,
            "fingerprint": str(fingerprint),
            "serial_number": int(serial_number),
            "fast_boots": int(fast_boots),
        }
        self._validate(record)
        temporary = self.path + ".tmp"
        try:
            try:
                os.remove(temporary)
            except OSError:
                pass
            with open(temporary, "w") as cache_file:
                cache_file.write(json.dumps(record))
                try:
                    cache_file.flush()
                except AttributeError:
                    pass
            try:
                os.remove(self.path)
            except OSError:
                pass
            os.rename(temporary, self.path)
        except Exception:
            try:
                os.remove(temporary)
            except OSError:
                pass
            raise
        self.record = record
        self.last_reason = "可信缓存已更新"
        return record

    def invalidate(self):
        removed = False
        for path in (self.path, self.path + ".tmp"):
            try:
                os.remove(path)
                removed = True
            except OSError:
                pass
        self.record = None
        self.last_reason = "缓存已由用户清除"
        return removed

    def status(self):
        return {
            "path": self.path,
            "record": self.record,
            "reason": self.last_reason,
            "full_verify_interval": self.full_verify_interval,
        }
