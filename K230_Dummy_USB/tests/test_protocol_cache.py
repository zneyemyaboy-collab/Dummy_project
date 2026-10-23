#!/usr/bin/env python3

from pathlib import Path
import json
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))

from protocol_cache import ProtocolCache  # noqa: E402


def test_save_load_count_and_invalidate():
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "protocol-cache.json"
        cache = ProtocolCache(str(path), full_verify_interval=2)
        cache.save(987654321, "a" * 64, 0)
        loaded = cache.load()
        assert loaded["serial_number"] == 987654321
        assert loaded["fingerprint_version"] == 2
        assert loaded["fast_boots"] == 0

        cache.save(987654321, "a" * 64, 2)
        assert cache.load() is None
        assert "周期性完整校验" in cache.last_reason
        assert cache.invalidate()
        assert not path.exists()


def test_corrupt_or_foreign_cache_fails_closed():
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "protocol-cache.json"
        path.write_text("not-json", encoding="utf-8")
        cache = ProtocolCache(str(path))
        assert cache.load() is None
        assert "缓存无效" in cache.last_reason

        path.write_text(json.dumps({
            "version": 1,
            "json_length": 1,
            "json_crc": 1,
            "endpoint_count": 1,
            "fingerprint_version": 2,
            "fingerprint": "wrong",
            "serial_number": 1,
            "fast_boots": 0,
        }), encoding="utf-8")
        assert cache.load() is None


def test_stream_profile_and_legacy_records():
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "protocol-cache.json"
        cache = ProtocolCache(str(path))
        record = cache.save(42, "b" * 64, 0, "stream")
        assert record["json_length"] == 23451
        assert record["endpoint_count"] == 351
        assert cache.load()["profile"] == "stream"

        # 流式固件之前写的缓存没有 profile 字段：按原版描述处理
        legacy = dict(record)
        del legacy["profile"]
        legacy.update(json_length=22501, json_crc=0xD9E9, endpoint_count=336)
        path.write_text(json.dumps(legacy), encoding="utf-8")
        assert cache.load()["profile"] == "baseline"

        # 档案与长度对不上、未知档案、流式档案配 v1 指纹，都不可信
        for broken in (
                dict(record, json_length=22501),
                dict(record, profile="future"),
                dict(record, fingerprint_version=1)):
            path.write_text(json.dumps(broken), encoding="utf-8")
            assert cache.load() is None


def main():
    test_save_load_count_and_invalidate()
    test_corrupt_or_foreign_cache_fails_closed()
    test_stream_profile_and_legacy_records()
    print("PASS: protocol trusted-cache offline tests")


if __name__ == "__main__":
    main()
