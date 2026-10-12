"""Standalone RGB-only test. Default invocation is an offline dry-run."""

import sys
import time

from dummy_fibre import (
    DummyRGB,
    FibreProtocol,
    USBSerialTransport,
    EP_RGB_ENABLE_ARGUMENT,
    EP_RGB_ENABLE_TRIGGER,
    EP_RGB_MODE_ARGUMENT,
    EP_RGB_MODE_TRIGGER,
    _u32,
    hex_dump,
)


EXECUTE_OPTION = "--execute-rgb-test"
EXECUTE_TOKEN = "RGB_ONLY_NO_MOTION"


def _sleep_ms(delay_ms):
    if hasattr(time, "sleep_ms"):
        time.sleep_ms(delay_ms)
    else:
        time.sleep(delay_ms / 1000.0)


def dry_run():
    print("[DRY-RUN] 试运行：不会打开 USB 设备")
    protocol = FibreProtocol()
    protocol.enable_static_fallback()
    operations = (
        (EP_RGB_ENABLE_ARGUMENT, b"\x01"),
        (EP_RGB_ENABLE_TRIGGER, b""),
        (EP_RGB_MODE_ARGUMENT, _u32(0)),
        (EP_RGB_MODE_TRIGGER, b""),
        (EP_RGB_MODE_ARGUMENT, _u32(1)),
        (EP_RGB_MODE_TRIGGER, b""),
        (EP_RGB_MODE_ARGUMENT, _u32(2)),
        (EP_RGB_MODE_TRIGGER, b""),
    )
    for endpoint, payload in operations:
        _, packet = protocol.build_request(endpoint, payload)
        hex_dump("DRY TX HEX:", packet)


def hardware_test(allow_static_fallback=False):
    transport = USBSerialTransport()
    protocol = FibreProtocol(transport)
    try:
        try:
            protocol.read_and_verify_descriptor()
        except Exception:
            if not allow_static_fallback:
                raise
            protocol.enable_static_fallback()
        rgb = DummyRGB(protocol)
        rgb.rgb_enable(True)
        _sleep_ms(1000)
        for mode in (0, 1, 2):
            rgb.rgb_mode(mode)
            _sleep_ms(1500)
        for index in range(10):
            rgb.rgb_mode(1 if index & 1 else 2)
            _sleep_ms(500)
        print("[RGB] 已完成 10 次模式切换稳定性测试")
    finally:
        transport.close()


def main(argv=None):
    arguments = list(sys.argv[1:] if argv is None else argv)
    if not arguments:
        dry_run()
        return
    if arguments[:2] != [EXECUTE_OPTION, EXECUTE_TOKEN]:
        raise SystemExit("invalid hardware-test confirmation token")
    allow_static_fallback = False
    for argument in arguments[2:]:
        if argument == "--static-crc-fallback":
            allow_static_fallback = True
        else:
            raise SystemExit("unknown option: %s" % argument)
    hardware_test(allow_static_fallback)


if __name__ == "__main__":
    main()
