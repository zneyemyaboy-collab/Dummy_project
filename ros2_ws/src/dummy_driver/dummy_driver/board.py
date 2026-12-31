"""K230 friendly REPL 串口通道。

板端 Dummy 控制器在 REPL 提示符后仍会周期打印 STATUS 心跳，所以「读到提示符就
算一次响应」不可靠。这里沿用 PC 工具链（K230_Dummy_USB/tools/calibration/
execute_joint_path.py）的带序号标记方案：发送 ``print('__TAG__N', expr)``，只认
携带本序号的整行，并要求该行之后出现提示符才算完成。

仅连接已确认身份的腕部通道。拒绝中断当前脚本或强制复位。
"""

import itertools
import re
import time

import serial

from .checks import Frame
from .port_identity import resolve_wrist

BAUDRATE = 115_200
PROMPT = b">>> "
TRACEBACK = "Traceback (most recent call last)"
SERIAL_WRITE_CHUNK = 32
SERIAL_WRITE_DELAY_S = 0.003

_SEQUENCE = itertools.count(1)


class BoardError(RuntimeError):
    """板端抛出异常或返回了无法解析的内容。"""


def write_paced(port: serial.Serial, payload: bytes) -> None:
    """分块写出，避免一次性灌满 UART3 的 REPL 行缓冲。"""

    for offset in range(0, len(payload), SERIAL_WRITE_CHUNK):
        chunk = payload[offset:offset + SERIAL_WRITE_CHUNK]
        if port.write(chunk) != len(chunk):
            raise BoardError("串口短写")
        port.flush()
        if offset + SERIAL_WRITE_CHUNK < len(payload):
            time.sleep(SERIAL_WRITE_DELAY_S)


class BoardLink:
    """按序列号打开腕部 REPL，并支持带标记求值。"""

    def __init__(self, port: str, baudrate: int = BAUDRATE):
        self.port = port
        self.baudrate = baudrate
        self._serial = None

    # ------------------------------------------------------------------ 连接
    @property
    def is_open(self) -> bool:
        return self._serial is not None and self._serial.is_open

    def open(self) -> None:
        if self.is_open:
            return

        port = resolve_wrist(self.port)
        handle = serial.Serial(port=None, baudrate=self.baudrate, timeout=0.05,
                               write_timeout=1.0, exclusive=True)
        handle.dtr = handle.rts = False
        handle.port = port
        handle.open()
        try:
            self._serial = handle
            self._enter_repl()
        except Exception:
            handle.close()
            self._serial = None
            raise

    def close(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            finally:
                self._serial = None

    def _enter_repl(self) -> None:
        handle = self._serial
        time.sleep(0.15)
        if handle.in_waiting:
            raise BoardError("串口非空闲，未接管")
        write_paced(handle, b"\r\n")
        self._read_until(PROMPT, timeout=1.5)
        identity = self.eval(
            "(lambda c:(c.state,c.dummy_serial_number,c.protocol.profile,"
            "c.protocol.descriptor_verified,c.protocol.interface_json_crc,"
            "c.protocol.endpoint_count))(__import__('dummy_controller').get_controller())",
            timeout=2.0)
        import ast
        if ast.literal_eval(identity) != ('READY',54259202667571,'stream_power_rgb',True,0x4C7E,353):
            raise BoardError("主控身份或固件不符，禁止连接")
        self.previous_tick = None

    def _read_until(self, marker: bytes, timeout: float) -> bytes:
        deadline = time.monotonic() + timeout
        data = bytearray()
        while time.monotonic() < deadline:
            chunk = self._serial.read(self._serial.in_waiting or 1)
            if chunk:
                data.extend(chunk)
                if marker in data:
                    return bytes(data)
            else:
                time.sleep(0.02)
        raise TimeoutError(
            "等待 %r 超时；已收到 %r" % (marker, bytes(data)))

    # ------------------------------------------------------------------ 求值
    def eval(self, expression: str, tag: str = "__RES__",
             timeout: float = 30.0) -> str:
        """在板端执行表达式并返回 ``print`` 输出的第一个参数原文。"""

        self.open()
        handle = self._serial

        unique = "%s%d" % (tag, next(_SEQUENCE))
        stale = handle.in_waiting
        if stale:
            handle.read(stale)

        source = "print(%r,%s)" % (unique, expression)
        write_paced(handle, source.encode("ascii") + b"\r\n")

        pattern = re.compile(
            r"^%s\s+(.+?)\r?$" % re.escape(unique), re.MULTILINE)
        deadline = time.monotonic() + timeout
        data = bytearray()
        while time.monotonic() < deadline:
            chunk = handle.read(handle.in_waiting or 1)
            if chunk:
                data.extend(chunk)
                text = bytes(data).decode("utf-8", "replace")
                if TRACEBACK in text:
                    raise BoardError(text)
                match = None
                for match in pattern.finditer(text):
                    pass
                if (match is not None and
                        PROMPT.decode("ascii") in text[match.end():]):
                    return match.group(1).strip()
            else:
                time.sleep(0.005)

        raise TimeoutError(
            "等待 %s 超时；已收到 %r" % (unique, bytes(data)))


    def exec_source(self, source: str, tag: str = "__EXEC__",
                    timeout: float = 20.0) -> None:
        """在板端依次执行若干条简单语句（每条一行），全部成功后返回。

        用于建立/关闭流式会话这类「要先赋值、再调用」的准备动作。只接受单行
        简单语句；不要传复合语句（``if``/``for`` 的块）—— friendly REPL 会
        等缩进块结束，而这里不会补空行。
        """

        self.open()
        handle = self._serial

        unique = "%s%d" % (tag, next(_SEQUENCE))
        stale = handle.in_waiting
        if stale:
            handle.read(stale)

        write_paced(handle, source.replace("\n", "\r\n").encode("ascii") + b"\r\n")
        write_paced(handle, ("print(%r)" % unique).encode("ascii") + b"\r\n")

        pattern = re.compile(
            r"^%s\r?$" % re.escape(unique), re.MULTILINE)
        deadline = time.monotonic() + timeout
        data = bytearray()
        while time.monotonic() < deadline:
            chunk = handle.read(handle.in_waiting or 1)
            if chunk:
                data.extend(chunk)
                text = bytes(data).decode("utf-8", "replace")
                if TRACEBACK in text:
                    raise BoardError(text)
                match = pattern.search(text)
                if (match is not None and
                        PROMPT.decode("ascii") in text[match.end():]):
                    return
            else:
                time.sleep(0.005)

        raise TimeoutError(
            "等待 %s 超时；已收到 %r" % (unique, bytes(data)))


def read_frame(link, expression=None):
    """原生状态快照，不附加查询。"""
    if expression is None:
        expression = "__import__('dummy_stream').read_state(__import__('dummy_controller').robot())"
    raw = link.eval("(lambda s:(s.timestamp_us,s.seq,s.flags,s.state,s.fault,"
                    "s.reply_age_ms,s.joints))(" + expression + ")", tag="__FRAME__",timeout=1.2)
    return Frame.parse(raw)


def read_joint_angles(link, wait_ms=None):
    frame = read_frame(link)
    frame.validate()
    if link.previous_tick is not None and not 0 < ((frame.tick-link.previous_tick) & 0xffffffff) < 5000000:
        raise BoardError("主控时钟异常")
    link.previous_tick = frame.tick
    return frame.q
