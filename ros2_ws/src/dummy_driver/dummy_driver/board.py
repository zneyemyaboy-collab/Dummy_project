"""K230 friendly REPL 串口通道。

板端 Dummy 控制器在 REPL 提示符后仍会周期打印 STATUS 心跳，所以「读到提示符就
算一次响应」不可靠。这里沿用 PC 工具链（K230_Dummy_USB/tools/calibration/
execute_joint_path.py）的带序号标记方案：发送 ``print('__TAG__N', expr)``，只认
携带本序号的整行，并要求该行之后出现提示符才算完成。

本模块只做「读」，不提供任何运动接口；运动留给后续的 FollowJointTrajectory
动作服务器，并强制要求 I_UNDERSTAND_MOTION 令牌。
"""

import itertools
import re
import time

import serial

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
        port.write(payload[offset:offset + SERIAL_WRITE_CHUNK])
        port.flush()
        if offset + SERIAL_WRITE_CHUNK < len(payload):
            time.sleep(SERIAL_WRITE_DELAY_S)


class BoardLink:
    """打开 /dev/ttyACM1 的 REPL，并支持带标记求值。"""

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

        handle = serial.Serial(self.port, self.baudrate, timeout=0.05,
                               write_timeout=2.0)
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
        handle.reset_input_buffer()
        # Ctrl-C ×3 打断正在运行的脚本，Ctrl-B 进入 friendly REPL。
        handle.write(b"\x03\x03\x02\r\n")
        handle.flush()
        self._read_until(PROMPT, timeout=8.0)
        self._drain(0.15)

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

    def _drain(self, quiet_seconds: float) -> bytes:
        data = bytearray()
        quiet_deadline = time.monotonic() + quiet_seconds
        while time.monotonic() < quiet_deadline:
            waiting = self._serial.in_waiting
            if waiting:
                data.extend(self._serial.read(waiting))
                quiet_deadline = time.monotonic() + quiet_seconds
            else:
                time.sleep(0.02)
        return bytes(data)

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


def read_joint_angles(link: BoardLink, wait_ms: int = 60):
    """读取六轴运动学角（单位 deg，与 move_j 同坐标）。

    REPL 里没有 ``dc`` 这个名字（那是 CLI 自己建立的习惯别名），这里用模块
    全名调用，和 tools/calibration/execute_joint_path.py 的做法一致。
    """

    text = link.eval(
        "__import__('dummy_controller').joint_angles(True,%d)" % wait_ms,
        tag="__ANGLES__", timeout=15.0)
    values = [float(part) for part in text.strip("()").split(",") if part.strip()]
    if len(values) != 6:
        raise BoardError("关节角数量不对：%r" % text)
    return values
