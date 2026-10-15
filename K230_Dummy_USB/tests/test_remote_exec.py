"""K230 REPL 远程求值（execute_joint_path._remote）：提速后仍要正确处理后台日志与迟到输出。"""

import re
import threading
import time
import unittest

from tools.calibration import execute_joint_path as remote


class FakeRepl:
    """模拟 K230 友好 REPL：回显输入、延迟后打印结果和提示符，可插入后台日志与迟到输出。"""

    def __init__(self, *, reply_delay=0.02, prompt_delay=0.0, noise=b"", stale=b"",
                 error=False):
        self.buffer = bytearray(stale)
        self.lock = threading.Lock()
        self.reply_delay = reply_delay
        self.prompt_delay = prompt_delay
        self.noise = noise
        self.error = error
        self.sent = []

    @property
    def in_waiting(self):
        with self.lock:
            return len(self.buffer)

    def read(self, size=1):
        deadline = time.monotonic() + 0.1
        while time.monotonic() < deadline:
            with self.lock:
                if self.buffer:
                    chunk = bytes(self.buffer[:size])
                    del self.buffer[:size]
                    return chunk
            time.sleep(0.002)
        return b""

    def write(self, data):
        self.sent.append(bytes(data))
        line = b"".join(self.sent)
        if line.endswith(b"\r\n"):
            self.sent.clear()
            threading.Thread(target=self._respond, args=(line,), daemon=True).start()
        return len(data)

    def flush(self):
        pass

    def _push(self, data):
        with self.lock:
            self.buffer.extend(data)

    def _respond(self, line):
        self._push(line)   # 回显
        time.sleep(self.reply_delay)
        self._push(self.noise)
        if self.error:
            self._push(b"Traceback (most recent call last):\r\nValueError: bad\r\n>>> ")
            return
        marker = re.match(rb"print\('([^']+)'", line).group(1)
        self._push(marker + b" [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]\r\n" + self.noise)
        time.sleep(self.prompt_delay)
        self._push(b">>> ")


class RemoteExecTests(unittest.TestCase):
    def test_returns_value_quickly_without_quiet_waits(self):
        port = FakeRepl(reply_delay=0.02)
        started = time.monotonic()
        value = remote._remote(port, "dc.joint_angles()", "__T__", timeout=2)
        elapsed = time.monotonic() - started
        self.assertEqual(value, "[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]")
        # 旧实现固定等待 0.15 + 0.12 s 串口静默；现在只取决于 K230 的实际响应时间。
        self.assertLess(elapsed, 0.15)

    def test_background_logs_around_result_are_ignored(self):
        noise = b"[01:06:25.620][STATUS][OK] K230\xe8\xbf\x90\xe8\xa1\x8c | Dummy\r\n"
        port = FakeRepl(noise=noise)
        value = remote._remote(port, "x", "__T__", timeout=2)
        self.assertEqual(value, "[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]")

    def test_stale_reply_from_previous_call_is_never_returned(self):
        # 上一次调用超时后迟到的结果和提示符还留在缓冲区里。
        stale = b"__T__1 [9.0, 9.0, 9.0, 9.0, 9.0, 9.0]\r\n>>> __T__ 'old'\r\n>>> "
        port = FakeRepl(stale=stale, reply_delay=0.05)
        value = remote._remote(port, "x", "__T__", timeout=2)
        self.assertEqual(value, "[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]")

    def test_waits_for_prompt_after_the_result(self):
        port = FakeRepl(prompt_delay=0.08)
        started = time.monotonic()
        remote._remote(port, "x", "__T__", timeout=2)
        self.assertGreaterEqual(time.monotonic() - started, 0.08)
        # 返回时提示符已读走，下一次调用从干净的状态开始
        self.assertEqual(port.in_waiting, 0)

    def test_traceback_raises(self):
        with self.assertRaises(RuntimeError):
            remote._remote(FakeRepl(error=True), "x", "__T__", timeout=2)

    def test_timeout_raises(self):
        class Silent(FakeRepl):
            def _respond(self, line):
                pass

        with self.assertRaises(TimeoutError):
            remote._remote(Silent(), "x", "__T__", timeout=0.2)


if __name__ == "__main__":
    unittest.main()
