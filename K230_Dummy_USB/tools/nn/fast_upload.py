#!/usr/bin/env python3
"""快速上传文件到 K230 /sdcard（用于几 MB 的 kmodel）。

    python tools/nn/fast_upload.py build/nn/smoke/best.kmodel /sdcard/nn_models/smoke.kmodel [--port COM11]

原上传器（tools/upload_canmv_files.py）每次只带 192 字节、按 32 字节/3 ms 节流、每次再等 0.15 s
串口静默，实测约 0.8 KB/s，3 MB 模型要 1 小时以上。这里优先用 MicroPython 的 raw-paste 模式
（自带流控窗口，不需要节流），每轮带 8 KB；固件不支持时退回 raw REPL + 大块 base64、按结束符判完成。
先写 ``<目标>.part``，SHA-256 与本地一致后再改名为目标文件；目标目录不存在会自动创建。
只写 /sdcard 下的文件，不导入、不调用任何运动/夹爪接口。
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import re
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

BLOCK = 8192


class RawRepl:
    # 进出 raw REPL 后等板子把提示 / 横幅吐完再清输入缓冲。进入时找横幅、读结果时找结束符，残留输出本身不会被
    # 误读；视觉伺服的板端调用每次进出一回，用更短的值（track_servo.BOARD_SETTLE_S）
    settle_s = 0.2

    def __init__(self, port):
        self.port = port
        self.paste = None
        self.buffer = bytearray()

    def _read_until(self, marker, timeout):
        """读到 marker 为止（含），多读到的字节留在缓冲里给下一次——板子常把应答、输出、
        结束符和提示符一次性发来，不能只看每块末尾。"""
        deadline = time.monotonic() + timeout
        while True:
            index = self.buffer.find(marker)
            if index >= 0:
                data = bytes(self.buffer[:index + len(marker)])
                del self.buffer[:index + len(marker)]
                return data
            if time.monotonic() >= deadline:
                raise TimeoutError("等待 %r 超时；收到 %r" % (marker, bytes(self.buffer[-200:])))
            chunk = self.port.read(self.port.in_waiting or 1)
            if chunk:
                self.buffer += chunk

    def _read_flag(self):
        if self.buffer:
            flag = bytes(self.buffer[:1])
            del self.buffer[:1]
            return flag
        return self.port.read(1)

    def enter(self):
        self.port.write(b"\r\x03\x03")
        time.sleep(self.settle_s)
        self.port.reset_input_buffer()
        self.buffer.clear()
        self.port.write(b"\x01")
        self._read_until(b"raw REPL; CTRL-B to exit\r\n>", 5)

    def exit(self):
        self.port.write(b"\x02")
        time.sleep(self.settle_s)
        self.port.reset_input_buffer()
        self.buffer.clear()

    def _exec_paste(self, code):
        self.port.write(b"\x05A\x01")
        # 应答前可能夹着后台状态日志（约每分钟一行）：在缓冲里找 R\x01 / R\x00
        deadline = time.monotonic() + 5
        while True:
            hits = [(self.buffer.find(m), m) for m in (b"R\x01", b"R\x00")]
            hits = [hit for hit in hits if hit[0] >= 0]
            if hits:
                index, marker = min(hits)
                del self.buffer[:index + 2]
                break
            if time.monotonic() > deadline:
                raise RuntimeError("raw-paste 握手无应答：%r" % bytes(self.buffer[-80:]))
            self.buffer += self.port.read(self.port.in_waiting or 1)
        if marker == b"R\x00":
            self.paste = False
            return None
        while len(self.buffer) < 2:
            self.buffer += self.port.read(2 - len(self.buffer))
        window_inc = int.from_bytes(bytes(self.buffer[:2]), "little")
        del self.buffer[:2]
        window = window_inc
        offset = 0
        while offset < len(code):
            while window == 0 or self.buffer or self.port.in_waiting:
                flag = self._read_flag()
                if flag == b"\x01":
                    window += window_inc
                elif flag == b"\x04":
                    raise RuntimeError("板端中止了粘贴")
                elif flag == b"":
                    continue
            size = min(window, len(code) - offset)
            self.port.write(code[offset:offset + size])
            offset += size
            window -= size
        self.port.write(b"\x04")
        self._read_until(b"\x04", 10)                 # 板端确认收完
        return self._result(60)

    def _exec_plain(self, code):
        for offset in range(0, len(code), 256):
            self.port.write(code[offset:offset + 256])
            time.sleep(0.02)
        self.port.write(b"\x04")
        reply = self._read_until(b"OK", 10)
        return self._result(60)

    def _result(self, timeout):
        out = self._read_until(b"\x04", timeout)[:-1]
        err = self._read_until(b"\x04", timeout)[:-1]
        self._read_until(b">", timeout)
        if err.strip():
            raise RuntimeError(err.decode("utf-8", "replace"))
        return out.decode("utf-8", "replace")

    def exec(self, source):
        code = source.encode("utf-8")
        if self.paste is not False:
            result = self._exec_paste(code)
            if result is not None:
                self.paste = True
                return result
        return self._exec_plain(code)


def upload(port, local, remote):
    data = Path(local).read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    folder = remote.rsplit("/", 1)[0]
    repl = RawRepl(port)
    repl.enter()
    try:
        repl.exec("import os, ubinascii, hashlib\n"
                  "p = ''\n"
                  "for d in %r.split('/')[1:]:\n"
                  "    p += '/' + d\n"
                  "    try:\n        os.stat(p)\n    except OSError:\n        os.mkdir(p)\n" % folder)
        # 上一次中断可能留下没关的句柄和半截 .part（RT-Smart 对已打开的文件再次打开会报 EPERM）
        repl.exec("try:\n    _fu.close()\nexcept Exception:\n    pass\n"
                  "try:\n    os.remove(%r)\nexcept OSError:\n    pass" % (remote + ".part"))
        repl.exec("_fu = open(%r, 'wb')" % (remote + ".part"))
        started = time.monotonic()
        for offset in range(0, len(data), BLOCK):
            chunk = base64.b64encode(data[offset:offset + BLOCK]).decode("ascii")
            t0 = time.monotonic()
            repl.exec("_fu.write(ubinascii.a2b_base64(%r))" % chunk)
            if time.monotonic() - t0 > 2:
                print("  停顿 %.1f s @ %d KB" % (time.monotonic() - t0, offset // 1024), flush=True)
            done = min(len(data), offset + BLOCK)
            if (offset // BLOCK) % 32 == 0 or done == len(data):
                rate = done / max(1e-6, time.monotonic() - started)
                print("  %d/%d KB  %.1f KB/s  %s" % (done // 1024, len(data) // 1024, rate / 1024,
                                                    "raw-paste" if repl.paste else "raw"), flush=True)
        repl.exec("_fu.close(); del _fu")
        remote_digest = repl.exec(
            "h = hashlib.sha256()\n"
            "f = open(%r, 'rb')\n"
            "while True:\n    b = f.read(8192)\n    if not b:\n        break\n    h.update(b)\n"
            "f.close()\nprint('SHA=' + ubinascii.hexlify(h.digest()).decode())" % (remote + ".part"))
        # 板上后台状态日志可能插进输出，按标记取哈希
        match = re.search(r"SHA=([0-9a-f]{64})", remote_digest)
        remote_digest = match.group(1) if match else remote_digest.strip()
        if remote_digest != digest:
            raise RuntimeError("SHA-256 不一致：本地 %s 板上 %s" % (digest, remote_digest))
        repl.exec("try:\n    os.remove(%r)\nexcept OSError:\n    pass\nos.rename(%r, %r)" %
                  (remote, remote + ".part", remote))
        elapsed = time.monotonic() - started
    finally:
        repl.exit()
    return {"bytes": len(data), "sha256": digest, "seconds": round(elapsed, 1),
            "kb_per_s": round(len(data) / 1024 / max(elapsed, 1e-6), 1), "raw_paste": bool(repl.paste)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("local")
    parser.add_argument("remote")
    parser.add_argument("--port", default="COM11")
    args = parser.parse_args(argv)
    if not args.remote.startswith("/sdcard/"):
        raise SystemExit("目标必须在 /sdcard 下")
    import serial
    from tools.upload_canmv_files import BAUDRATE, find_k230_port

    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=0.2, write_timeout=60)
    port.dtr, port.rts, port.port = False, False, find_k230_port(args.port)
    port.open()
    try:
        print(upload(port, args.local, args.remote))
    finally:
        port.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
