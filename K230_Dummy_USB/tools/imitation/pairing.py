"""双视角发送时间对齐。只读取两块相机各自的时钟，不发电机指令。"""
from __future__ import annotations

from dataclasses import dataclass, field
from collections import deque
import statistics
import math
import re
import time
import uuid

# 15 Hz 的 0.5 个周期作为配对上限，过旧的画面另行拒绝。
MAX_PAIR_SKEW_MS = 33.0
MAX_CAMERA_AGE_MS = 200.0
WINDOW = 8


@dataclass
class Clock:
    # 发送时刻，不含曝光、ISP、编码的等待时间。
    tick: int
    pc_ms: float
    error_ms: float
    correction_ms: float = field(default=0., init=False)
    _bucket: list = field(default_factory=list, init=False, repr=False)
    _recent: deque = field(default_factory=lambda: deque(maxlen=3), init=False, repr=False)
    _start_ms: float | None = field(default=None, init=False, repr=False)
    _floor_ms: float | None = field(default=None, init=False, repr=False)
    _previous: int | None = field(default=None, init=False, repr=False)
    _elapsed: int = field(default=0, init=False, repr=False)

    @classmethod
    def from_probes(cls, samples):
        if not samples:
            raise ValueError("没有可用的串口校时样本")
        a, tick, b = min(samples, key=lambda x: x[2] - x[0])
        if not 0 <= b - a <= 30 or not math.isfinite(a + b):
            raise ValueError("校时往返超过 30 ms，请重新打开相机")
        return cls(int(tick), (a+b)/2, 1+(b-a)/2)

    def sent_ns(self, tick, received_ns):
        # 每个接收线程独占自己的时钟。展开 ticks_ms 回绕，拒绝倒退或重复打点。
        ref = self.tick if self._previous is None else self._previous
        delta = (int(tick) - ref + (1 << 29)) % (1 << 30) - (1 << 29)
        if delta < 0 or (delta == 0 and self._previous is not None):
            return None
        self._previous = int(tick)
        self._elapsed += delta
        approx = self.pc_ms + self._elapsed
        # 只跟踪传输时延低分位的缓慢变化。初值来自串口，断流/排队尖峰不参与调钟。
        # 每 5 秒最多修正 0.5 ms。传输基线改变时仍需独立校时验证。
        observed = received_ns/1e6 - approx
        if self._start_ms is None:
            self._start_ms = approx
        if abs(observed - self.correction_ms) < MAX_CAMERA_AGE_MS:
            self._bucket.append(observed)
        if approx - self._start_ms >= 5000:
            if len(self._bucket) >= 30:
                self._recent.append(sorted(self._bucket)[len(self._bucket)//25])
                if self._floor_ms is None:
                    self._floor_ms = self._recent[-1]
                change = statistics.median(self._recent) - self._floor_ms - self.correction_ms
                self.correction_ms += min(.5,max(-.5,change))
            self._bucket.clear()
            self._start_ms = approx
        approx += self.correction_ms
        if approx > received_ns/1e6 + self.error_ms + 2:
            return None
        return round(approx*1e6)


def sync_idle(port, probes=10):
    """仅在已确认空闲的 REPL 上使用。不得打断其它会话。"""
    from workbench import wrist_stream as ws
    samples = []
    with ws._borrowed(port, uuid.uuid4().hex) as repl:
        for _ in range(probes):
            ws._write(port, b"import time\nprint('PAIRCLK',time.ticks_ms())\n")
            port.flush()
            time.sleep(.008)
            a = time.perf_counter_ns()/1e6
            ws._write(port, b"\x04")
            repl._read_until(b"OK", 2)
            reply = repl._result(2)
            b = time.perf_counter_ns()/1e6
            match = re.search(r"PAIRCLK\s+(\d+)", reply)
            if match:
                samples.append((a, int(match[1]), b))
            time.sleep(.004)
    if len(samples)<3:
        raise RuntimeError("相机校时样本不足")
    return Clock.from_probes(samples)


def age_ms(frame, now_ns=None):
    if frame is None:
        return float("inf")
    end = time.perf_counter_ns() if now_ns is None else now_ns
    stamp = frame.sent_ns if frame.sent_ns is not None else frame.received_ns
    return max(0., (end-stamp)/1e6)


def pair_skew_ms(top, wrist):
    if top is None or wrist is None or top.sent_ns is None or wrist.sent_ns is None:
        return None
    return abs(top.sent_ns - wrist.sent_ns)/1e6


def pair_latest(history, wrist, *, clocked=True, now_ns=None):
    """只选已经收到的帧。不使用超时帧，不等待未来帧，未校时的外接流按接收时间降级。"""
    if not history or wrist is None:
        return None, None
    now_ns = time.perf_counter_ns() if now_ns is None else now_ns
    attr = 'sent_ns' if clocked else 'received_ns'
    stamp = getattr(wrist, attr)
    if stamp is None or wrist.received_ns > now_ns or age_ms(wrist, now_ns) > MAX_CAMERA_AGE_MS:
        return None, None
    valid = (f for f in history if getattr(f, attr) is not None
             and f.received_ns <= now_ns and age_ms(f, now_ns) <= MAX_CAMERA_AGE_MS)
    top = min(valid, key=lambda f: abs(getattr(f, attr)-stamp), default=None)
    if top is None or abs(getattr(top, attr)-stamp) > MAX_PAIR_SKEW_MS*1e6:
        return None, None
    return top, wrist


def latest_jpeg(packet):
    """MPP 偶尔合并多张完整 JPEG。只保留最新一张，拒绝截断的包。"""
    if not (packet.startswith(b'\xff\xd8') and packet.endswith(b'\xff\xd9')):
        return None, 0
    boundary = b'\xff\xd9\xff\xd8\xff'
    idx = packet.rfind(boundary)
    if idx == -1:
        return packet, 0
    return packet[idx+2:], packet.count(boundary)

