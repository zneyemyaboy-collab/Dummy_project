"""Presentation-only event policies for the PC CLI.

The K230 continues to emit every heartbeat.  This module only coalesces stable
copies in the PC display, so communication monitoring remains active while the
operator's terminal stays readable.
"""

from __future__ import annotations

import re
import threading
import time
from dataclasses import dataclass
from typing import Optional


_UPTIME_PREFIX_RE = re.compile(r"^\[\d{2,}:\d{2}:\d{2}\.\d{3}\]")
_CHINESE_COUNTER_RE = re.compile(r"计数\s*\d+/\d+/(\d+)")
_ENGLISH_COUNTER_RE = re.compile(
    r"requests=\d+\s+success=\d+\s+(?:failure|failures)=(\d+)",
    re.IGNORECASE,
)


@dataclass(frozen=True)
class EventDecision:
    emit: bool
    text: str = ""
    suppressed: int = 0


class HeartbeatCoalescer:
    """Emit state changes immediately and summarize stable heartbeats.

    ``interval_s`` controls only the PC display.  Set it to zero to display
    every heartbeat exactly as received.
    """

    def __init__(self, interval_s: float = 9.0, clock=time.monotonic):
        self.interval_s = max(0.0, float(interval_s))
        self.clock = clock
        self._lock = threading.Lock()
        self._signature: Optional[str] = None
        self._last_emit = 0.0
        self._suppressed = 0

    @staticmethod
    def signature(text: str) -> str:
        """Remove uptime and successful-poll counters, retaining failures."""

        stable = _UPTIME_PREFIX_RE.sub("[time]", str(text), count=1)
        stable = _CHINESE_COUNTER_RE.sub(
            lambda match: "计数*/*/%s" % match.group(1), stable)
        stable = _ENGLISH_COUNTER_RE.sub(
            lambda match: "requests=* success=* failure=%s" % match.group(1),
            stable,
        )
        return stable

    def process(self, text: str, now: Optional[float] = None) -> EventDecision:
        now = self.clock() if now is None else float(now)
        if self.interval_s <= 0:
            return EventDecision(True, str(text), 0)

        signature = self.signature(text)
        with self._lock:
            changed = signature != self._signature
            due = (now - self._last_emit) >= self.interval_s
            if changed or self._signature is None:
                self._signature = signature
                self._last_emit = now
                self._suppressed = 0
                return EventDecision(True, str(text), 0)
            if due:
                suppressed = self._suppressed
                self._last_emit = now
                self._suppressed = 0
                suffix = (" | 已合并%d条重复心跳" % suppressed
                          if suppressed else "")
                return EventDecision(True, str(text) + suffix, suppressed)
            self._suppressed += 1
            return EventDecision(False, suppressed=self._suppressed)

    def reset(self) -> None:
        with self._lock:
            self._signature = None
            self._last_emit = 0.0
            self._suppressed = 0

