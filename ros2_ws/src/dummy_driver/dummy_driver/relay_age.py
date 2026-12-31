"""Pure-Python relay-age freshness filter for live SSH-forwarded JSON records.

Uses the difference between the local VM monotonic clock (``time.monotonic_ns()``)
and the single-host ``perf_counter_ns`` timestamp (``received_ns``) carried in
each record. Never uses wall-clock time.

The minimum observed ``now_ns - received_ns`` across valid known-stream records
in the current session serves as the transport baseline. Any record whose
observed delta exceeds the baseline by more than ``max_relay_delay_ms`` is
dropped before entering ``CameraJointFuser``.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Any, Optional

DEFAULT_MAX_RELAY_DELAY_MS = 200.0
DEFAULT_MAX_FUTURE_JUMP_MS = 10_000.0
KNOWN_STREAMS = frozenset({"cam_top", "cam_wrist", "joints"})

_NS_PER_MS = 1_000_000


def _is_strict_nonneg_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def _validate_finite_nonneg(name: str, value: Any, *, allow_zero: bool) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number, got {type(value).__name__}")
    fval = float(value)
    if not math.isfinite(fval) or (fval < 0.0 if allow_zero else fval <= 0.0):
        op = ">=" if allow_zero else ">"
        raise ValueError(f"{name} must be finite and {op} 0, got {value!r}")
    return fval


@dataclass(frozen=True)
class RelayCheckResult:
    """Outcome of checking one decoded record for relay staleness."""

    keep: bool
    extra_ms: float = 0.0
    reason: Optional[str] = None


class RelayAgeFilter:
    """Session-baseline relay staleness filter (no caching of payloads or lines)."""

    def __init__(
        self,
        *,
        max_relay_delay_ms: float = DEFAULT_MAX_RELAY_DELAY_MS,
        max_future_jump_ms: float = DEFAULT_MAX_FUTURE_JUMP_MS,
    ) -> None:
        self._max_relay_delay_ms = _validate_finite_nonneg(
            "max_relay_delay_ms", max_relay_delay_ms, allow_zero=True
        )
        self._max_future_jump_ms = _validate_finite_nonneg(
            "max_future_jump_ms", max_future_jump_ms, allow_zero=False
        )
        self._max_relay_delay_ns = int(round(self._max_relay_delay_ms * _NS_PER_MS))
        self._max_future_jump_ns = int(round(self._max_future_jump_ms * _NS_PER_MS))

        self._min_delta_ns: Optional[int] = None
        self._dropped_count: int = 0
        self._peak_extra_ms: float = 0.0

    @property
    def enabled(self) -> bool:
        return self._max_relay_delay_ms > 0.0

    @property
    def max_relay_delay_ms(self) -> float:
        return self._max_relay_delay_ms

    @property
    def min_delta_ns(self) -> Optional[int]:
        return self._min_delta_ns

    @property
    def dropped_count(self) -> int:
        return self._dropped_count

    @property
    def peak_extra_ms(self) -> float:
        return self._peak_extra_ms

    def check_record(
        self,
        record: Any,
        *,
        now_ns: Optional[int] = None,
    ) -> RelayCheckResult:
        """Check whether a decoded JSON record is fresh enough to enter the fuser.

        Malformed records, unknown streams, or records with missing/invalid
        ``received_ns`` do not update the baseline and are passed through
        (``keep=True``) so downstream ``fuser.push_dict`` preserves original
        rejection diagnostics.
        """
        if not self.enabled:
            return RelayCheckResult(keep=True, extra_ms=0.0, reason=None)

        if not isinstance(record, dict):
            return RelayCheckResult(keep=True, extra_ms=0.0, reason=None)

        name = record.get("name")
        if not isinstance(name, str) or name not in KNOWN_STREAMS:
            return RelayCheckResult(keep=True, extra_ms=0.0, reason=None)

        received_ns = record.get("received_ns")
        if not _is_strict_nonneg_int(received_ns):
            return RelayCheckResult(keep=True, extra_ms=0.0, reason=None)

        if now_ns is None:
            local_now_ns = time.monotonic_ns()
        else:
            if not _is_strict_nonneg_int(now_ns):
                raise ValueError(f"now_ns must be int >= 0, got {now_ns!r}")
            local_now_ns = now_ns

        delta_ns = local_now_ns - received_ns

        # First valid known-stream record establishes the session baseline.
        if self._min_delta_ns is None:
            self._min_delta_ns = delta_ns
            return RelayCheckResult(keep=True, extra_ms=0.0, reason=None)

        # Reject obvious future timestamp jumps without corrupting the baseline.
        if (self._min_delta_ns - delta_ns) > self._max_future_jump_ns:
            self._dropped_count += 1
            return RelayCheckResult(
                keep=False,
                extra_ms=0.0,
                reason="relay_future_timestamp",
            )

        if delta_ns < self._min_delta_ns:
            self._min_delta_ns = delta_ns

        extra_ns = delta_ns - self._min_delta_ns
        extra_ms = extra_ns / _NS_PER_MS
        if extra_ms > self._peak_extra_ms:
            self._peak_extra_ms = extra_ms

        if extra_ns > self._max_relay_delay_ns:
            self._dropped_count += 1
            return RelayCheckResult(
                keep=False,
                extra_ms=extra_ms,
                reason="relay_delay_exceeded",
            )

        return RelayCheckResult(keep=True, extra_ms=extra_ms, reason=None)

    def expired_at_publish(self, reference_ns: int, *, now_ns: Optional[int] = None) -> bool:
        """Read the same relative clock without moving its baseline."""
        if not self.enabled or self._min_delta_ns is None:
            return False
        now = time.monotonic_ns() if now_ns is None else now_ns
        return now - reference_ns - self._min_delta_ns > self._max_relay_delay_ns

    def get_stats(self) -> dict[str, Any]:
        """Return safe observability statistics."""
        return {
            "relay_dropped": self._dropped_count,
            "relay_peak_extra_ms": self._peak_extra_ms,
        }
