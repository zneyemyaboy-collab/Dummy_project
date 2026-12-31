"""Pure-Python live dual-camera and read-only joint synchronization logic.

Time and safety semantics:
- All input timestamps (``received_ns`` and optional ``sent_ns``) come from the
  same host's monotonic ``perf_counter_ns`` clock.
- Never subtract VM/ROS wall clock from host timestamps; map relative host
  deltas onto the ROS clock anchored at the first valid input.
- Camera pairing defaults to ``DualCameraPairer`` on host ``received_ns`` for
  historical/offline compatibility (``pair_basis="received"``), and supports
  board send-time pairing via ``SendTimeCameraPairer`` on ``sent_ns``
  (``pair_basis="sent"``). Both modes are software nearest-neighbor pairing,
  NOT hardware shutter or exposure synchronization.
- Joint values are linearly interpolated at each pair's selected midpoint
  (``received_ns`` midpoint in ``received`` mode; ``sent_ns`` midpoint in
  ``sent`` mode) only when cleanly bracketed by consecutive valid samples within
  ``max_joint_gap_ms`` (default 80 ms), with no extrapolation, no dropped-frame
  bridging, no bad-frame bridging, and no ``enabled``-transition bridging.
- Read-only observation only: ``execution_allowed`` is unconditionally ``False``.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math
from typing import Any, Iterable, Optional, Union

if __package__:
    from .camera_pair import (
        BadFrameError,
        CameraFrame,
        CameraPair,
        DEFAULT_MAX_BUFFER_SIZE,
        DEFAULT_MAX_SKEW_MS,
        DEFAULT_SEEN_SEQ_WINDOW,
        DualCameraPairer,
        PAIRING_BASIS_RECEIVED_NS,
        SENT_TIME_NOTE,
        TIME_SOURCE_HOST_RECEIVED_NEAREST,
        VALID_CAMERAS,
        parse_frame_dict,
    )
    from .send_pair import (
        DEFAULT_MAX_TRANSPORT_LATENCY_MS,
        PAIRING_BASIS_SENT_NS,
        SendTimeCameraPair,
        SendTimeCameraPairer,
        TIME_SOURCE_BOARD_SENT_NEAREST,
    )
else:
    from camera_pair import (  # type: ignore[no-redef]
        BadFrameError,
        CameraFrame,
        CameraPair,
        DEFAULT_MAX_BUFFER_SIZE,
        DEFAULT_MAX_SKEW_MS,
        DEFAULT_SEEN_SEQ_WINDOW,
        DualCameraPairer,
        PAIRING_BASIS_RECEIVED_NS,
        SENT_TIME_NOTE,
        TIME_SOURCE_HOST_RECEIVED_NEAREST,
        VALID_CAMERAS,
        parse_frame_dict,
    )
    from send_pair import (  # type: ignore[no-redef]
        DEFAULT_MAX_TRANSPORT_LATENCY_MS,
        PAIRING_BASIS_SENT_NS,
        SendTimeCameraPair,
        SendTimeCameraPairer,
        TIME_SOURCE_BOARD_SENT_NEAREST,
    )

STREAM_JOINTS = "joints"
JOINT_COUNT = 6

DEFAULT_MAX_JOINT_GAP_MS = 80.0
DEFAULT_MAX_JOINT_LATENCY_MS = 25.0
DEFAULT_MAX_JOINT_BUFFER_SIZE = 256
DEFAULT_MAX_PENDING_PAIRS = 32
DEFAULT_PENDING_PAIR_TIMEOUT_MS = 120.0
DEFAULT_ALLOWED_JOINT_STATES = frozenset({0})

PAIR_BASIS_RECEIVED = "received"
PAIR_BASIS_SENT = "sent"
VALID_PAIR_BASES = frozenset({PAIR_BASIS_RECEIVED, PAIR_BASIS_SENT})
DEFAULT_PAIR_BASIS = PAIR_BASIS_RECEIVED

PAIRING_MODE_SOFTWARE_RECEIVED = "software_received_time_nearest"
PAIRING_MODE_SOFTWARE_SENT = "software_sent_time_nearest"
TIME_SEMANTICS_NOTE = "host_received_ns_not_sensor_exposure_software_pairing_only"
TIME_SEMANTICS_NOTE_SENT = "board_sent_ns_not_sensor_exposure_software_pairing_only"

_NS_PER_MS = 1_000_000
_NS_PER_SEC = 1_000_000_000
_REQUIRED_JOINT_FIELDS = (
    "name",
    "seq",
    "received_ns",
    "q_deg",
    "age_ms",
    "rtt_ms",
    "enabled",
    "state",
    "fault",
)


class BadJointError(ValueError):
    """Raised when an incoming joint record violates schema or safety rules."""

    def __init__(self, reason: str, message: str) -> None:
        super().__init__(message)
        self.reason = reason


def _is_strict_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _validate_positive_finite(name: str, value: float, *, allow_zero: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number, got {type(value).__name__}")
    fval = float(value)
    if not math.isfinite(fval) or (fval < 0.0 if allow_zero else fval <= 0.0):
        op = ">=" if allow_zero else ">"
        raise ValueError(f"{name} must be finite and {op} 0, got {value!r}")
    return fval


def ns_to_ros_sec_nanosec(stamp_ns: int) -> tuple[int, int]:
    """Convert non-negative integer nanoseconds to ``(sec, nanosec)``."""
    return divmod(max(0, int(stamp_ns)), _NS_PER_SEC)


class RelativeRosClockMapper:
    """Maps single-host monotonic ``received_ns`` onto ROS clock using one anchor.

    Anchors once on the first valid input; never subtracts VM/ROS wall time from
    host timestamps, and preserves exact nanosecond intervals between events.
    """

    def __init__(self) -> None:
        self._orig_base_ns: Optional[int] = None
        self._ros_base_ns: Optional[int] = None

    @property
    def anchored(self) -> bool:
        return self._orig_base_ns is not None and self._ros_base_ns is not None

    @property
    def orig_base_ns(self) -> Optional[int]:
        return self._orig_base_ns

    @property
    def ros_base_ns(self) -> Optional[int]:
        return self._ros_base_ns

    def anchor(self, orig_received_ns: int, ros_now_ns: int) -> bool:
        """Anchor mapper on first valid input; subsequent calls are no-ops."""
        if not _is_strict_int(orig_received_ns) or orig_received_ns < 0:
            raise ValueError(f"orig_received_ns must be int >= 0, got {orig_received_ns!r}")
        if not _is_strict_int(ros_now_ns) or ros_now_ns < 0:
            raise ValueError(f"ros_now_ns must be int >= 0, got {ros_now_ns!r}")
        if self.anchored:
            return False
        self._orig_base_ns = orig_received_ns
        self._ros_base_ns = ros_now_ns
        return True

    def map_ns(self, orig_ns: int) -> int:
        """Map host ``orig_ns`` to ROS timestamp in nanoseconds."""
        if not self.anchored:
            raise RuntimeError("RelativeRosClockMapper has not been anchored yet")
        if not _is_strict_int(orig_ns) or orig_ns < 0:
            raise ValueError(f"orig_ns must be int >= 0, got {orig_ns!r}")
        assert self._orig_base_ns is not None and self._ros_base_ns is not None
        return max(0, self._ros_base_ns + (orig_ns - self._orig_base_ns))


@dataclass(frozen=True)
class JointSample:
    """Validated read-only joint observation on the host monotonic clock."""

    seq: int
    received_ns: int
    q_deg: tuple[float, ...]
    age_ms: int
    rtt_ms: float
    enabled: bool
    state: int
    fault: int


def parse_joint_dict(
    record: Any,
    *,
    max_latency_ms: float = DEFAULT_MAX_JOINT_LATENCY_MS,
    allowed_states: Iterable[int] = DEFAULT_ALLOWED_JOINT_STATES,
) -> JointSample:
    """Strictly validate a parsed JSON joint observation dict."""
    if not isinstance(record, dict):
        raise BadJointError("invalid_record_type", "joint record must be a JSON object")

    for key in _REQUIRED_JOINT_FIELDS:
        if key not in record:
            raise BadJointError("missing_field", f"missing required joint field {key!r}")

    if record["name"] != STREAM_JOINTS:
        raise BadJointError("invalid_stream_name", f"expected name={STREAM_JOINTS!r}")

    seq = record["seq"]
    if not _is_strict_int(seq) or seq < 0:
        raise BadJointError("invalid_seq", "joint seq must be int >= 0")

    received_ns = record["received_ns"]
    if not _is_strict_int(received_ns) or received_ns < 0:
        raise BadJointError("invalid_received_ns", "joint received_ns must be int >= 0")

    raw_q = record["q_deg"]
    if not isinstance(raw_q, (list, tuple)):
        raise BadJointError("invalid_q_deg_type", "q_deg must be a list of 6 numbers")
    if len(raw_q) != JOINT_COUNT:
        raise BadJointError("invalid_q_deg_length", f"q_deg must have {JOINT_COUNT} elements")
    q_vals: list[float] = []
    for elem in raw_q:
        if isinstance(elem, bool) or not isinstance(elem, (int, float)):
            raise BadJointError("invalid_q_deg_element", "q_deg elements must be numbers")
        fval = float(elem)
        if not math.isfinite(fval):
            raise BadJointError("joint_non_finite", "q_deg contains non-finite value")
        q_vals.append(fval)

    age_ms = record["age_ms"]
    if not _is_strict_int(age_ms) or age_ms < 0:
        raise BadJointError("invalid_age_ms", "age_ms must be int >= 0")

    raw_rtt = record["rtt_ms"]
    if isinstance(raw_rtt, bool) or not isinstance(raw_rtt, (int, float)):
        raise BadJointError("invalid_rtt_ms", "rtt_ms must be a finite number >= 0")
    rtt_ms = float(raw_rtt)
    if not math.isfinite(rtt_ms):
        raise BadJointError("joint_non_finite", "rtt_ms is non-finite")
    if rtt_ms < 0.0:
        raise BadJointError("invalid_rtt_ms", "rtt_ms must be >= 0")

    enabled = record["enabled"]
    if not isinstance(enabled, bool):
        raise BadJointError("invalid_enabled", "enabled must be bool")

    state = record["state"]
    if not _is_strict_int(state):
        raise BadJointError("invalid_state", "state must be int")

    fault = record["fault"]
    if not _is_strict_int(fault):
        raise BadJointError("invalid_fault", "fault must be int")

    if fault != 0:
        raise BadJointError("joint_fault", f"joint fault non-zero ({fault})")

    allowed_set = frozenset(allowed_states)
    if state not in allowed_set:
        raise BadJointError("joint_busy_state", f"joint state {state} is not idle/allowed")

    if (float(age_ms) + rtt_ms) >= max_latency_ms:
        raise BadJointError(
            "joint_stale_latency",
            f"age_ms + rtt_ms >= {max_latency_ms}",
        )

    return JointSample(
        seq=seq,
        received_ns=received_ns,
        q_deg=tuple(q_vals),
        age_ms=age_ms,
        rtt_ms=rtt_ms,
        enabled=enabled,
        state=state,
        fault=fault,
    )


@dataclass(frozen=True)
class FusedCameraPair:
    """Dual-camera software pair enriched with read-only interpolated joint metadata."""

    pair: CameraPair
    mid_ns: int
    q_deg: Optional[tuple[float, ...]]
    enabled: Optional[bool]
    reason: str
    interpolation_mode: str
    left_joint_seq: Optional[int] = None
    right_joint_seq: Optional[int] = None
    left_joint_received_ns: Optional[int] = None
    right_joint_received_ns: Optional[int] = None
    last_joint_reject_reason: Optional[str] = None
    execution_allowed: bool = False

    def __post_init__(self) -> None:
        if self.execution_allowed is not False:
            raise ValueError("execution_allowed must always be False (read-only observation)")

    @property
    def pairing_basis(self) -> str:
        if isinstance(self.pair, SendTimeCameraPair):
            return self.pair.pairing_basis
        return PAIRING_BASIS_RECEIVED_NS

    @property
    def time_source(self) -> str:
        if self.pairing_basis == PAIRING_BASIS_SENT_NS:
            return TIME_SOURCE_BOARD_SENT_NEAREST
        return TIME_SOURCE_HOST_RECEIVED_NEAREST

    @property
    def pairing_mode(self) -> str:
        if self.pairing_basis == PAIRING_BASIS_SENT_NS:
            if self.pair.committed_early:
                return "software_sent_time_nearest_available"
            return PAIRING_MODE_SOFTWARE_SENT
        return PAIRING_MODE_SOFTWARE_RECEIVED

    @property
    def time_note(self) -> str:
        if self.pairing_basis == PAIRING_BASIS_SENT_NS:
            return TIME_SEMANTICS_NOTE_SENT
        return TIME_SEMANTICS_NOTE

    @property
    def send_skew_ns(self) -> Optional[int]:
        top_sent = self.pair.cam_top.sent_ns
        wrist_sent = self.pair.cam_wrist.sent_ns
        if top_sent is None or wrist_sent is None:
            return None
        return abs(top_sent - wrist_sent)

    @property
    def receive_skew_ns(self) -> int:
        return abs(self.pair.cam_top.received_ns - self.pair.cam_wrist.received_ns)

    @property
    def hardware_synced(self) -> bool:
        return False

    @property
    def exposure_time_available(self) -> bool:
        return False

    def to_metadata_dict(
        self,
        clock_mapper: Optional[RelativeRosClockMapper] = None,
    ) -> dict[str, Any]:
        """Serialize pair metadata to a JSON-safe dict (no image payload)."""
        joint_span_ns: Optional[int] = None
        if (
            self.left_joint_received_ns is not None
            and self.right_joint_received_ns is not None
        ):
            joint_span_ns = self.right_joint_received_ns - self.left_joint_received_ns

        payload: dict[str, Any] = {
            "pair_index": self.pair.pair_index,
            "top_seq": self.pair.cam_top.seq,
            "wrist_seq": self.pair.cam_wrist.seq,
            "top_received_ns": self.pair.cam_top.received_ns,
            "wrist_received_ns": self.pair.cam_wrist.received_ns,
            "top_sent_ns": self.pair.cam_top.sent_ns,
            "wrist_sent_ns": self.pair.cam_wrist.sent_ns,
            "skew_ns": self.pair.skew_ns,
            "signed_skew_ns": self.pair.signed_skew_ns,
            "send_skew_ns": self.send_skew_ns,
            "receive_skew_ns": self.receive_skew_ns,
            "mid_ns": self.mid_ns,
            "q_deg": list(self.q_deg) if self.q_deg is not None else None,
            "enabled": self.enabled,
            "execution_allowed": False,
            "reason": self.reason,
            "interpolation_mode": self.interpolation_mode,
            "left_joint_seq": self.left_joint_seq,
            "right_joint_seq": self.right_joint_seq,
            "left_joint_received_ns": self.left_joint_received_ns,
            "right_joint_received_ns": self.right_joint_received_ns,
            "joint_span_ns": joint_span_ns,
            "last_joint_reject_reason": self.last_joint_reject_reason,
            "time_source": self.time_source,
            "pairing_basis": self.pairing_basis,
            "pairing_mode": self.pairing_mode,
            "committed_early": getattr(self.pair, "committed_early", False),
            "hardware_synced": False,
            "exposure_time_available": False,
            "time_note": self.time_note,
            "sent_time_note": SENT_TIME_NOTE,
        }
        if clock_mapper is not None and clock_mapper.anchored:
            ros_top_ns = clock_mapper.map_ns(self.pair.cam_top.received_ns)
            ros_wrist_ns = clock_mapper.map_ns(self.pair.cam_wrist.received_ns)
            ros_mid_ns = clock_mapper.map_ns(self.mid_ns)
            payload.update(
                {
                    "ros_stamp_top_ns": ros_top_ns,
                    "ros_stamp_wrist_ns": ros_wrist_ns,
                    "ros_stamp_mid_ns": ros_mid_ns,
                    "ros_skew_ns": abs(ros_top_ns - ros_wrist_ns),
                    "ros_signed_skew_ns": ros_top_ns - ros_wrist_ns,
                }
            )
        return payload

    def to_metadata_json(
        self,
        clock_mapper: Optional[RelativeRosClockMapper] = None,
    ) -> str:
        """Serialize metadata to compact JSON while forbidding NaN/Infinity."""
        return json.dumps(
            self.to_metadata_dict(clock_mapper=clock_mapper),
            separators=(",", ":"),
            sort_keys=True,
            allow_nan=False,
        )


@dataclass(frozen=True)
class IngestResult:
    """Outcome of feeding one JSONL line or dict into ``CameraJointFuser``."""

    accepted_frame: Optional[CameraFrame]
    accepted_joint: Optional[JointSample]
    fused_pairs: list[FusedCameraPair]
    rejected_reason: Optional[str] = None
    stream_name: Optional[str] = None


class JointHistoryBuffer:
    """Bounded, monotonic joint sample buffer with strict interpolation rules."""

    def __init__(
        self,
        *,
        max_gap_ms: float = DEFAULT_MAX_JOINT_GAP_MS,
        max_latency_ms: float = DEFAULT_MAX_JOINT_LATENCY_MS,
        max_buffer_size: int = DEFAULT_MAX_JOINT_BUFFER_SIZE,
        seen_seq_window: int = DEFAULT_SEEN_SEQ_WINDOW,
        allowed_states: Iterable[int] = DEFAULT_ALLOWED_JOINT_STATES,
    ) -> None:
        max_gap_ms = _validate_positive_finite("max_gap_ms", max_gap_ms, allow_zero=True)
        max_latency_ms = _validate_positive_finite("max_latency_ms", max_latency_ms)
        if not _is_strict_int(max_buffer_size) or max_buffer_size < 2:
            raise ValueError(f"max_buffer_size must be int >= 2, got {max_buffer_size!r}")
        if not _is_strict_int(seen_seq_window) or seen_seq_window < 1:
            raise ValueError(f"seen_seq_window must be int >= 1, got {seen_seq_window!r}")

        self._max_gap_ns = int(round(max_gap_ms * _NS_PER_MS))
        self._max_latency_ms = max_latency_ms
        self._max_buffer_size = max_buffer_size
        self._allowed_states = frozenset(allowed_states)

        self._samples: deque[JointSample] = deque()
        self._seen_window = seen_seq_window
        self._seen_order: deque[int] = deque()
        self._seen_set: set[int] = set()

        self._last_accepted_seq: Optional[int] = None
        self._last_accepted_received_ns: Optional[int] = None
        self._last_evicted_ns: Optional[int] = None

        self._waiting_first_after_clear = False
        self._last_clear_resumed_ns: Optional[int] = None
        self._last_reject_reason: Optional[str] = None

        self._total_inputs = 0
        self._accepted_count = 0
        self._rejected_count = 0
        self._history_clears = 0
        self._evicted_count = 0
        self._reject_reasons: dict[str, int] = {}

    @property
    def max_gap_ns(self) -> int:
        return self._max_gap_ns

    @property
    def buffered_count(self) -> int:
        return len(self._samples)

    @property
    def last_reject_reason(self) -> Optional[str]:
        return self._last_reject_reason

    def _reject_and_clear(self, reason: str) -> tuple[None, str]:
        self._rejected_count += 1
        self._reject_reasons[reason] = self._reject_reasons.get(reason, 0) + 1
        self._last_reject_reason = reason
        self._samples.clear()
        self._waiting_first_after_clear = True
        self._history_clears += 1
        return None, reason

    def _record_seen_seq(self, seq: int) -> None:
        if seq not in self._seen_set:
            if len(self._seen_order) >= self._seen_window:
                evicted = self._seen_order.popleft()
                self._seen_set.discard(evicted)
            self._seen_order.append(seq)
            self._seen_set.add(seq)

    def push_dict(self, record: Any) -> tuple[Optional[JointSample], Optional[str]]:
        """Validate and ingest a joint dict; any rejection clears interpolation history."""
        self._total_inputs += 1
        try:
            sample = parse_joint_dict(
                record,
                max_latency_ms=self._max_latency_ms,
                allowed_states=self._allowed_states,
            )
        except BadJointError as exc:
            return self._reject_and_clear(exc.reason)

        if sample.seq == self._last_accepted_seq or sample.seq in self._seen_set:
            return self._reject_and_clear("joint_duplicate_seq")
        if self._last_accepted_seq is not None and sample.seq < self._last_accepted_seq:
            return self._reject_and_clear("joint_out_of_order_seq")
        if self._last_accepted_received_ns is not None:
            if sample.received_ns == self._last_accepted_received_ns:
                return self._reject_and_clear("joint_duplicate_received_ns")
            if sample.received_ns < self._last_accepted_received_ns:
                return self._reject_and_clear("joint_non_monotonic_received_ns")

        self._last_accepted_seq = sample.seq
        self._last_accepted_received_ns = sample.received_ns
        self._record_seen_seq(sample.seq)
        self._accepted_count += 1

        if self._waiting_first_after_clear:
            self._last_clear_resumed_ns = sample.received_ns
            self._waiting_first_after_clear = False

        if len(self._samples) >= self._max_buffer_size:
            evicted = self._samples.popleft()
            self._last_evicted_ns = evicted.received_ns
            self._evicted_count += 1
        self._samples.append(sample)
        return sample, None

    def try_interpolate(
        self,
        pair: CameraPair,
        mid_ns: int,
        *,
        flushing: bool,
        timed_out: bool,
        overflowed: bool,
    ) -> Optional[FusedCameraPair]:
        """Try to resolve joint state at ``mid_ns``; returns ``None`` if still waiting."""
        if not self._samples:
            if not (flushing or timed_out or overflowed):
                return None
            if self._waiting_first_after_clear:
                reason = "joint_history_cleared"
                last_rej = self._last_reject_reason
            elif overflowed:
                reason = "pending_pair_overflow"
                last_rej = None
            else:
                reason = "joint_missing"
                last_rej = None
            return FusedCameraPair(
                pair=pair,
                mid_ns=mid_ns,
                q_deg=None,
                enabled=None,
                reason=reason,
                interpolation_mode="none",
                last_joint_reject_reason=last_rej,
            )

        oldest = self._samples[0]
        newest = self._samples[-1]

        if mid_ns < oldest.received_ns:
            if self._last_evicted_ns is not None and mid_ns <= self._last_evicted_ns:
                reason = "joint_left_evicted"
                last_rej = None
            elif (
                self._last_clear_resumed_ns is not None
                and mid_ns < self._last_clear_resumed_ns
            ):
                reason = "joint_history_cleared"
                last_rej = self._last_reject_reason
            else:
                reason = "joint_no_left_sample"
                last_rej = None
            return FusedCameraPair(
                pair=pair,
                mid_ns=mid_ns,
                q_deg=None,
                enabled=None,
                reason=reason,
                interpolation_mode="none",
                right_joint_seq=oldest.seq,
                right_joint_received_ns=oldest.received_ns,
                last_joint_reject_reason=last_rej,
            )

        if mid_ns > newest.received_ns:
            if not (flushing or timed_out or overflowed):
                return None
            if flushing:
                reason = "joint_no_right_sample"
            elif overflowed:
                reason = "pending_pair_overflow"
            else:
                reason = "joint_timeout"
            return FusedCameraPair(
                pair=pair,
                mid_ns=mid_ns,
                q_deg=None,
                enabled=None,
                reason=reason,
                interpolation_mode="none",
                left_joint_seq=newest.seq,
                left_joint_received_ns=newest.received_ns,
            )

        # Bracketed: oldest.received_ns <= mid_ns <= newest.received_ns
        left: Optional[JointSample] = None
        right: Optional[JointSample] = None
        for sample in self._samples:
            if sample.received_ns == mid_ns:
                return FusedCameraPair(
                    pair=pair,
                    mid_ns=mid_ns,
                    q_deg=sample.q_deg,
                    enabled=sample.enabled,
                    reason="ok",
                    interpolation_mode="exact",
                    left_joint_seq=sample.seq,
                    right_joint_seq=sample.seq,
                    left_joint_received_ns=sample.received_ns,
                    right_joint_received_ns=sample.received_ns,
                )
            if sample.received_ns < mid_ns:
                left = sample
            else:
                right = sample
                break

        assert left is not None and right is not None
        span_ns = right.received_ns - left.received_ns

        if right.seq != left.seq + 1:
            return FusedCameraPair(
                pair=pair,
                mid_ns=mid_ns,
                q_deg=None,
                enabled=None,
                reason="joint_seq_gap",
                interpolation_mode="none",
                left_joint_seq=left.seq,
                right_joint_seq=right.seq,
                left_joint_received_ns=left.received_ns,
                right_joint_received_ns=right.received_ns,
            )

        if span_ns > self._max_gap_ns:
            return FusedCameraPair(
                pair=pair,
                mid_ns=mid_ns,
                q_deg=None,
                enabled=None,
                reason="joint_gap_exceeded",
                interpolation_mode="none",
                left_joint_seq=left.seq,
                right_joint_seq=right.seq,
                left_joint_received_ns=left.received_ns,
                right_joint_received_ns=right.received_ns,
            )

        if left.enabled != right.enabled:
            return FusedCameraPair(
                pair=pair,
                mid_ns=mid_ns,
                q_deg=None,
                enabled=None,
                reason="joint_enabled_changed",
                interpolation_mode="none",
                left_joint_seq=left.seq,
                right_joint_seq=right.seq,
                left_joint_received_ns=left.received_ns,
                right_joint_received_ns=right.received_ns,
            )

        alpha = (mid_ns - left.received_ns) / span_ns
        interp_q = tuple(
            left.q_deg[i] + alpha * (right.q_deg[i] - left.q_deg[i])
            for i in range(JOINT_COUNT)
        )
        if not all(math.isfinite(val) for val in interp_q):
            return FusedCameraPair(
                pair=pair,
                mid_ns=mid_ns,
                q_deg=None,
                enabled=None,
                reason="joint_non_finite",
                interpolation_mode="none",
                left_joint_seq=left.seq,
                right_joint_seq=right.seq,
                left_joint_received_ns=left.received_ns,
                right_joint_received_ns=right.received_ns,
            )

        return FusedCameraPair(
            pair=pair,
            mid_ns=mid_ns,
            q_deg=interp_q,
            enabled=left.enabled,
            reason="ok",
            interpolation_mode="linear",
            left_joint_seq=left.seq,
            right_joint_seq=right.seq,
            left_joint_received_ns=left.received_ns,
            right_joint_received_ns=right.received_ns,
        )

    def get_stats(self) -> dict[str, Any]:
        return {
            "total_inputs": self._total_inputs,
            "accepted": self._accepted_count,
            "rejected": self._rejected_count,
            "history_clears": self._history_clears,
            "evicted": self._evicted_count,
            "buffered": len(self._samples),
            "reject_reasons": dict(self._reject_reasons),
        }


class CameraJointFuser:
    """Coordinates camera pairer and ``JointHistoryBuffer`` with bounded queues."""

    def __init__(
        self,
        *,
        max_skew_ms: float = DEFAULT_MAX_SKEW_MS,
        max_joint_gap_ms: float = DEFAULT_MAX_JOINT_GAP_MS,
        max_joint_latency_ms: float = DEFAULT_MAX_JOINT_LATENCY_MS,
        max_camera_buffer_size: int = DEFAULT_MAX_BUFFER_SIZE,
        max_joint_buffer_size: int = DEFAULT_MAX_JOINT_BUFFER_SIZE,
        max_pending_pairs: int = DEFAULT_MAX_PENDING_PAIRS,
        pending_pair_timeout_ms: float = DEFAULT_PENDING_PAIR_TIMEOUT_MS,
        allowed_joint_states: Iterable[int] = DEFAULT_ALLOWED_JOINT_STATES,
        pair_basis: str = DEFAULT_PAIR_BASIS,
        max_transport_latency_ms: float = DEFAULT_MAX_TRANSPORT_LATENCY_MS,
        early_skew_ms: float = 0.0,
    ) -> None:
        if not _is_strict_int(max_pending_pairs) or max_pending_pairs < 1:
            raise ValueError(f"max_pending_pairs must be int >= 1, got {max_pending_pairs!r}")
        pending_pair_timeout_ms = _validate_positive_finite(
            "pending_pair_timeout_ms", pending_pair_timeout_ms, allow_zero=True
        )
        if not isinstance(pair_basis, str) or pair_basis not in VALID_PAIR_BASES:
            raise ValueError(
                f"pair_basis must be one of {sorted(VALID_PAIR_BASES)}, got {pair_basis!r}"
            )
        max_transport_latency_ms = _validate_positive_finite(
            "max_transport_latency_ms", max_transport_latency_ms, allow_zero=True
        )

        self._pair_basis = pair_basis
        self._pairing_basis = (
            PAIRING_BASIS_SENT_NS
            if pair_basis == PAIR_BASIS_SENT
            else PAIRING_BASIS_RECEIVED_NS
        )
        self._pairer: Union[DualCameraPairer, SendTimeCameraPairer]
        if pair_basis == PAIR_BASIS_SENT:
            self._pairer = SendTimeCameraPairer(
                max_skew_ms=max_skew_ms,
                max_transport_latency_ms=max_transport_latency_ms,
                early_skew_ms=early_skew_ms,
                max_buffer_size=max_camera_buffer_size,
            )
        else:
            self._pairer = DualCameraPairer(
                max_skew_ms=max_skew_ms,
                max_buffer_size=max_camera_buffer_size,
            )
        self._joints = JointHistoryBuffer(
            max_gap_ms=max_joint_gap_ms,
            max_latency_ms=max_joint_latency_ms,
            max_buffer_size=max_joint_buffer_size,
            allowed_states=allowed_joint_states,
        )
        self._max_pending_pairs = max_pending_pairs
        self._pending_timeout_ns = int(round(pending_pair_timeout_ms * _NS_PER_MS))
        self._pending_pairs: deque[tuple[CameraPair, int]] = deque()
        self._latest_host_ns: Optional[int] = None

        self._total_lines = 0
        self._bad_json_count = 0
        self._unknown_stream_count = 0
        self._emitted_pairs = 0
        self._interpolated_pairs = 0
        self._uninterpolated_pairs = 0
        self._uninterpolated_reasons: dict[str, int] = {}

    @property
    def pair_basis(self) -> str:
        return self._pair_basis

    @property
    def pairer(self) -> Union[DualCameraPairer, SendTimeCameraPairer]:
        return self._pairer

    @property
    def joints(self) -> JointHistoryBuffer:
        return self._joints

    @property
    def pending_pair_count(self) -> int:
        return len(self._pending_pairs)

    def _advance_host_clock(self, received_ns: int) -> None:
        if self._latest_host_ns is None or received_ns > self._latest_host_ns:
            self._latest_host_ns = received_ns

    def _enqueue_pairs(self, pairs: Iterable[CameraPair]) -> None:
        for pair in pairs:
            if self._pair_basis == PAIR_BASIS_SENT:
                assert pair.cam_top.sent_ns is not None and pair.cam_wrist.sent_ns is not None
                mid_ns = (pair.cam_top.sent_ns + pair.cam_wrist.sent_ns) // 2
            else:
                mid_ns = (pair.cam_top.received_ns + pair.cam_wrist.received_ns) // 2
            self._pending_pairs.append((pair, mid_ns))

    def _record_fused(self, fused: FusedCameraPair) -> None:
        self._emitted_pairs += 1
        if fused.q_deg is not None:
            self._interpolated_pairs += 1
        else:
            self._uninterpolated_pairs += 1
            self._uninterpolated_reasons[fused.reason] = (
                self._uninterpolated_reasons.get(fused.reason, 0) + 1
            )

    def _resolve_pending(self, *, flushing: bool) -> list[FusedCameraPair]:
        emitted: list[FusedCameraPair] = []
        while self._pending_pairs:
            pair, mid_ns = self._pending_pairs[0]
            overflowed = len(self._pending_pairs) > self._max_pending_pairs
            timed_out = (
                self._latest_host_ns is not None
                and (self._latest_host_ns - mid_ns) > self._pending_timeout_ns
            )
            fused = self._joints.try_interpolate(
                pair,
                mid_ns,
                flushing=flushing,
                timed_out=timed_out,
                overflowed=overflowed,
            )
            if fused is None:
                break
            self._pending_pairs.popleft()
            self._record_fused(fused)
            emitted.append(fused)
        return emitted

    def push_line(self, line: str) -> IngestResult:
        """Parse one JSONL line and route to camera pairer or joint buffer."""
        self._total_lines += 1
        if not isinstance(line, str) or not line.strip():
            self._bad_json_count += 1
            return IngestResult(None, None, [], rejected_reason="empty_line")
        try:
            record = json.loads(line)
        except json.JSONDecodeError:
            self._bad_json_count += 1
            return IngestResult(None, None, [], rejected_reason="invalid_json")
        return self.push_dict(record)

    def push_dict(self, record: Any) -> IngestResult:
        """Validate and route a parsed JSON object."""
        if not isinstance(record, dict):
            self._bad_json_count += 1
            return IngestResult(None, None, [], rejected_reason="invalid_record_type")

        name = record.get("name")
        if isinstance(name, str) and name in VALID_CAMERAS:
            try:
                frame = parse_frame_dict(record)
            except BadFrameError as exc:
                self._pairer.push_dict(record)
                return IngestResult(
                    None, None, [], rejected_reason=exc.reason, stream_name=name
                )

            accepted_before = self._pairer.get_stats().accepted_frames
            new_pairs = self._pairer.push_frame(frame)
            accepted_after = self._pairer.get_stats().accepted_frames
            if accepted_after == accepted_before:
                drops = self._pairer.recent_drops
                reason = drops[-1].reason if drops else "camera_frame_rejected"
                return IngestResult(
                    None, None, [], rejected_reason=reason, stream_name=name
                )

            self._advance_host_clock(frame.received_ns)
            self._enqueue_pairs(new_pairs)
            fused = self._resolve_pending(flushing=False)
            return IngestResult(
                accepted_frame=frame,
                accepted_joint=None,
                fused_pairs=fused,
                rejected_reason=None,
                stream_name=name,
            )

        if name == STREAM_JOINTS:
            sample, reject_reason = self._joints.push_dict(record)
            if sample is None:
                fused = self._resolve_pending(flushing=False)
                return IngestResult(
                    accepted_frame=None,
                    accepted_joint=None,
                    fused_pairs=fused,
                    rejected_reason=reject_reason,
                    stream_name=STREAM_JOINTS,
                )

            self._advance_host_clock(sample.received_ns)
            new_pairs = self._pairer.advance_time(sample.received_ns)
            self._enqueue_pairs(new_pairs)
            fused = self._resolve_pending(flushing=False)
            return IngestResult(
                accepted_frame=None,
                accepted_joint=sample,
                fused_pairs=fused,
                rejected_reason=None,
                stream_name=STREAM_JOINTS,
            )

        self._unknown_stream_count += 1
        return IngestResult(
            None, None, [], rejected_reason="unknown_stream_name", stream_name=None
        )

    def flush(self) -> list[FusedCameraPair]:
        """Finalize all remaining buffered pairs at EOF; never extrapolates joints."""
        self._enqueue_pairs(self._pairer.flush())
        return self._resolve_pending(flushing=True)

    def get_stats(self) -> dict[str, Any]:
        """Return safe observability statistics (never contains image or sensitive data)."""
        return {
            "pair_basis": self._pair_basis,
            "pairing_basis": self._pairing_basis,
            "total_lines": self._total_lines,
            "bad_json": self._bad_json_count,
            "unknown_stream": self._unknown_stream_count,
            "emitted_pairs": self._emitted_pairs,
            "interpolated_pairs": self._interpolated_pairs,
            "uninterpolated_pairs": self._uninterpolated_pairs,
            "uninterpolated_reasons": dict(self._uninterpolated_reasons),
            "pending_pairs": len(self._pending_pairs),
            "camera_pairer": self._pairer.get_stats().to_dict(),
            "joints": self._joints.get_stats(),
        }
