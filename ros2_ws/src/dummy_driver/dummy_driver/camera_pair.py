"""Pure-Python dual-camera offline frame validation and nearest-neighbor pairing.

Important time semantics:
- Pairing uses ONLY ``received_ns`` (single-host high-resolution reception
  completion time on the same computer).
- This is software nearest-neighbor pairing on host reception time, NOT
  hardware trigger / shutter exposure synchronization.
- Optional ``sent_ns`` (board send time mapped to the same host clock) is NOT
  sensor exposure time and is ONLY used to compute transport latency
  (``received_ns - sent_ns``), never for pairing decisions.
"""

from __future__ import annotations

import base64
import binascii
from collections import deque
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from typing import Any, Optional, Union

CAMERA_TOP = "cam_top"
CAMERA_WRIST = "cam_wrist"
VALID_CAMERAS = frozenset({CAMERA_TOP, CAMERA_WRIST})

DEFAULT_MAX_SKEW_MS = 30.0
DEFAULT_MAX_BUFFER_SIZE = 32
DEFAULT_SEEN_SEQ_WINDOW = 1024
DEFAULT_DROP_HISTORY_LIMIT = 256

TIME_SOURCE_HOST_RECEIVED_NEAREST = "host_received_ns_software_nearest"
PAIRING_BASIS_RECEIVED_NS = "received_ns"
SENT_TIME_NOTE = "board_sent_ns_is_transport_only_not_exposure"

_NS_PER_MS = 1_000_000


class BadFrameError(ValueError):
    """Raised when an input camera frame record is malformed or violates invariants."""

    def __init__(self, reason: str, message: str) -> None:
        super().__init__(message)
        self.reason = reason


def _is_strict_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _validate_finite_non_negative(name: str, value: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number, got {type(value).__name__}")
    fval = float(value)
    if not math.isfinite(fval) or fval < 0.0:
        raise ValueError(f"{name} must be finite and >= 0, got {value!r}")
    return fval


def decode_and_validate_jpeg_b64(jpeg_b64: Any) -> tuple[bytes, str]:
    """Decode base64 JPEG payload and verify JPEG SOI/marker/EOI framing."""
    if not isinstance(jpeg_b64, str):
        raise BadFrameError("invalid_jpeg_b64", "jpeg_b64 must be a string")
    cleaned = "".join(jpeg_b64.split())
    if not cleaned:
        raise BadFrameError("invalid_jpeg_b64", "jpeg_b64 must be non-empty")
    try:
        raw = base64.b64decode(cleaned, validate=True)
    except (binascii.Error, ValueError) as exc:
        raise BadFrameError("invalid_jpeg_b64", f"invalid base64 payload: {exc}") from exc

    _validate_jpeg(raw)
    return raw, cleaned


def _validate_jpeg(raw: bytes) -> None:
    trimmed = raw.rstrip(b"\x00")
    if len(trimmed) < 4 or trimmed[:2] != b"\xff\xd8" or trimmed[2:3] != b"\xff" or trimmed[-2:] != b"\xff\xd9":
        raise BadFrameError(
            "invalid_jpeg_bytes",
            "decoded payload is not a valid JPEG (expected SOI 0xFFD8, marker 0xFF, and EOI 0xFFD9)",
        )


@dataclass(frozen=True)
class CameraFrame:
    """Validated single camera frame captured on the host clock."""

    name: str
    seq: int
    received_ns: int
    sent_ns: Optional[int]
    jpeg_bytes: bytes
    jpeg_b64: str
    time_source: str = TIME_SOURCE_HOST_RECEIVED_NEAREST

    @property
    def transport_latency_ns(self) -> Optional[int]:
        """Host reception minus board send time (transport only, not exposure)."""
        if self.sent_ns is None:
            return None
        return self.received_ns - self.sent_ns

    @property
    def transport_latency_ms(self) -> Optional[float]:
        latency_ns = self.transport_latency_ns
        if latency_ns is None:
            return None
        return latency_ns / _NS_PER_MS

    def to_metadata_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "seq": self.seq,
            "received_ns": self.received_ns,
            "sent_ns": self.sent_ns,
            "transport_latency_ns": self.transport_latency_ns,
            "transport_latency_ms": self.transport_latency_ms,
            "jpeg_size_bytes": len(self.jpeg_bytes),
        }


@dataclass(frozen=True)
class CameraPair:
    """Software-paired dual-camera frames matched by nearest host ``received_ns``."""

    pair_index: int
    cam_top: CameraFrame
    cam_wrist: CameraFrame
    skew_ns: int
    signed_skew_ns: int
    max_skew_ns: int
    time_source: str = TIME_SOURCE_HOST_RECEIVED_NEAREST
    hardware_synced: bool = False

    @property
    def skew_ms(self) -> float:
        return self.skew_ns / _NS_PER_MS

    @property
    def signed_skew_ms(self) -> float:
        return self.signed_skew_ns / _NS_PER_MS

    @property
    def reference_received_ns(self) -> int:
        """Earliest host timestamp at which both frames in the pair have arrived."""
        return max(self.cam_top.received_ns, self.cam_wrist.received_ns)

    def to_metadata_dict(self, stats: Optional[dict[str, Any]] = None) -> dict[str, Any]:
        payload: dict[str, Any] = {
            "pair_index": self.pair_index,
            "time_source": self.time_source,
            "pairing_basis": PAIRING_BASIS_RECEIVED_NS,
            "hardware_synced": self.hardware_synced,
            "sent_time_note": SENT_TIME_NOTE,
            "max_skew_ns": self.max_skew_ns,
            "max_skew_ms": self.max_skew_ns / _NS_PER_MS,
            "skew_ns": self.skew_ns,
            "skew_ms": self.skew_ms,
            "signed_skew_ns": self.signed_skew_ns,
            "signed_skew_ms": self.signed_skew_ms,
            "reference_received_ns": self.reference_received_ns,
            "cam_top": self.cam_top.to_metadata_dict(),
            "cam_wrist": self.cam_wrist.to_metadata_dict(),
        }
        if stats is not None:
            payload["stats"] = stats
        return payload


@dataclass(frozen=True)
class DropRecord:
    """Record of a rejected or expired frame for observability and auditing."""

    camera: Optional[str]
    seq: Optional[int]
    received_ns: Optional[int]
    reason: str
    detail: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "camera": self.camera,
            "seq": self.seq,
            "received_ns": self.received_ns,
            "reason": self.reason,
            "detail": self.detail,
        }


@dataclass
class PairerStats:
    """Snapshot of pairing, expiration, duplicate, and bad-data counters."""

    total_inputs: int = 0
    accepted_frames: int = 0
    accepted_by_camera: dict[str, int] = field(
        default_factory=lambda: {CAMERA_TOP: 0, CAMERA_WRIST: 0}
    )
    paired_count: int = 0
    expired_dropped: int = 0
    duplicate_dropped: int = 0
    bad_data_dropped: int = 0
    drop_reasons: dict[str, int] = field(default_factory=dict)
    buffered_by_camera: dict[str, int] = field(
        default_factory=lambda: {CAMERA_TOP: 0, CAMERA_WRIST: 0}
    )
    time_source: str = TIME_SOURCE_HOST_RECEIVED_NEAREST
    hardware_synced: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "total_inputs": self.total_inputs,
            "accepted_frames": self.accepted_frames,
            "accepted_by_camera": dict(self.accepted_by_camera),
            "paired_count": self.paired_count,
            "expired_dropped": self.expired_dropped,
            "duplicate_dropped": self.duplicate_dropped,
            "bad_data_dropped": self.bad_data_dropped,
            "drop_reasons": dict(self.drop_reasons),
            "buffered_by_camera": dict(self.buffered_by_camera),
            "time_source": self.time_source,
            "hardware_synced": self.hardware_synced,
        }


def parse_frame_dict(record: Any) -> CameraFrame:
    """Validate and convert a parsed JSON object into a ``CameraFrame``."""
    if not isinstance(record, dict):
        raise BadFrameError("invalid_record_type", "frame record must be a JSON object")

    name = record.get("name")
    if not isinstance(name, str) or name not in VALID_CAMERAS:
        raise BadFrameError(
            "invalid_camera_name",
            f"name must be one of {sorted(VALID_CAMERAS)}, got {name!r}",
        )

    seq = record.get("seq")
    if not _is_strict_int(seq) or seq < 0:
        raise BadFrameError("invalid_seq", f"seq must be an integer >= 0, got {seq!r}")

    received_ns = record.get("received_ns")
    if not _is_strict_int(received_ns) or received_ns < 0:
        raise BadFrameError(
            "invalid_received_ns",
            f"received_ns must be an integer >= 0, got {received_ns!r}",
        )

    sent_ns = record.get("sent_ns", None)
    if sent_ns is not None:
        if not _is_strict_int(sent_ns) or sent_ns < 0:
            raise BadFrameError(
                "invalid_sent_ns",
                f"sent_ns must be an integer >= 0 or null, got {sent_ns!r}",
            )
        if sent_ns > received_ns:
            raise BadFrameError(
                "sent_after_received",
                f"sent_ns ({sent_ns}) cannot exceed received_ns ({received_ns})",
            )

    if isinstance(record.get("jpeg_bytes"), bytes) and "jpeg_b64" not in record:
        # Only binary input can supply bytes. Retain the existing CameraFrame contract.
        jpeg_bytes = record["jpeg_bytes"]
        _validate_jpeg(jpeg_bytes)
        cleaned_b64 = base64.b64encode(jpeg_bytes).decode("ascii")
    else:
        if "jpeg_b64" not in record:
            raise BadFrameError("missing_jpeg_b64", "missing required field jpeg_b64")
        jpeg_bytes, cleaned_b64 = decode_and_validate_jpeg_b64(record["jpeg_b64"])

    return CameraFrame(
        name=name,
        seq=seq,
        received_ns=received_ns,
        sent_ns=sent_ns,
        jpeg_bytes=jpeg_bytes,
        jpeg_b64=cleaned_b64,
        time_source=TIME_SOURCE_HOST_RECEIVED_NEAREST,
    )


def parse_frame_line(line: str) -> CameraFrame:
    """Parse a single JSONL line into a validated ``CameraFrame``."""
    if not isinstance(line, str) or not line.strip():
        raise BadFrameError("empty_line", "JSONL line must be a non-empty string")
    try:
        parsed = json.loads(line)
    except json.JSONDecodeError as exc:
        raise BadFrameError("invalid_json", f"malformed JSON line: {exc}") from exc
    return parse_frame_dict(parsed)


class _CameraStreamState:
    """Bounded per-camera deduplication and monotonicity tracker."""

    def __init__(self, seen_window: int) -> None:
        self._seen_window = seen_window
        self._seen_order: deque[int] = deque()
        self._seen_set: set[int] = set()
        self.last_seq: Optional[int] = None
        self.last_received_ns: Optional[int] = None

    def is_duplicate_seq(self, seq: int) -> bool:
        return seq == self.last_seq or seq in self._seen_set

    def record_accepted(self, seq: int, received_ns: int) -> None:
        self.last_seq = seq
        self.last_received_ns = received_ns
        if seq not in self._seen_set:
            if len(self._seen_order) >= self._seen_window:
                evicted = self._seen_order.popleft()
                self._seen_set.discard(evicted)
            self._seen_order.append(seq)
            self._seen_set.add(seq)


class DualCameraPairer:
    """Bounded dual-camera look-ahead nearest-neighbor pairer on host ``received_ns``.

    Decision policy:
    - Each camera maintains a bounded FIFO queue (``max_buffer_size >= 2``).
    - Only ``received_ns`` is used for pairing; ``sent_ns`` is strictly ignored
      for matching and kept only for transport latency reporting.
    - Given queue heads ``(top0, wrist0)`` within ``max_skew_ns``:
      * If ``top0.received_ns == wrist0.received_ns``, pair immediately.
      * Otherwise, wait for the next frame on the *earlier* camera stream so we
        can check whether that next frame is strictly closer to the later head
        frame (avoiding greedy first-match pairing).
      * If the next frame on the earlier stream is strictly closer, discard the
        earlier head as ``superseded`` and re-evaluate.
      * If the next frame is not strictly closer, ``(top0, wrist0)`` is provably
        mutually nearest under monotonic arrival and is emitted immediately.
    - On stream stall/disconnect (``stale_timeout_ms``), buffer pressure
      (``max_buffer_size``), ``advance_time()``, or ``flush()``, pending pairs
      are resolved and stale unpaired frames are dropped so memory never grows
      unboundedly.
    """

    def __init__(
        self,
        *,
        max_skew_ms: float = DEFAULT_MAX_SKEW_MS,
        max_buffer_size: int = DEFAULT_MAX_BUFFER_SIZE,
        stale_timeout_ms: Optional[float] = None,
        seen_seq_window: int = DEFAULT_SEEN_SEQ_WINDOW,
        drop_history_limit: int = DEFAULT_DROP_HISTORY_LIMIT,
    ) -> None:
        max_skew_ms = _validate_finite_non_negative("max_skew_ms", max_skew_ms)
        if not _is_strict_int(max_buffer_size) or max_buffer_size < 2:
            raise ValueError(
                f"max_buffer_size must be an integer >= 2 for look-ahead pairing, got {max_buffer_size!r}"
            )
        if not _is_strict_int(seen_seq_window) or seen_seq_window < 1:
            raise ValueError(f"seen_seq_window must be an integer >= 1, got {seen_seq_window!r}")
        if not _is_strict_int(drop_history_limit) or drop_history_limit < 0:
            raise ValueError(
                f"drop_history_limit must be an integer >= 0, got {drop_history_limit!r}"
            )

        if stale_timeout_ms is None:
            resolved_stale_ms = max(200.0, 2.0 * max_skew_ms)
        else:
            resolved_stale_ms = _validate_finite_non_negative("stale_timeout_ms", stale_timeout_ms)
            if resolved_stale_ms < max_skew_ms:
                raise ValueError(
                    f"stale_timeout_ms ({resolved_stale_ms}) must be >= max_skew_ms ({max_skew_ms})"
                )

        self._max_skew_ms = max_skew_ms
        self._max_skew_ns = int(round(max_skew_ms * _NS_PER_MS))
        self._max_buffer_size = max_buffer_size
        self._stale_timeout_ms = resolved_stale_ms
        self._stale_timeout_ns = int(round(resolved_stale_ms * _NS_PER_MS))

        self._q_top: deque[CameraFrame] = deque()
        self._q_wrist: deque[CameraFrame] = deque()
        self._stream_state: dict[str, _CameraStreamState] = {
            CAMERA_TOP: _CameraStreamState(seen_seq_window),
            CAMERA_WRIST: _CameraStreamState(seen_seq_window),
        }

        self._latest_clock_ns: Optional[int] = None
        self._next_pair_index = 0
        self._drop_history: deque[DropRecord] = deque(maxlen=drop_history_limit)

        self._total_inputs = 0
        self._accepted_frames = 0
        self._accepted_by_camera: dict[str, int] = {CAMERA_TOP: 0, CAMERA_WRIST: 0}
        self._paired_count = 0
        self._expired_dropped = 0
        self._duplicate_dropped = 0
        self._bad_data_dropped = 0
        self._drop_reasons: dict[str, int] = {}

    @property
    def max_skew_ms(self) -> float:
        return self._max_skew_ms

    @property
    def max_skew_ns(self) -> int:
        return self._max_skew_ns

    @property
    def max_buffer_size(self) -> int:
        return self._max_buffer_size

    @property
    def stale_timeout_ms(self) -> float:
        return self._stale_timeout_ms

    @property
    def recent_drops(self) -> list[DropRecord]:
        return list(self._drop_history)

    def get_stats(self) -> PairerStats:
        return PairerStats(
            total_inputs=self._total_inputs,
            accepted_frames=self._accepted_frames,
            accepted_by_camera=dict(self._accepted_by_camera),
            paired_count=self._paired_count,
            expired_dropped=self._expired_dropped,
            duplicate_dropped=self._duplicate_dropped,
            bad_data_dropped=self._bad_data_dropped,
            drop_reasons=dict(self._drop_reasons),
            buffered_by_camera={
                CAMERA_TOP: len(self._q_top),
                CAMERA_WRIST: len(self._q_wrist),
            },
            time_source=TIME_SOURCE_HOST_RECEIVED_NEAREST,
            hardware_synced=False,
        )

    def _add_drop_record(self, record: DropRecord) -> None:
        self._drop_reasons[record.reason] = self._drop_reasons.get(record.reason, 0) + 1
        if self._drop_history.maxlen and self._drop_history.maxlen > 0:
            self._drop_history.append(record)

    def _record_bad_data(
        self,
        *,
        reason: str,
        detail: str,
        camera: Optional[str] = None,
        seq: Optional[int] = None,
        received_ns: Optional[int] = None,
    ) -> None:
        self._bad_data_dropped += 1
        self._add_drop_record(
            DropRecord(
                camera=camera,
                seq=seq,
                received_ns=received_ns,
                reason=reason,
                detail=detail,
            )
        )

    def _record_duplicate(self, frame: CameraFrame, detail: str) -> None:
        self._duplicate_dropped += 1
        self._add_drop_record(
            DropRecord(
                camera=frame.name,
                seq=frame.seq,
                received_ns=frame.received_ns,
                reason="duplicate_seq",
                detail=detail,
            )
        )

    def _record_queue_drop(self, frame: CameraFrame, *, reason: str, detail: str) -> None:
        self._expired_dropped += 1
        self._add_drop_record(
            DropRecord(
                camera=frame.name,
                seq=frame.seq,
                received_ns=frame.received_ns,
                reason=reason,
                detail=detail,
            )
        )

    def _make_pair(self, top: CameraFrame, wrist: CameraFrame) -> CameraPair:
        signed_skew_ns = top.received_ns - wrist.received_ns
        pair = CameraPair(
            pair_index=self._next_pair_index,
            cam_top=top,
            cam_wrist=wrist,
            skew_ns=abs(signed_skew_ns),
            signed_skew_ns=signed_skew_ns,
            max_skew_ns=self._max_skew_ns,
            time_source=TIME_SOURCE_HOST_RECEIVED_NEAREST,
            hardware_synced=False,
        )
        self._next_pair_index += 1
        self._paired_count += 1
        return pair

    def push_line(self, line: str) -> list[CameraPair]:
        """Parse a JSONL line and feed it to the pairer; bad lines are safely rejected."""
        try:
            frame = parse_frame_line(line)
        except BadFrameError as exc:
            self._total_inputs += 1
            self._record_bad_data(reason=exc.reason, detail=str(exc))
            return []
        return self.push_frame(frame)

    def push_dict(self, record: Any) -> list[CameraPair]:
        """Validate a dict record and feed it to the pairer; bad records are safely rejected."""
        try:
            frame = parse_frame_dict(record)
        except BadFrameError as exc:
            self._total_inputs += 1
            camera = record.get("name") if isinstance(record, dict) and isinstance(record.get("name"), str) else None
            seq = record.get("seq") if isinstance(record, dict) and _is_strict_int(record.get("seq")) else None
            received_ns = (
                record.get("received_ns")
                if isinstance(record, dict) and _is_strict_int(record.get("received_ns"))
                else None
            )
            self._record_bad_data(
                reason=exc.reason,
                detail=str(exc),
                camera=camera,
                seq=seq,
                received_ns=received_ns,
            )
            return []
        return self.push_frame(frame)

    def push_frame(self, frame: CameraFrame) -> list[CameraPair]:
        """Ingest a ``CameraFrame`` and return any newly finalized pairs."""
        self._total_inputs += 1

        if not isinstance(frame, CameraFrame):
            self._record_bad_data(
                reason="invalid_frame_type",
                detail=f"expected CameraFrame, got {type(frame).__name__}",
            )
            return []
        if frame.name not in VALID_CAMERAS:
            self._record_bad_data(
                reason="invalid_camera_name",
                detail=f"unknown camera {frame.name!r}",
                camera=frame.name,
                seq=frame.seq,
                received_ns=frame.received_ns,
            )
            return []
        if not _is_strict_int(frame.seq) or frame.seq < 0:
            self._record_bad_data(
                reason="invalid_seq",
                detail=f"invalid seq {frame.seq!r}",
                camera=frame.name,
            )
            return []
        if not _is_strict_int(frame.received_ns) or frame.received_ns < 0:
            self._record_bad_data(
                reason="invalid_received_ns",
                detail=f"invalid received_ns {frame.received_ns!r}",
                camera=frame.name,
                seq=frame.seq,
            )
            return []
        if frame.sent_ns is not None and (
            not _is_strict_int(frame.sent_ns)
            or frame.sent_ns < 0
            or frame.sent_ns > frame.received_ns
        ):
            self._record_bad_data(
                reason="invalid_sent_ns",
                detail=f"invalid sent_ns {frame.sent_ns!r} vs received_ns {frame.received_ns}",
                camera=frame.name,
                seq=frame.seq,
                received_ns=frame.received_ns,
            )
            return []

        state = self._stream_state[frame.name]
        if state.is_duplicate_seq(frame.seq):
            self._record_duplicate(
                frame,
                detail=f"duplicate seq={frame.seq} on {frame.name} (last_seq={state.last_seq})",
            )
            return []
        if state.last_seq is not None and frame.seq < state.last_seq:
            self._record_bad_data(
                reason="out_of_order_seq",
                detail=f"seq={frame.seq} < last_seq={state.last_seq} on {frame.name}",
                camera=frame.name,
                seq=frame.seq,
                received_ns=frame.received_ns,
            )
            return []
        if state.last_received_ns is not None and frame.received_ns < state.last_received_ns:
            self._record_bad_data(
                reason="non_monotonic_received_ns",
                detail=(
                    f"received_ns={frame.received_ns} < "
                    f"last_received_ns={state.last_received_ns} on {frame.name}"
                ),
                camera=frame.name,
                seq=frame.seq,
                received_ns=frame.received_ns,
            )
            return []

        state.record_accepted(frame.seq, frame.received_ns)
        self._accepted_frames += 1
        self._accepted_by_camera[frame.name] += 1

        if self._latest_clock_ns is None or frame.received_ns > self._latest_clock_ns:
            self._latest_clock_ns = frame.received_ns

        queue = self._q_top if frame.name == CAMERA_TOP else self._q_wrist
        queue.append(frame)

        pairs = self._try_match(flushing=False)
        self._enforce_buffer_limits(pairs)
        return pairs

    def advance_time(self, now_ns: int) -> list[CameraPair]:
        """Advance the pairer clock (in host ns) to resolve stalls/timeouts when streams pause."""
        if not _is_strict_int(now_ns) or now_ns < 0:
            raise ValueError(f"now_ns must be an integer >= 0, got {now_ns!r}")
        if self._latest_clock_ns is None or now_ns > self._latest_clock_ns:
            self._latest_clock_ns = now_ns
        return self._try_match(flushing=False)

    def flush(self) -> list[CameraPair]:
        """Finalize any remaining buffered pairs at end-of-stream and drop unpaired frames."""
        return self._try_match(flushing=True)

    def _is_pair_wait_timed_out(self, top0: CameraFrame, wrist0: CameraFrame) -> bool:
        if self._latest_clock_ns is None:
            return False
        later_ns = max(top0.received_ns, wrist0.received_ns)
        return (self._latest_clock_ns - later_ns) > self._stale_timeout_ns

    def _try_match(self, *, flushing: bool) -> list[CameraPair]:
        pairs: list[CameraPair] = []

        while self._q_top and self._q_wrist:
            top0 = self._q_top[0]
            wrist0 = self._q_wrist[0]
            diff = top0.received_ns - wrist0.received_ns
            abs_diff = abs(diff)

            if abs_diff > self._max_skew_ns:
                if top0.received_ns < wrist0.received_ns:
                    self._q_top.popleft()
                    self._record_queue_drop(
                        top0,
                        reason="skew_exceeded",
                        detail=(
                            f"skew_ns={abs_diff} > max_skew_ns={self._max_skew_ns} "
                            f"against {CAMERA_WRIST} seq={wrist0.seq}"
                        ),
                    )
                else:
                    self._q_wrist.popleft()
                    self._record_queue_drop(
                        wrist0,
                        reason="skew_exceeded",
                        detail=(
                            f"skew_ns={abs_diff} > max_skew_ns={self._max_skew_ns} "
                            f"against {CAMERA_TOP} seq={top0.seq}"
                        ),
                    )
                continue

            if abs_diff == 0:
                self._q_top.popleft()
                self._q_wrist.popleft()
                pairs.append(self._make_pair(top0, wrist0))
                continue

            if top0.received_ns < wrist0.received_ns:
                if len(self._q_top) >= 2:
                    top1 = self._q_top[1]
                    if abs(top1.received_ns - wrist0.received_ns) < abs_diff:
                        self._q_top.popleft()
                        self._record_queue_drop(
                            top0,
                            reason="superseded",
                            detail=(
                                f"closer {CAMERA_TOP} seq={top1.seq} exists for "
                                f"{CAMERA_WRIST} seq={wrist0.seq}"
                            ),
                        )
                        continue
                    self._q_top.popleft()
                    self._q_wrist.popleft()
                    pairs.append(self._make_pair(top0, wrist0))
                    continue

                if flushing or self._is_pair_wait_timed_out(top0, wrist0):
                    self._q_top.popleft()
                    self._q_wrist.popleft()
                    pairs.append(self._make_pair(top0, wrist0))
                    continue
                break

            # Symmetric case: wrist0.received_ns < top0.received_ns
            if len(self._q_wrist) >= 2:
                wrist1 = self._q_wrist[1]
                if abs(wrist1.received_ns - top0.received_ns) < abs_diff:
                    self._q_wrist.popleft()
                    self._record_queue_drop(
                        wrist0,
                        reason="superseded",
                        detail=(
                            f"closer {CAMERA_WRIST} seq={wrist1.seq} exists for "
                            f"{CAMERA_TOP} seq={top0.seq}"
                        ),
                    )
                    continue
                self._q_top.popleft()
                self._q_wrist.popleft()
                pairs.append(self._make_pair(top0, wrist0))
                continue

            if flushing or self._is_pair_wait_timed_out(top0, wrist0):
                self._q_top.popleft()
                self._q_wrist.popleft()
                pairs.append(self._make_pair(top0, wrist0))
                continue
            break

        if flushing:
            while self._q_top:
                frame = self._q_top.popleft()
                self._record_queue_drop(
                    frame,
                    reason="flush_unpaired",
                    detail="unpaired frame discarded at flush",
                )
            while self._q_wrist:
                frame = self._q_wrist.popleft()
                self._record_queue_drop(
                    frame,
                    reason="flush_unpaired",
                    detail="unpaired frame discarded at flush",
                )
        else:
            self._expire_stale_singles()

        return pairs

    def _expire_stale_singles(self) -> None:
        if self._latest_clock_ns is None:
            return
        if self._q_top and self._q_wrist:
            return
        for queue in (self._q_top, self._q_wrist):
            while queue and (self._latest_clock_ns - queue[0].received_ns) > self._stale_timeout_ns:
                stale = queue.popleft()
                age_ns = self._latest_clock_ns - stale.received_ns
                self._record_queue_drop(
                    stale,
                    reason="stale_timeout",
                    detail=f"age_ns={age_ns} > stale_timeout_ns={self._stale_timeout_ns}",
                )

    def _enforce_buffer_limits(self, pairs: list[CameraPair]) -> None:
        for queue in (self._q_top, self._q_wrist):
            while len(queue) > self._max_buffer_size:
                if (
                    self._q_top
                    and self._q_wrist
                    and abs(self._q_top[0].received_ns - self._q_wrist[0].received_ns)
                    <= self._max_skew_ns
                ):
                    top0 = self._q_top.popleft()
                    wrist0 = self._q_wrist.popleft()
                    pairs.append(self._make_pair(top0, wrist0))
                    pairs.extend(self._try_match(flushing=False))
                    continue
                dropped = queue.popleft()
                self._record_queue_drop(
                    dropped,
                    reason="buffer_overflow",
                    detail=f"queue exceeded max_buffer_size={self._max_buffer_size}",
                )


def pair_jsonl_file(
    path: Union[str, Path],
    *,
    max_skew_ms: float = DEFAULT_MAX_SKEW_MS,
    max_buffer_size: int = DEFAULT_MAX_BUFFER_SIZE,
    stale_timeout_ms: Optional[float] = None,
) -> tuple[list[CameraPair], PairerStats]:
    """Read a local JSONL file, pair frames with ``DualCameraPairer``, and flush."""
    file_path = Path(path)
    if not file_path.exists() or not file_path.is_file():
        raise FileNotFoundError(f"JSONL file does not exist or is not a regular file: {file_path}")

    pairer = DualCameraPairer(
        max_skew_ms=max_skew_ms,
        max_buffer_size=max_buffer_size,
        stale_timeout_ms=stale_timeout_ms,
    )
    pairs: list[CameraPair] = []
    with file_path.open("r", encoding="utf-8") as handle:
        for raw_line in handle:
            if not raw_line.strip():
                continue
            pairs.extend(pairer.push_line(raw_line))
    pairs.extend(pairer.flush())
    return pairs, pairer.get_stats()
