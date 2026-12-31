"""Pure-Python dual-camera nearest-neighbor pairing on board ``sent_ns``.

Important time semantics:
- Both camera boards are clock-synchronized to the host monotonic clock so
  ``sent_ns`` shares a common monotonic timebase with host ``received_ns`` and
  joint observations.
- Pairing uses ONLY ``sent_ns`` (software nearest-neighbor pairing on board
  send time, NOT hardware trigger / shutter exposure synchronization).
- Original ``received_ns`` and ``sent_ns`` are strictly preserved; ``received_ns``
  is NEVER substituted for a missing or invalid ``sent_ns``.
- Frames missing ``sent_ns`` or with ``received_ns - sent_ns`` exceeding
  ``max_transport_latency_ms`` (default 200 ms) are never paired and have
  explicit drop reasons recorded.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Any, Optional

if __package__:
    from .camera_pair import (
        BadFrameError,
        CAMERA_TOP,
        CAMERA_WRIST,
        CameraFrame,
        CameraPair,
        DEFAULT_DROP_HISTORY_LIMIT,
        DEFAULT_MAX_BUFFER_SIZE,
        DEFAULT_MAX_SKEW_MS,
        DEFAULT_SEEN_SEQ_WINDOW,
        DropRecord,
        PairerStats,
        SENT_TIME_NOTE,
        VALID_CAMERAS,
        parse_frame_dict,
        parse_frame_line,
    )
else:
    from camera_pair import (  # type: ignore[no-redef]
        BadFrameError,
        CAMERA_TOP,
        CAMERA_WRIST,
        CameraFrame,
        CameraPair,
        DEFAULT_DROP_HISTORY_LIMIT,
        DEFAULT_MAX_BUFFER_SIZE,
        DEFAULT_MAX_SKEW_MS,
        DEFAULT_SEEN_SEQ_WINDOW,
        DropRecord,
        PairerStats,
        SENT_TIME_NOTE,
        VALID_CAMERAS,
        parse_frame_dict,
        parse_frame_line,
    )

DEFAULT_MAX_TRANSPORT_LATENCY_MS = 200.0

TIME_SOURCE_BOARD_SENT_NEAREST = "board_sent_ns_software_nearest"
PAIRING_BASIS_SENT_NS = "sent_ns"

_NS_PER_MS = 1_000_000


def _is_strict_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _validate_finite_non_negative(name: str, value: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number, got {type(value).__name__}")
    fval = float(value)
    if not math.isfinite(fval) or fval < 0.0:
        raise ValueError(f"{name} must be finite and >= 0, got {value!r}")
    return fval


@dataclass(frozen=True)
class SendTimeCameraPair(CameraPair):
    """Software-paired dual-camera frames matched by nearest board ``sent_ns``."""

    send_skew_ns: int = 0
    receive_skew_ns: int = 0
    signed_receive_skew_ns: int = 0
    pairing_basis: str = PAIRING_BASIS_SENT_NS
    committed_early: bool = False

    @property
    def send_skew_ms(self) -> float:
        return self.send_skew_ns / _NS_PER_MS

    @property
    def receive_skew_ms(self) -> float:
        return self.receive_skew_ns / _NS_PER_MS

    @property
    def mid_ns(self) -> int:
        assert self.cam_top.sent_ns is not None and self.cam_wrist.sent_ns is not None
        return (self.cam_top.sent_ns + self.cam_wrist.sent_ns) // 2

    def to_metadata_dict(self, stats: Optional[dict[str, Any]] = None) -> dict[str, Any]:
        payload: dict[str, Any] = {
            "pair_index": self.pair_index,
            "time_source": self.time_source,
            "pairing_basis": self.pairing_basis,
            "committed_early": self.committed_early,
            "hardware_synced": self.hardware_synced,
            "exposure_time_available": False,
            "sent_time_note": SENT_TIME_NOTE,
            "max_skew_ns": self.max_skew_ns,
            "max_skew_ms": self.max_skew_ns / _NS_PER_MS,
            "skew_ns": self.skew_ns,
            "skew_ms": self.skew_ms,
            "signed_skew_ns": self.signed_skew_ns,
            "signed_skew_ms": self.signed_skew_ms,
            "send_skew_ns": self.send_skew_ns,
            "send_skew_ms": self.send_skew_ms,
            "receive_skew_ns": self.receive_skew_ns,
            "receive_skew_ms": self.receive_skew_ms,
            "signed_receive_skew_ns": self.signed_receive_skew_ns,
            "mid_ns": self.mid_ns,
            "reference_received_ns": self.reference_received_ns,
            "cam_top": self.cam_top.to_metadata_dict(),
            "cam_wrist": self.cam_wrist.to_metadata_dict(),
        }
        if stats is not None:
            payload["stats"] = stats
        return payload


class _SendCameraStreamState:
    """Bounded per-camera deduplication and monotonicity tracker."""

    def __init__(self, seen_window: int) -> None:
        self._seen_window = seen_window
        self._seen_order: deque[int] = deque()
        self._seen_set: set[int] = set()
        self.last_seq: Optional[int] = None
        self.last_received_ns: Optional[int] = None
        self.last_sent_ns: Optional[int] = None

    def is_duplicate_seq(self, seq: int) -> bool:
        return seq == self.last_seq or seq in self._seen_set

    def record_accepted(
        self,
        seq: int,
        received_ns: int,
        sent_ns: Optional[int],
    ) -> None:
        self.last_seq = seq
        self.last_received_ns = received_ns
        if sent_ns is not None:
            self.last_sent_ns = sent_ns
        if seq not in self._seen_set:
            if len(self._seen_order) >= self._seen_window:
                evicted = self._seen_order.popleft()
                self._seen_set.discard(evicted)
            self._seen_order.append(seq)
            self._seen_set.add(seq)


class SendTimeCameraPairer:
    """Bounded wrist-priority nearest-top dual-camera pairer on board ``sent_ns``.

    Decision policy:
    - Each camera maintains a bounded FIFO queue (``max_buffer_size >= 2``)
      ordered by monotonic ``sent_ns`` and monotonic ``received_ns``.
    - Frames with missing ``sent_ns`` or ``received_ns - sent_ns`` exceeding
      ``max_transport_latency_ms`` (default 200 ms) are accepted on the raw
      stream for observability, never enqueued for pairing, and recorded with
      an explicit drop reason.
    - For the head wrist frame ``wrist0``, finds the nearest unused ``cam_top``
      frame within ``max_skew_ns`` (default 30 ms). If ``cam_top`` has not yet
      advanced past ``wrist0.sent_ns + best_diff``, waits boundedly for a
      potentially closer ``cam_top`` frame (resolved on arrival, timeout,
      buffer pressure, or EOF flush).
    - Optional early commit uses only the nearest available preceding frame
      after four consecutive top frames at a stable 30 Hz cadence. A future
      frame can still be closer when cadence changes. Zero disables this.
    - Retains ``cam_top`` history across ``stale_timeout_ms`` (default
      ``max_transport_latency_ms + max_skew_ms`` = 230 ms) so wrist frames
      delayed by up to 200 ms can still match their corresponding top frame.
    - Each frame is used at most once; frames strictly earlier than a matched
      top frame are discarded as ``superseded`` / ``skew_exceeded`` to preserve
      monotonic ordering.
    """

    def __init__(
        self,
        *,
        max_skew_ms: float = DEFAULT_MAX_SKEW_MS,
        max_transport_latency_ms: float = DEFAULT_MAX_TRANSPORT_LATENCY_MS,
        max_buffer_size: int = DEFAULT_MAX_BUFFER_SIZE,
        stale_timeout_ms: Optional[float] = None,
        early_skew_ms: float = 0.0,
        seen_seq_window: int = DEFAULT_SEEN_SEQ_WINDOW,
        drop_history_limit: int = DEFAULT_DROP_HISTORY_LIMIT,
    ) -> None:
        max_skew_ms = _validate_finite_non_negative("max_skew_ms", max_skew_ms)
        max_transport_latency_ms = _validate_finite_non_negative(
            "max_transport_latency_ms", max_transport_latency_ms
        )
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
            resolved_stale_ms = max_transport_latency_ms + max_skew_ms
        else:
            resolved_stale_ms = _validate_finite_non_negative("stale_timeout_ms", stale_timeout_ms)
            if resolved_stale_ms < max_skew_ms:
                raise ValueError(
                    f"stale_timeout_ms ({resolved_stale_ms}) must be >= max_skew_ms ({max_skew_ms})"
                )

        self._max_skew_ms = max_skew_ms
        self._max_skew_ns = int(round(max_skew_ms * _NS_PER_MS))
        self._max_transport_latency_ms = max_transport_latency_ms
        self._max_transport_latency_ns = int(round(max_transport_latency_ms * _NS_PER_MS))
        self._max_buffer_size = max_buffer_size
        self._stale_timeout_ms = resolved_stale_ms
        self._stale_timeout_ns = int(round(resolved_stale_ms * _NS_PER_MS))

        # Optional live mode. A short stable run is required before predicting
        # that the next 30 Hz top frame would be further away. Zero = exact mode.
        early = _validate_finite_non_negative("early_skew_ms", early_skew_ms)
        if early > 15:
            raise ValueError("early_skew_ms must be <= 15")
        self._early_ns = min(self._max_skew_ns, int(early * _NS_PER_MS))
        self._top_times: deque[int] = deque(maxlen=4)
        self._q_top: deque[CameraFrame] = deque()
        self._q_wrist: deque[CameraFrame] = deque()
        self._stream_state: dict[str, _SendCameraStreamState] = {
            CAMERA_TOP: _SendCameraStreamState(seen_seq_window),
            CAMERA_WRIST: _SendCameraStreamState(seen_seq_window),
        }

        self._latest_clock_ns: Optional[int] = None
        self._last_top_sent_ns: Optional[int] = None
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
    def max_transport_latency_ms(self) -> float:
        return self._max_transport_latency_ms

    @property
    def max_transport_latency_ns(self) -> int:
        return self._max_transport_latency_ns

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
            time_source=TIME_SOURCE_BOARD_SENT_NEAREST,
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

    def _make_pair(self, top: CameraFrame, wrist: CameraFrame, *, early: bool = False) -> SendTimeCameraPair:
        assert top.sent_ns is not None and wrist.sent_ns is not None
        signed_send_skew_ns = top.sent_ns - wrist.sent_ns
        send_skew_ns = abs(signed_send_skew_ns)
        signed_receive_skew_ns = top.received_ns - wrist.received_ns
        receive_skew_ns = abs(signed_receive_skew_ns)
        pair = SendTimeCameraPair(
            pair_index=self._next_pair_index,
            cam_top=top,
            cam_wrist=wrist,
            skew_ns=send_skew_ns,
            signed_skew_ns=signed_send_skew_ns,
            max_skew_ns=self._max_skew_ns,
            time_source=TIME_SOURCE_BOARD_SENT_NEAREST,
            hardware_synced=False,
            send_skew_ns=send_skew_ns,
            receive_skew_ns=receive_skew_ns,
            signed_receive_skew_ns=signed_receive_skew_ns,
            pairing_basis=PAIRING_BASIS_SENT_NS,
            committed_early=early,
        )
        self._next_pair_index += 1
        self._paired_count += 1
        return pair

    def push_line(self, line: str) -> list[SendTimeCameraPair]:
        """Parse a JSONL line and feed it to the pairer; bad lines are safely rejected."""
        try:
            frame = parse_frame_line(line)
        except BadFrameError as exc:
            self._total_inputs += 1
            self._record_bad_data(reason=exc.reason, detail=str(exc))
            return []
        return self.push_frame(frame)

    def push_dict(self, record: Any) -> list[SendTimeCameraPair]:
        """Validate a dict record and feed it to the pairer; bad records are safely rejected."""
        try:
            frame = parse_frame_dict(record)
        except BadFrameError as exc:
            self._total_inputs += 1
            camera = (
                record.get("name")
                if isinstance(record, dict) and isinstance(record.get("name"), str)
                else None
            )
            seq = (
                record.get("seq")
                if isinstance(record, dict) and _is_strict_int(record.get("seq"))
                else None
            )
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

    def push_frame(self, frame: CameraFrame) -> list[SendTimeCameraPair]:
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
        if frame.sent_ns is not None:
            if not _is_strict_int(frame.sent_ns) or frame.sent_ns < 0:
                self._record_bad_data(
                    reason="invalid_sent_ns",
                    detail=f"invalid sent_ns {frame.sent_ns!r} vs received_ns {frame.received_ns}",
                    camera=frame.name,
                    seq=frame.seq,
                    received_ns=frame.received_ns,
                )
                return []
            if frame.sent_ns > frame.received_ns:
                self._record_bad_data(
                    reason="sent_after_received",
                    detail=f"sent_ns ({frame.sent_ns}) cannot exceed received_ns ({frame.received_ns})",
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
        if (
            frame.sent_ns is not None
            and state.last_sent_ns is not None
            and frame.sent_ns < state.last_sent_ns
        ):
            self._record_bad_data(
                reason="non_monotonic_sent_ns",
                detail=(
                    f"sent_ns={frame.sent_ns} < "
                    f"last_sent_ns={state.last_sent_ns} on {frame.name}"
                ),
                camera=frame.name,
                seq=frame.seq,
                received_ns=frame.received_ns,
            )
            return []

        if frame.name == CAMERA_TOP and self._early_ns:
            if (state.last_seq is None or frame.seq != state.last_seq + 1
                    or frame.sent_ns is None
                    or frame.received_ns - frame.sent_ns > self._max_transport_latency_ns):
                self._top_times.clear()
            elif self._top_times and not 30_000_000 <= frame.sent_ns - self._top_times[-1] <= 37_000_000:
                self._top_times.clear()
            if frame.sent_ns is not None and frame.received_ns - frame.sent_ns <= self._max_transport_latency_ns:
                self._top_times.append(frame.sent_ns)
        state.record_accepted(frame.seq, frame.received_ns, frame.sent_ns)
        self._accepted_frames += 1
        self._accepted_by_camera[frame.name] += 1

        if self._latest_clock_ns is None or frame.received_ns > self._latest_clock_ns:
            self._latest_clock_ns = frame.received_ns
        if frame.name == CAMERA_TOP and frame.sent_ns is not None:
            self._last_top_sent_ns = frame.sent_ns

        if frame.sent_ns is None:
            self._record_queue_drop(
                frame,
                reason="missing_sent_ns",
                detail=f"missing sent_ns on {frame.name} seq={frame.seq}; cannot pair on sent_ns",
            )
            return self._try_match(flushing=False)

        transport_latency_ns = frame.received_ns - frame.sent_ns
        if transport_latency_ns > self._max_transport_latency_ns:
            self._record_queue_drop(
                frame,
                reason="transport_latency_exceeded",
                detail=(
                    f"transport_latency_ns={transport_latency_ns} > "
                    f"max_transport_latency_ns={self._max_transport_latency_ns} "
                    f"on {frame.name} seq={frame.seq}"
                ),
            )
            return self._try_match(flushing=False)

        queue = self._q_top if frame.name == CAMERA_TOP else self._q_wrist
        queue.append(frame)

        pairs = self._try_match(flushing=False)
        self._enforce_buffer_limits(pairs)
        return pairs

    def advance_time(self, now_ns: int) -> list[SendTimeCameraPair]:
        """Advance the pairer clock (in host ns) to resolve stalls/timeouts when streams pause."""
        if not _is_strict_int(now_ns) or now_ns < 0:
            raise ValueError(f"now_ns must be an integer >= 0, got {now_ns!r}")
        if self._latest_clock_ns is None or now_ns > self._latest_clock_ns:
            self._latest_clock_ns = now_ns
        return self._try_match(flushing=False)

    def flush(self) -> list[SendTimeCameraPair]:
        """Finalize any remaining buffered pairs at end-of-stream and drop unpaired frames."""
        return self._try_match(flushing=True)

    def _is_frame_stale(self, frame: CameraFrame) -> bool:
        if self._latest_clock_ns is None or frame.sent_ns is None:
            return False
        return (self._latest_clock_ns - frame.sent_ns) > self._stale_timeout_ns

    def _is_wait_timed_out(self, wrist0: CameraFrame, best_diff: int) -> bool:
        if self._latest_clock_ns is None or wrist0.sent_ns is None:
            return False
        if (self._latest_clock_ns - wrist0.sent_ns) > self._stale_timeout_ns:
            return True
        return self._latest_clock_ns > (
            wrist0.sent_ns + best_diff + self._max_transport_latency_ns
        )

    def _find_best_top_index(self, wrist0: CameraFrame) -> Optional[int]:
        assert wrist0.sent_ns is not None
        w_sent = wrist0.sent_ns
        best_idx: Optional[int] = None
        best_diff: Optional[int] = None
        for idx, top in enumerate(self._q_top):
            assert top.sent_ns is not None
            diff = abs(top.sent_ns - w_sent)
            if diff <= self._max_skew_ns:
                if best_diff is None or diff < best_diff:
                    best_idx = idx
                    best_diff = diff
            if top.sent_ns >= w_sent and (
                (best_diff is not None and (top.sent_ns - w_sent) >= best_diff)
                or (top.sent_ns - w_sent) > self._max_skew_ns
            ):
                break
        return best_idx

    def _emit_pair_for_wrist0(self, best_idx: int, *, early: bool = False) -> SendTimeCameraPair:
        wrist0 = self._q_wrist.popleft()
        assert wrist0.sent_ns is not None
        for _ in range(best_idx):
            skipped = self._q_top.popleft()
            assert skipped.sent_ns is not None
            diff = abs(skipped.sent_ns - wrist0.sent_ns)
            if diff > self._max_skew_ns:
                self._record_queue_drop(
                    skipped,
                    reason="skew_exceeded",
                    detail=(
                        f"send_skew_ns={diff} > max_skew_ns={self._max_skew_ns} "
                        f"against {CAMERA_WRIST} seq={wrist0.seq}"
                    ),
                )
            else:
                self._record_queue_drop(
                    skipped,
                    reason="superseded",
                    detail=(
                        f"closer {CAMERA_TOP} exists for "
                        f"{CAMERA_WRIST} seq={wrist0.seq}"
                    ),
                )
        top_best = self._q_top.popleft()
        return self._make_pair(top_best, wrist0, early=early)

    def _try_match(self, *, flushing: bool) -> list[SendTimeCameraPair]:
        pairs: list[SendTimeCameraPair] = []

        while self._q_wrist:
            wrist0 = self._q_wrist[0]
            assert wrist0.sent_ns is not None
            w_sent = wrist0.sent_ns

            # Discard top frames too old to ever match wrist0 or any later wrist frame.
            while self._q_top:
                top0 = self._q_top[0]
                assert top0.sent_ns is not None
                if (w_sent - top0.sent_ns) > self._max_skew_ns:
                    self._q_top.popleft()
                    self._record_queue_drop(
                        top0,
                        reason="skew_exceeded",
                        detail=(
                            f"send_skew_ns={w_sent - top0.sent_ns} > "
                            f"max_skew_ns={self._max_skew_ns} "
                            f"against {CAMERA_WRIST} seq={wrist0.seq}"
                        ),
                    )
                else:
                    break

            if not self._q_top:
                if (
                    self._last_top_sent_ns is not None
                    and (self._last_top_sent_ns - w_sent) > self._max_skew_ns
                ):
                    self._q_wrist.popleft()
                    self._record_queue_drop(
                        wrist0,
                        reason="skew_exceeded",
                        detail=(
                            f"cam_top sent_ns={self._last_top_sent_ns} already exceeds "
                            f"wrist sent_ns={w_sent} + max_skew_ns={self._max_skew_ns}"
                        ),
                    )
                    continue
                if flushing:
                    self._q_wrist.popleft()
                    self._record_queue_drop(
                        wrist0,
                        reason="flush_unpaired",
                        detail="unpaired frame discarded at flush",
                    )
                    continue
                if self._is_frame_stale(wrist0):
                    self._q_wrist.popleft()
                    assert self._latest_clock_ns is not None
                    age_ns = self._latest_clock_ns - w_sent
                    self._record_queue_drop(
                        wrist0,
                        reason="stale_timeout",
                        detail=f"age_ns={age_ns} > stale_timeout_ns={self._stale_timeout_ns}",
                    )
                    continue
                break

            top0 = self._q_top[0]
            assert top0.sent_ns is not None
            if (top0.sent_ns - w_sent) > self._max_skew_ns:
                self._q_wrist.popleft()
                self._record_queue_drop(
                    wrist0,
                    reason="skew_exceeded",
                    detail=(
                        f"send_skew_ns={top0.sent_ns - w_sent} > "
                        f"max_skew_ns={self._max_skew_ns} "
                        f"against {CAMERA_TOP} seq={top0.seq}"
                    ),
                )
                continue

            best_idx = self._find_best_top_index(wrist0)
            assert best_idx is not None
            top_best = self._q_top[best_idx]
            assert top_best.sent_ns is not None
            best_diff = abs(top_best.sent_ns - w_sent)

            is_final = (
                best_diff == 0
                or (
                    self._last_top_sent_ns is not None
                    and self._last_top_sent_ns >= (w_sent + best_diff)
                )
            )

            early = (
                not is_final and not flushing and 0 < best_diff <= self._early_ns
                and len(self._top_times) == 4 and top_best.sent_ns == self._top_times[-1]
                and top_best.sent_ns < w_sent
            )
            if is_final or early or flushing or self._is_wait_timed_out(wrist0, best_diff):
                pairs.append(self._emit_pair_for_wrist0(best_idx, early=early))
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
        else:
            self._expire_stale_singles()

        return pairs

    def _expire_stale_singles(self) -> None:
        if self._latest_clock_ns is None:
            return
        if self._q_wrist:
            return
        while self._q_top and self._is_frame_stale(self._q_top[0]):
            stale = self._q_top.popleft()
            assert stale.sent_ns is not None
            age_ns = self._latest_clock_ns - stale.sent_ns
            self._record_queue_drop(
                stale,
                reason="stale_timeout",
                detail=f"age_ns={age_ns} > stale_timeout_ns={self._stale_timeout_ns}",
            )

    def _enforce_buffer_limits(self, pairs: list[SendTimeCameraPair]) -> None:
        while len(self._q_wrist) > self._max_buffer_size:
            wrist0 = self._q_wrist[0]
            best_idx = self._find_best_top_index(wrist0)
            if best_idx is not None:
                pairs.append(self._emit_pair_for_wrist0(best_idx))
                pairs.extend(self._try_match(flushing=False))
                continue
            dropped = self._q_wrist.popleft()
            self._record_queue_drop(
                dropped,
                reason="buffer_overflow",
                detail=f"queue exceeded max_buffer_size={self._max_buffer_size}",
            )

        while len(self._q_top) > self._max_buffer_size:
            if self._q_wrist:
                wrist0 = self._q_wrist[0]
                best_idx = self._find_best_top_index(wrist0)
                if best_idx is not None:
                    pairs.append(self._emit_pair_for_wrist0(best_idx))
                    pairs.extend(self._try_match(flushing=False))
                    continue
            dropped = self._q_top.popleft()
            self._record_queue_drop(
                dropped,
                reason="buffer_overflow",
                detail=f"queue exceeded max_buffer_size={self._max_buffer_size}",
            )
