"""Simulation-only low-jitter local pacing supervisor for Dummy REF.

This module decouples the local 20ms control loop in ``ref_motion.run`` from
cross-system ROS/SSH ACK latency without relaxing any safety threshold:
- Allowed ONLY in ``simulate`` mode (never touches USB or live hardware).
- Requires synchronous initial confirmation (index=0) before motion starts.
- Keeps at most one ROS feedback request in flight (bounded, no backlog, no replay).
- Coalesces intermediate control ticks into a single latest-sample slot and throttles
  feedback cadence while binding supervision liveness strictly to real matching ACKs
  within ``MAX_GAP`` (120ms).
- Avoids idle short-slice polling: sleeps on a condition variable bounded by the
  next feedback cadence or ``MAX_GAP`` deadline, waking immediately on sample arrival,
  inbox arrival (when supported by ``Peer``), finalize, or close.
- Rejects early, unsolicited, duplicate, out-of-order, malformed, or late ACKs.
- Ensures ``finalize()`` drains any in-flight ACK and flushes any unsent final frame
  before reporting completion so a last-frame cancel or fault can never become a fake ok.
- Records real monotonic ``timing_trace`` data (steps, control gaps, USB RTT when
  available, feedback sends, matching ACKs, anomalies, and terminal errors) for
  root-cause attribution on both success and failure.
"""
import math
from pathlib import Path
import queue
import sys
import threading
import time

HERE = Path(__file__).resolve().parent
DRIVER_SRC = HERE.parent / "src" / "dummy_driver"
if str(DRIVER_SRC) not in sys.path:
    sys.path.insert(0, str(DRIVER_SRC))

from dummy_driver.ref_motion import MAX_GAP, PERIOD, Cancelled
from dummy_driver.ref_native import RefError

DEFAULT_FEEDBACK_PERIOD = 0.040
MAX_FEEDBACK_PERIOD = MAX_GAP / 2.0
INITIAL_ACK_TIMEOUT = 0.8
POLL_SLICE = 0.005


class PacedSupervisor:
    """Asynchronous, bounded, simulation-only ROS feedback & cancel supervisor."""

    def __init__(
        self,
        peer,
        *,
        mode="simulate",
        feedback_period=DEFAULT_FEEDBACK_PERIOD,
        max_gap=MAX_GAP,
        initial_timeout=INITIAL_ACK_TIMEOUT,
        clock=time.perf_counter,
        poll_slice=POLL_SLICE,
        unit=None,
    ):
        if mode != "simulate":
            raise RefError("低抖动本地定时模式仅允许 simulate，禁止接入实机")
        if not (0.0 < max_gap <= MAX_GAP):
            raise ValueError(f"监督静默阈值必须在 (0, {MAX_GAP}] 秒内，禁止放宽 120ms 限制")
        if not (0.0 <= feedback_period <= max_gap / 2.0):
            raise ValueError("反馈合并周期必须在 [0, max_gap/2] 秒内")
        if initial_timeout <= 0.0 or poll_slice <= 0.0:
            raise ValueError("超时或轮询时间片必须为正数")

        self._peer = peer
        self._unit = unit
        self._mode = mode
        self._max_gap = float(max_gap)
        self._feedback_period = float(feedback_period)
        self._initial_timeout = float(initial_timeout)
        self._clock = clock
        self._poll_slice = float(poll_slice)
        self._has_inbox_hook = (
            hasattr(peer, "inbox")
            and callable(getattr(peer.inbox, "get_nowait", None))
            and callable(getattr(peer, "set_inbox_callback", None))
        )

        self._lock = threading.Lock()
        self._cv = threading.Condition(self._lock)
        self._stop = threading.Event()
        self._worker = None

        self._started = False
        self._finalized = False
        self._closed = False
        self._flushing = False
        self._flush_verified = False

        self._next_seq = 0
        self._inflight_seq = None
        self._inflight_step = None
        self._inflight_sent_at = None
        self._inflight_entry = None
        self._last_sent_at = None
        self._last_ack_time = None
        self._last_acked_seq = -1
        self._last_acked_step = -1
        self._last_sent_step = -1
        self._last_seen_step = -1
        self._latest_sample = None

        self._terminal_exc = None
        self._terminal_error_info = None
        self._discarded_late_ack = None

        # Telemetry
        self._last_step_ts = None
        self.step_gaps_ms = []
        self.ack_latencies_ms = []
        self.control_steps = 0
        self.feedbacks_sent = 0
        self.feedbacks_acked = 0
        self.coalesced_steps = 0
        self.max_ack_silence_ms = 0.0

        # Timing trace for jitter / failure attribution
        self._trace_origin = None
        self._last_before_step_ts = None
        self._last_before_step_rel_ms = None
        self._step_trace = []
        self._feedback_trace = []
        self._anomalies = []

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    @property
    def discarded_late_ack(self):
        with self._lock:
            return self._discarded_late_ack

    @property
    def worker_alive(self):
        worker = self._worker
        return worker is not None and worker.is_alive()

    def _peer_dead(self):
        proc = getattr(self._peer, "proc", None)
        return proc is not None and proc.poll() is not None

    def _wake_from_inbox(self):
        with self._lock:
            self._cv.notify_all()

    def _rel_ms_locked(self, now):
        if now is None:
            return None
        if self._trace_origin is None:
            self._trace_origin = now
        return round((now - self._trace_origin) * 1000.0, 3)

    def _read_usb_rtt_ms(self, frame=None):
        raw = getattr(self._unit, "rtt_ms", None) if self._unit is not None else None
        if raw is None and frame is not None:
            raw = getattr(frame, "rtt_ms", None)
        if type(raw) in (int, float) and math.isfinite(raw):
            return round(float(raw), 3)
        return None

    def _record_silence_locked(self, now):
        silence = now - self._last_ack_time
        silence_ms = silence * 1000.0
        if silence_ms > self.max_ack_silence_ms:
            self.max_ack_silence_ms = silence_ms
        return silence

    def _record_anomaly_locked(self, now, expected_seq, received, reason):
        if isinstance(received, dict):
            safe_received = dict(received)
        elif isinstance(received, (list, str, int, float, bool)) or received is None:
            safe_received = received
        else:
            safe_received = repr(received)
        self._anomalies.append(
            {
                "t_rel_ms": self._rel_ms_locked(now),
                "expected_seq": expected_seq,
                "received": safe_received,
                "reason": reason,
            }
        )

    def _latch_error_locked(self, exc, now=None):
        if self._terminal_exc is None:
            self._terminal_exc = exc
            ts = self._clock() if now is None else now
            self._terminal_error_info = {
                "type": type(exc).__name__,
                "message": str(exc),
                "t_rel_ms": self._rel_ms_locked(ts),
            }
            if self._inflight_entry is not None and self._inflight_entry["status"] == "pending":
                self._inflight_entry["status"] = (
                    "timeout" if isinstance(exc, TimeoutError) else "aborted"
                )
        self._stop.set()
        self._cv.notify_all()

    def _poll_inbox_locked(self):
        try:
            item = self._peer.inbox.get_nowait()
        except queue.Empty:
            return False, None
        return True, item

    def _check_idle_inbox_locked(self, now):
        """Instant non-blocking check for unsolicited ACK or EOF when idle on inbox-hook peers."""
        if not self._has_inbox_hook or self._inflight_seq is not None:
            return
        has_item, item = self._poll_inbox_locked()
        if not has_item:
            return
        if item is None:
            exc = EOFError("ROS 通道已断开或响应无效")
            self._latch_error_locked(exc, now=now)
            raise exc
        self._record_anomaly_locked(now, None, item, "unsolicited_ack")
        exc = RefError("收到未预期或重复的 ROS 确认")
        self._latch_error_locked(exc, now=now)
        raise exc

    def _prepare_send_locked(self, now):
        sample = self._latest_sample
        self._latest_sample = None
        seq = self._next_seq
        self._next_seq += 1
        self._inflight_seq = seq
        self._inflight_step = sample[0]
        self._inflight_sent_at = now
        self._last_sent_at = now
        self._last_sent_step = sample[0]
        self.feedbacks_sent += 1
        entry = {
            "seq": seq,
            "step": sample[0],
            "sent_rel_ms": self._rel_ms_locked(now),
            "ack_rel_ms": None,
            "ack_rtt_ms": None,
            "ack_index": None,
            "ack_kind": None,
            "status": "pending",
        }
        self._feedback_trace.append(entry)
        self._inflight_entry = entry
        return (seq, sample)

    def _validate_ack_locked(self, answer, expected_seq, now):
        entry = self._inflight_entry
        if not isinstance(answer, dict):
            if entry is not None:
                entry["status"] = "invalid"
            self._record_anomaly_locked(now, expected_seq, repr(answer), "invalid_format")
            self._latch_error_locked(RefError("ROS 确认格式无效"), now=now)
            return False
        if self._last_ack_time is not None:
            silence = self._record_silence_locked(now)
            if silence >= self._max_gap:
                if answer.get("kind") in ("next", "cancel") and self._discarded_late_ack is None:
                    self._discarded_late_ack = answer.get("index")
                if entry is not None:
                    entry["status"] = "late"
                self._record_anomaly_locked(now, expected_seq, dict(answer), "late_ack")
                self._latch_error_locked(TimeoutError("ROS 进程没有按时确认"), now=now)
                return False
        if type(answer.get("index")) is not int:
            if entry is not None:
                entry["status"] = "mismatch"
            self._record_anomaly_locked(now, expected_seq, dict(answer), "invalid_index_type")
            self._latch_error_locked(RefError("ROS 确认顺序不符"), now=now)
            return False
        if answer == {"kind": "cancel", "index": expected_seq}:
            if entry is not None:
                entry["ack_rel_ms"] = self._rel_ms_locked(now)
                if self._inflight_sent_at is not None:
                    entry["ack_rtt_ms"] = round((now - self._inflight_sent_at) * 1000.0, 3)
                entry["ack_index"] = expected_seq
                entry["ack_kind"] = "cancel"
                entry["status"] = "cancelled"
            self._inflight_seq = None
            self._inflight_step = None
            self._inflight_sent_at = None
            self._inflight_entry = None
            self._latch_error_locked(Cancelled(), now=now)
            return False
        if answer != {"kind": "next", "index": expected_seq}:
            if entry is not None:
                entry["status"] = "mismatch"
            self._record_anomaly_locked(now, expected_seq, dict(answer), "order_or_kind_mismatch")
            self._latch_error_locked(RefError("ROS 确认顺序不符"), now=now)
            return False
        rtt_ms = (
            (now - self._inflight_sent_at) * 1000.0
            if self._inflight_sent_at is not None
            else None
        )
        if expected_seq > 0 and rtt_ms is not None:
            self.ack_latencies_ms.append(rtt_ms)
        if entry is not None:
            entry["ack_rel_ms"] = self._rel_ms_locked(now)
            entry["ack_rtt_ms"] = round(rtt_ms, 3) if rtt_ms is not None else None
            entry["ack_index"] = expected_seq
            entry["ack_kind"] = "next"
            entry["status"] = "acked"
        self._last_ack_time = now
        self._last_acked_seq = expected_seq
        self._last_acked_step = self._inflight_step
        self._inflight_seq = None
        self._inflight_step = None
        self._inflight_sent_at = None
        self._inflight_entry = None
        self.feedbacks_acked += 1
        self._cv.notify_all()
        return True

    def check_active(self):
        """Pre-step liveness check for ``ref_motion.run`` before sending a command."""
        with self._lock:
            if self._terminal_exc is not None:
                raise self._terminal_exc
            if not self._started or self._closed or self._flushing or self._stop.is_set():
                raise RefError("监督会话未完成初始确认或已停止")
            if self._peer_dead():
                exc = EOFError("ROS 进程已结束")
                self._latch_error_locked(exc)
                raise exc
            now = self._clock()
            self._check_idle_inbox_locked(now)
            silence = self._record_silence_locked(now)
            if silence >= self._max_gap:
                exc = TimeoutError("ROS 进程没有按时确认")
                self._latch_error_locked(exc, now=now)
                raise exc
            self._last_before_step_ts = now
            self._last_before_step_rel_ms = self._rel_ms_locked(now)

    def ack(self, index, elapsed, frame, target):
        """Callback for ``ref_motion.run``.

        ``index == 0`` performs a synchronous pre-start barrier with ROS.
        ``index >= 1`` checks supervision health/silence without blocking on I/O,
        merges the latest sample into the bounded 1-slot buffer, and wakes the worker
        only when it can act on the update.
        """
        if index == 0:
            with self._lock:
                if self._started or self._closed or self._next_seq != 0:
                    raise RefError("监督会话已使用，禁止重复启动")
                if self._terminal_exc is not None:
                    raise self._terminal_exc
                if self._peer_dead():
                    exc = EOFError("ROS 进程已结束")
                    self._latch_error_locked(exc)
                    raise exc
                now = self._clock()
                self._trace_origin = now
                self._inflight_seq = 0
                self._inflight_step = 0
                self._inflight_sent_at = now
                self._next_seq = 1
                self._last_sent_step = 0
                self.feedbacks_sent += 1
                entry = {
                    "seq": 0,
                    "step": 0,
                    "sent_rel_ms": 0.0,
                    "ack_rel_ms": None,
                    "ack_rtt_ms": None,
                    "ack_index": None,
                    "ack_kind": None,
                    "status": "pending",
                }
                self._feedback_trace.append(entry)
                self._inflight_entry = entry
            try:
                self._peer.send(
                    kind="feedback",
                    index=0,
                    elapsed=float(elapsed),
                    actual=list(frame.q),
                    target=list(target),
                )
                answer = self._peer.recv(self._initial_timeout)
            except BaseException as exc:
                err_now = self._clock()
                with self._lock:
                    self._inflight_seq = None
                    self._inflight_step = None
                    self._inflight_sent_at = None
                    self._latch_error_locked(exc, now=err_now)
                    self._inflight_entry = None
                raise
            now = self._clock()
            with self._lock:
                if not self._validate_ack_locked(answer, 0, now):
                    raise self._terminal_exc
                self._last_seen_step = 0
                self._started = True
                if self._has_inbox_hook:
                    self._peer.set_inbox_callback(self._wake_from_inbox)
                self._worker = threading.Thread(
                    target=self._worker_loop,
                    name="dummy-paced-supervisor",
                    daemon=True,
                )
                self._worker.start()
            return

        with self._lock:
            if not self._started or self._closed or self._flushing:
                raise RefError("监督会话未完成初始确认或已关闭")
            if self._terminal_exc is not None:
                raise self._terminal_exc
            if index != self._last_seen_step + 1:
                exc = RefError("控制步序号不连续")
                self._latch_error_locked(exc)
                raise exc
            if self._peer_dead():
                exc = EOFError("ROS 进程已结束")
                self._latch_error_locked(exc)
                raise exc
            now = self._clock()
            self._check_idle_inbox_locked(now)
            silence = self._record_silence_locked(now)
            if silence >= self._max_gap:
                exc = TimeoutError("ROS 进程没有按时确认")
                self._latch_error_locked(exc, now=now)
                raise exc
            gap_ms = None
            if self._last_step_ts is not None:
                gap_ms = (now - self._last_step_ts) * 1000.0
                self.step_gaps_ms.append(gap_ms)
            self._last_step_ts = now
            before_ts = self._last_before_step_ts
            before_rel = self._last_before_step_rel_ms
            self._last_before_step_ts = None
            step_exec_ms = (
                round((now - before_ts) * 1000.0, 3) if before_ts is not None else None
            )
            self._step_trace.append(
                {
                    "step": index,
                    "t_rel_ms": self._rel_ms_locked(now),
                    "gap_ms": round(gap_ms, 3) if gap_ms is not None else None,
                    "usb_rtt_ms": self._read_usb_rtt_ms(frame),
                    "elapsed_ms": round(float(elapsed) * 1000.0, 3),
                    "before_step_rel_ms": before_rel,
                    "step_exec_ms": step_exec_ms,
                }
            )
            self._last_seen_step = index
            self.control_steps += 1
            had_no_sample = self._latest_sample is None
            if not had_no_sample:
                self.coalesced_steps += 1
            self._latest_sample = (index, float(elapsed), tuple(frame.q), tuple(target))
            if self._inflight_seq is None and (
                had_no_sample
                or self._flushing
                or self._last_sent_at is None
                or (now - self._last_sent_at) >= self._feedback_period
            ):
                self._cv.notify_all()

    def _probe_unsolicited_generic(self):
        """Non-blocking probe before send/finalize on peers without an inbox hook."""
        try:
            answer = self._peer.recv(0.0)
        except TimeoutError:
            return True
        except BaseException as exc:
            now = self._clock()
            with self._lock:
                self._latch_error_locked(exc, now=now)
            return False
        now = self._clock()
        with self._lock:
            if self._stop.is_set() or self._terminal_exc is not None:
                return False
            self._record_anomaly_locked(now, None, answer, "unsolicited_ack")
            self._latch_error_locked(RefError("收到未预期或重复的 ROS 确认"), now=now)
            return False

    def _worker_loop_inbox(self):
        while not self._stop.is_set():
            to_send = None
            with self._lock:
                if self._stop.is_set() or self._terminal_exc is not None:
                    return
                if self._peer_dead():
                    self._latch_error_locked(EOFError("ROS 进程已结束"))
                    return

                has_item, item = self._poll_inbox_locked()
                if has_item:
                    now = self._clock()
                    if item is None:
                        self._latch_error_locked(EOFError("ROS 通道已断开或响应无效"), now=now)
                        return
                    if self._inflight_seq is None:
                        self._record_anomaly_locked(now, None, item, "unsolicited_ack")
                        self._latch_error_locked(RefError("收到未预期或重复的 ROS 确认"), now=now)
                        return
                    if not self._validate_ack_locked(item, self._inflight_seq, now):
                        return
                    continue

                now = self._clock()
                silence = self._record_silence_locked(now)
                remaining = self._max_gap - silence
                if remaining <= 0.0:
                    self._latch_error_locked(TimeoutError("ROS 进程没有按时确认"), now=now)
                    return

                if self._inflight_seq is not None:
                    self._cv.wait(timeout=remaining)
                    continue

                if self._latest_sample is not None:
                    since_send = (
                        self._feedback_period
                        if self._last_sent_at is None
                        else (now - self._last_sent_at)
                    )
                    if self._flushing or since_send >= self._feedback_period:
                        to_send = self._prepare_send_locked(now)
                    else:
                        wait_time = min(self._feedback_period - since_send, remaining)
                        self._cv.wait(timeout=wait_time)
                        continue
                elif self._flushing:
                    if self._last_acked_step != self._last_seen_step:
                        self._latch_error_locked(RefError("末帧确认状态不一致"), now=now)
                        return
                    self._flush_verified = True
                    self._cv.notify_all()
                    while not self._stop.is_set():
                        self._cv.wait()
                    return
                else:
                    self._cv.wait(timeout=remaining)
                    continue

            if to_send is not None:
                seq, (_step_idx, elapsed, actual_q, target_q) = to_send
                self._peer.send(
                    kind="feedback",
                    index=seq,
                    elapsed=elapsed,
                    actual=list(actual_q),
                    target=list(target_q),
                )

    def _worker_loop_generic(self):
        while not self._stop.is_set():
            want_send = False
            check_finalize = False
            awaiting_seq = None
            recv_timeout = None

            with self._lock:
                if self._stop.is_set() or self._terminal_exc is not None:
                    return
                if self._peer_dead():
                    self._latch_error_locked(EOFError("ROS 进程已结束"))
                    return
                now = self._clock()
                silence = self._record_silence_locked(now)
                remaining = self._max_gap - silence
                if remaining <= 0.0:
                    self._latch_error_locked(TimeoutError("ROS 进程没有按时确认"), now=now)
                    return

                if self._inflight_seq is not None:
                    awaiting_seq = self._inflight_seq
                    recv_timeout = remaining
                elif self._latest_sample is not None:
                    since_send = (
                        self._feedback_period
                        if self._last_sent_at is None
                        else (now - self._last_sent_at)
                    )
                    if self._flushing or since_send >= self._feedback_period:
                        want_send = True
                    else:
                        wait_time = min(self._feedback_period - since_send, remaining)
                        self._cv.wait(timeout=wait_time)
                        continue
                elif self._flushing:
                    check_finalize = True
                else:
                    self._cv.wait(timeout=remaining)
                    continue

            if want_send:
                if not self._probe_unsolicited_generic():
                    return
                with self._lock:
                    if self._stop.is_set() or self._terminal_exc is not None:
                        return
                    if self._peer_dead():
                        self._latch_error_locked(EOFError("ROS 进程已结束"))
                        return
                    now = self._clock()
                    silence = self._record_silence_locked(now)
                    if silence >= self._max_gap:
                        self._latch_error_locked(TimeoutError("ROS 进程没有按时确认"), now=now)
                        return
                    if self._inflight_seq is not None or self._latest_sample is None:
                        continue
                    to_send = self._prepare_send_locked(now)
                seq, (_step_idx, elapsed, actual_q, target_q) = to_send
                self._peer.send(
                    kind="feedback",
                    index=seq,
                    elapsed=elapsed,
                    actual=list(actual_q),
                    target=list(target_q),
                )
                continue

            if check_finalize:
                if not self._probe_unsolicited_generic():
                    return
                with self._lock:
                    if self._stop.is_set() or self._terminal_exc is not None:
                        return
                    if self._inflight_seq is not None or self._latest_sample is not None:
                        continue
                    now = self._clock()
                    if self._last_acked_step != self._last_seen_step:
                        self._latch_error_locked(RefError("末帧确认状态不一致"), now=now)
                        return
                    self._flush_verified = True
                    self._cv.notify_all()
                    while not self._stop.is_set():
                        self._cv.wait()
                    return

            try:
                answer = self._peer.recv(recv_timeout)
            except TimeoutError:
                continue

            now = self._clock()
            with self._lock:
                if self._stop.is_set() or self._terminal_exc is not None:
                    if (
                        isinstance(answer, dict)
                        and answer.get("kind") in ("next", "cancel")
                        and self._discarded_late_ack is None
                    ):
                        self._discarded_late_ack = answer.get("index")
                        self._record_anomaly_locked(
                            now, awaiting_seq, dict(answer), "late_ack_after_stop"
                        )
                    return
                if not self._validate_ack_locked(answer, awaiting_seq, now):
                    return

    def _worker_loop(self):
        try:
            if self._has_inbox_hook:
                self._worker_loop_inbox()
            else:
                self._worker_loop_generic()
        except BaseException as exc:
            now = self._clock()
            with self._lock:
                self._inflight_seq = None
                self._inflight_step = None
                self._inflight_sent_at = None
                self._latch_error_locked(exc, now=now)
                self._inflight_entry = None
        finally:
            with self._lock:
                self._cv.notify_all()

    def finalize(self):
        """Drain any in-flight ACK and flush the final unsent control frame.

        Must be invoked after ``ref_motion.run`` completes and before reporting
        ``status="ok"`` so last-frame cancel, timeout, or channel errors are never lost.
        """
        with self._lock:
            if self._terminal_exc is not None:
                raise self._terminal_exc
            if not self._started:
                raise RefError("监督会话未完成初始确认")
            if self._closed:
                raise RefError("监督会话已关闭")
            if self._finalized:
                return
            self._flushing = True
            self._cv.notify_all()
            while True:
                if self._terminal_exc is not None:
                    raise self._terminal_exc
                if self._peer_dead():
                    exc = EOFError("ROS 进程已结束")
                    self._latch_error_locked(exc)
                    raise exc
                if self._flush_verified:
                    self._finalized = True
                    return
                if self._worker is not None and not self._worker.is_alive():
                    if self._terminal_exc is not None:
                        raise self._terminal_exc
                    exc = RefError("监督线程异常退出")
                    self._latch_error_locked(exc)
                    raise exc
                now = self._clock()
                silence = self._record_silence_locked(now)
                remaining = self._max_gap - silence
                if remaining <= 0.0:
                    exc = TimeoutError("ROS 进程没有按时确认")
                    self._latch_error_locked(exc, now=now)
                    raise exc
                self._cv.wait(timeout=remaining)

    def close(self, timeout=2.0):
        """Stop and join the background worker thread. Idempotent."""
        with self._lock:
            self._closed = True
            self._stop.set()
            self._cv.notify_all()
            worker = self._worker
        try:
            if worker is not None and worker is not threading.current_thread():
                worker.join(timeout=timeout)
                if worker.is_alive():
                    raise RuntimeError("异步监督线程未能在超时内回收")
        finally:
            if self._has_inbox_hook:
                try:
                    self._peer.set_inbox_callback(None)
                except Exception:
                    pass

    def metrics(self):
        with self._lock:
            gaps = sorted(self.step_gaps_ms)
            lats = sorted(self.ack_latencies_ms)
            info = dict(
                paced=True,
                period_ms=round(PERIOD * 1000.0, 3),
                feedback_period_ms=round(self._feedback_period * 1000.0, 3),
                max_gap_limit_ms=round(self._max_gap * 1000.0, 3),
                control_steps=self.control_steps,
                feedbacks_sent=self.feedbacks_sent,
                feedbacks_acked=self.feedbacks_acked,
                coalesced_steps=self.coalesced_steps,
                last_sent_step=self._last_sent_step,
                last_acked_step=self._last_acked_step,
                max_ack_silence_ms=round(self.max_ack_silence_ms, 3),
            )
            if gaps:
                info.update(
                    step_gap_median_ms=round(gaps[len(gaps) // 2], 3),
                    step_gap_p95_ms=round(gaps[min(len(gaps) - 1, int(len(gaps) * 0.95))], 3),
                    step_gap_max_ms=round(gaps[-1], 3),
                )
            if lats:
                info.update(
                    ack_median_ms=round(lats[len(lats) // 2], 3),
                    ack_max_ms=round(lats[-1], 3),
                )
            return info

    def timing_trace(self):
        """Return real local-clock trace for jitter and failure attribution."""
        with self._lock:
            return {
                "clock": getattr(self._clock, "__name__", type(self._clock).__name__),
                "steps": [dict(item) for item in self._step_trace],
                "feedbacks": [dict(item) for item in self._feedback_trace],
                "anomalies": [dict(item) for item in self._anomalies],
                "last_before_step_rel_ms": self._last_before_step_rel_ms,
                "terminal_error": (
                    dict(self._terminal_error_info)
                    if self._terminal_error_info is not None
                    else None
                ),
            }
