"""Bounded read-only Windows observation feed. JSONL or framed JPEG blocks."""

from __future__ import annotations

import argparse
import base64
from collections import deque
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
import inspect
import json
import math
from pathlib import Path
import sys
import threading
import time
from typing import Any

_FILE_PATH = Path(__file__).resolve()
ROOT = _FILE_PATH.parents[2] if len(_FILE_PATH.parents) > 2 else _FILE_PATH.parent

REQUIRED_PORTS = ("cam_wrist_repl", "cam_wrist_ctrl", "cam_top_ctrl", "cam_top_otg")
REQUIRED_PORTS_USB = (*REQUIRED_PORTS, "cam_wrist_otg")
DEFAULT_SECONDS = 15.0
MAX_SECONDS = 60.0
DEFAULT_JOINT_HZ = 30.0
MIN_JOINT_HZ = 20.0
MAX_JOINT_HZ = 40.0
DEFAULT_QUEUE_SIZE = 64
MAX_QUEUE_SIZE = 128
DEFAULT_FRAME_TIMEOUT_S = 3.0
DEFAULT_WRIST_SKIP = 1
VALID_WRIST_SKIPS = (1, 2, 3)
DEFAULT_WRIST_TRANSPORT = "udp"
VALID_WRIST_TRANSPORTS = ("udp", "tcp", "usb")
DEFAULT_WRIST_UDP_QUALITY = 25
VALID_WRIST_QUALITIES = (25, 30, 35, 40, 45)
_INTERVAL_WARN_NS = 200_000_000
_CLIENT_DIAG_FIELDS = ("reconnects", "coalesced", "invalid_packets", "expired")
_CLIENT_UDP_DIAG_FIELDS = (
    "udp_incomplete",
    "udp_missing",
    "udp_reordered",
    "udp_rcvbuf",
    "udp_datagrams",
    "udp_bytes",
    "udp_partial_bytes",
    "udp_one_short",
)
_STARTUP_FAILURE_CAMERAS_CANONICAL: dict[str, str] = {
    s: s for s in ("cam_top", "cam_wrist", "dual")
}
_CLIENT_STARTUP_STAGES_CANONICAL: dict[str, str] = {
    s: s
    for s in (
        "idle",
        "open",
        "identity",
        "preflight",
        "soft_refresh",
        "reverify",
        "sync",
        "raw_repl",
        "upload",
        "waiting_ready",
        "sensor_create",
        "sensor_reset",
        "media_init",
        "encoder_start",
        "sensor_run",
        "warmup",
        "first_frame",
        "streaming",
        "unknown",
    )
}
_DUAL_STARTUP_STAGES_CANONICAL: dict[str, str] = {
    "resolve_ports": "resolve_ports",
}

FLAGS_ENABLED_BIT = 0x0001
FLAGS_ACTIVE_OR_FAULT_MASK = 510  # 0x01FE (bits 1..8)
FLAGS_ALL_JOINTS_IN_POS = 0x7E00  # bits 9..14
PRECHECK_SAMPLES = 3
PRECHECK_MAX_ATTEMPTS = 12
PRECHECK_MAX_SPREAD_DEG = 0.1
RUNTIME_MAX_DRIFT_DEG = 0.25
FRESH_AGE_RTT_MAX_MS = 25.0
STALE_JOINT_TIMEOUT_S = 0.5
_TICK_MASK_32 = 0xFFFFFFFF
_TICK_HALF_32 = 0x80000000
_EPS = 1e-9


@dataclass(frozen=True)
class HardwareDeps:
    detect_ports: Callable[[], Any]
    create_hub: Callable[[], Any]
    open_usb_device: Callable[[], Any]


@dataclass
class RunStats:
    dry_run: bool = False
    error: str | None = None
    cam_top_frames: int = 0
    cam_wrist_frames: int = 0
    joint_samples: int = 0
    dropped: int = 0
    stop_error: bool = False
    elapsed_s: float = 0.0
    diagnostics: dict[str, Any] | None = None


def ensure_project_paths() -> tuple[Path, Path]:
    paths = (ROOT / "K230_Dummy_USB", ROOT / "ros2_ws" / "src" / "dummy_driver")
    for path in paths:
        s = str(path)
        if s not in sys.path:
            sys.path.insert(0, s)
    return paths


def _resolve_wrist_quality(
    wrist_transport: str,
    wrist_quality: int | None,
) -> tuple[bool, int | None]:
    if not isinstance(wrist_transport, str) or wrist_transport not in VALID_WRIST_TRANSPORTS:
        return False, None
    if wrist_quality is not None:
        if not _is_int(wrist_quality) or wrist_quality not in VALID_WRIST_QUALITIES:
            return False, None
        if wrist_transport != "udp":
            return False, None
        return True, wrist_quality
    if wrist_transport == "udp":
        return True, DEFAULT_WRIST_UDP_QUALITY
    return True, None


def _load_real_deps(
    wrist_skip: int = DEFAULT_WRIST_SKIP,
    wrist_transport: str = DEFAULT_WRIST_TRANSPORT,
    wrist_quality: int | None = None,
) -> HardwareDeps:
    if not isinstance(wrist_transport, str) or wrist_transport not in VALID_WRIST_TRANSPORTS:
        raise ValueError(f"invalid wrist_transport: {wrist_transport}")

    ok, resolved_quality = _resolve_wrist_quality(wrist_transport, wrist_quality)
    if not ok:
        raise ValueError("invalid wrist_quality for wrist_transport")

    ensure_project_paths()
    from dummy_driver.ref_native import usb_device

    if wrist_transport == "usb":
        from tools.imitation.dual_usb import DualUsbHub
        from tools.imitation.usb_roles import detect_dual_ports

        def _create_usb_hub(
            wrist_skip: int = wrist_skip,
        ) -> Any:
            return DualUsbHub(wrist_skip=wrist_skip, log=lambda _: None)

        return HardwareDeps(
            detect_ports=detect_dual_ports,
            create_hub=_create_usb_hub,
            open_usb_device=usb_device,
        )

    from tools.imitation.cameras import DualCameraHub
    from tools.imitation.config import detect_hardware_ports

    def _create_hub(
        wrist_skip: int = wrist_skip,
        wrist_transport: str = wrist_transport,
        wrist_quality: int | None = resolved_quality,
    ) -> Any:
        if wrist_transport == "udp":
            return DualCameraHub(
                skip=1,
                wrist_skip=wrist_skip,
                wrist_udp=True,
                wrist_quality=wrist_quality,
                log=lambda _: None,
            )
        return DualCameraHub(skip=1, wrist_skip=wrist_skip, log=lambda _: None)

    return HardwareDeps(
        detect_ports=detect_hardware_ports,
        create_hub=_create_hub,
        open_usb_device=usb_device,
    )


def _invoke_create_hub(
    create_hub: Callable[..., Any],
    wrist_skip: int,
    wrist_transport: str = DEFAULT_WRIST_TRANSPORT,
) -> Any:
    try:
        sig = inspect.signature(create_hub)
    except (TypeError, ValueError):
        return create_hub()
    params = list(sig.parameters.values())
    if not params:
        return create_hub()
    if any(p.kind == inspect.Parameter.VAR_KEYWORD for p in params):
        return create_hub(wrist_skip=wrist_skip, wrist_transport=wrist_transport)
    kwargs: dict[str, Any] = {}
    if "wrist_skip" in sig.parameters:
        kwargs["wrist_skip"] = wrist_skip
    if "wrist_transport" in sig.parameters:
        kwargs["wrist_transport"] = wrist_transport
    if kwargs:
        return create_hub(**kwargs)
    if any(
        p.kind in (inspect.Parameter.POSITIONAL_ONLY, inspect.Parameter.POSITIONAL_OR_KEYWORD, inspect.Parameter.VAR_POSITIONAL)
        for p in params
    ):
        return create_hub(wrist_skip)
    return create_hub()


def _stop_hub(hub: Any) -> None:
    stop_fn = hub.stop
    try:
        sig = inspect.signature(stop_fn)
    except (TypeError, ValueError):
        stop_fn(stop_wrist_board=True)
        return
    params = sig.parameters
    if "stop_wrist_board" in params or any(
        p.kind == inspect.Parameter.VAR_KEYWORD for p in params.values()
    ):
        stop_fn(stop_wrist_board=True)
    else:
        stop_fn()


def _safe_metric_value(value: Any) -> int | float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, int):
        return value
    if isinstance(value, float) and math.isfinite(value):
        return value
    return None


def _safe_startup_failure(hub: Any) -> dict[str, str] | None:
    if hub is None:
        return None
    try:
        raw = getattr(hub, "startup_failure", None)
    except Exception:
        return None
    if not isinstance(raw, Mapping):
        return None
    try:
        raw_camera = raw.get("camera")
        raw_stage = raw.get("stage")
    except Exception:
        return None
    if type(raw_camera) is not str or type(raw_stage) is not str:
        return None
    camera = _STARTUP_FAILURE_CAMERAS_CANONICAL.get(raw_camera)
    if camera is None:
        return None
    if camera == "dual":
        stage = _DUAL_STARTUP_STAGES_CANONICAL.get(raw_stage)
    else:
        stage = _CLIENT_STARTUP_STAGES_CANONICAL.get(raw_stage)
    if stage is None:
        return None
    return {"camera": camera, "stage": stage}


def _percentile(sorted_vals: list[float], pct: float) -> float | None:
    if not sorted_vals:
        return None
    idx = (len(sorted_vals) - 1) * pct / 100.0
    lo = math.floor(idx)
    hi = math.ceil(idx)
    val = sorted_vals[lo] + (sorted_vals[hi] - sorted_vals[lo]) * (idx - lo)
    return round(val, 3)


@dataclass
class _CameraDiagTracker:
    count: int = 0
    total_bytes: int = 0
    prev_seq: int | None = None
    missed_seq: int = 0
    recovered_from_history: int = 0
    prev_received_ns: int | None = None
    max_interval_ns: int | None = None
    intervals_over_200ms: int = 0
    valid_sent_count: int = 0
    latencies_ms: list[float] = field(default_factory=list)
    client_counters: dict[str, int | float | None] | None = None

    def record(self, seq: int, received_ns: int, sent_ns: int | None, jpeg_len: int) -> None:
        self.count += 1
        self.total_bytes += jpeg_len
        if self.prev_seq is not None and seq > self.prev_seq + 1:
            self.missed_seq += seq - self.prev_seq - 1
        self.prev_seq = seq
        if self.prev_received_ns is not None:
            dt_ns = received_ns - self.prev_received_ns
            if dt_ns >= 0:
                if self.max_interval_ns is None or dt_ns > self.max_interval_ns:
                    self.max_interval_ns = dt_ns
                if dt_ns > _INTERVAL_WARN_NS:
                    self.intervals_over_200ms += 1
        self.prev_received_ns = received_ns
        if sent_ns is not None:
            self.valid_sent_count += 1
            self.latencies_ms.append((received_ns - sent_ns) / 1_000_000.0)

    def capture_client(self, client: Any) -> None:
        if client is None:
            self.client_counters = {k: None for k in _CLIENT_DIAG_FIELDS}
            return
        counters = {
            k: _safe_metric_value(getattr(client, k, None))
            for k in _CLIENT_DIAG_FIELDS
        }
        for k in _CLIENT_UDP_DIAG_FIELDS:
            if hasattr(client, k):
                val = _safe_metric_value(getattr(client, k, None))
                if val is not None:
                    counters[k] = val
        self.client_counters = counters

    def to_dict(self, loop_elapsed_s: float) -> dict[str, Any]:
        sorted_lat = sorted(self.latencies_ms)
        return {
            "actual_fps": round(self.count / loop_elapsed_s, 3) if (self.count > 0 and loop_elapsed_s > 0.0) else 0.0,
            "avg_bytes": round(self.total_bytes / self.count, 1) if self.count > 0 else None,
            "max_interval_ms": round(self.max_interval_ns / 1_000_000.0, 3) if self.max_interval_ns is not None else None,
            "intervals_over_200ms": self.intervals_over_200ms,
            "latency_ms": {
                "p50": _percentile(sorted_lat, 50.0),
                "p95": _percentile(sorted_lat, 95.0),
                "max": round(sorted_lat[-1], 3) if sorted_lat else None,
            },
            "valid_sent_ratio": round(self.valid_sent_count / self.count, 4) if self.count > 0 else None,
            "missed_seq": self.missed_seq,
            "recovered_from_history": self.recovered_from_history,
            "client": (
                self.client_counters
                if self.client_counters is not None
                else {k: None for k in _CLIENT_DIAG_FIELDS}
            ),
        }


def validate_hardware_ports(
    ports: Any,
    wrist_transport: str = DEFAULT_WRIST_TRANSPORT,
) -> bool:
    if ports is None:
        return False
    if not isinstance(wrist_transport, str) or wrist_transport not in VALID_WRIST_TRANSPORTS:
        return False
    required = REQUIRED_PORTS_USB if wrist_transport == "usb" else REQUIRED_PORTS
    seen: set[str] = set()
    for key in required:
        val = ports.get(key) if isinstance(ports, Mapping) else getattr(ports, key, None)
        if isinstance(val, (list, tuple, set)):
            if len(val) != 1:
                return False
            val = next(iter(val))
        if val is None or isinstance(val, bool):
            return False
        device = getattr(val, "device", val)
        if not isinstance(device, str):
            return False
        norm = device.strip().upper()
        if not norm or norm in seen:
            return False
        seen.add(norm)
    return True


def _is_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _extract_joints(snap: Any) -> tuple[int, int, int, list[float], int, int | None] | None:
    flags = getattr(snap, "flags", None)
    state = getattr(snap, "state", None)
    fault = getattr(snap, "fault", None)
    age_ms = getattr(snap, "age_ms", None)
    raw_q = getattr(snap, "q", None)
    tick = getattr(snap, "tick", None)
    if not (_is_int(flags) and _is_int(state) and _is_int(fault)):
        return None
    if tick is not None and not _is_int(tick):
        return None
    if isinstance(age_ms, bool) or not isinstance(age_ms, (int, float)) or not math.isfinite(age_ms):
        return None
    if _is_int(age_ms):
        age_ms_int = age_ms
    elif age_ms < 0:
        age_ms_int = math.floor(age_ms)
    else:
        age_ms_int = math.ceil(age_ms)
    try:
        q_list = [float(v) for v in raw_q]
    except (TypeError, ValueError):
        return None
    if len(q_list) != 6 or not all(math.isfinite(v) for v in q_list):
        return None
    return flags, state, fault, q_list, age_ms_int, (tick & _TICK_MASK_32 if tick is not None else None)


def _is_valid_rtt(rtt_ms: Any) -> bool:
    return not isinstance(rtt_ms, bool) and isinstance(rtt_ms, (int, float)) and math.isfinite(rtt_ms)


def _tick_advanced(prev_tick: int | None, curr_tick: int | None) -> bool:
    if prev_tick is None or curr_tick is None:
        return True
    delta = (curr_tick - prev_tick) & _TICK_MASK_32
    return 0 < delta < _TICK_HALF_32


def _is_fresh_feedback(age_ms: int, rtt_ms: float, prev_tick: int | None, curr_tick: int | None) -> bool:
    if age_ms < 0 or rtt_ms < 0.0 or (age_ms + rtt_ms) >= FRESH_AGE_RTT_MAX_MS:
        return False
    return _tick_advanced(prev_tick, curr_tick)


def _check_snapshot_policy(
    flags: int,
    state: int,
    fault: int,
    *,
    observe_stationary_enabled: bool,
    expected_enabled: bool | None = None,
) -> str | None:
    if fault != 0:
        return "arm_fault"
    if state != 0:
        return "arm_not_idle"
    if (flags & FLAGS_ACTIVE_OR_FAULT_MASK) != 0:
        return "arm_active"
    enabled = bool(flags & FLAGS_ENABLED_BIT)
    if expected_enabled is not None and enabled != expected_enabled:
        return "arm_enable_changed"
    if enabled:
        if not observe_stationary_enabled:
            return "arm_enabled_rejected"
        if (flags & FLAGS_ALL_JOINTS_IN_POS) != FLAGS_ALL_JOINTS_IN_POS:
            return "arm_not_settled"
    return None


class BoundedJsonlWriter:
    """Async single-writer with bounded drop-oldest queue so slow consumers never stall producers."""

    def __init__(self, stream: Any, maxlen: int = DEFAULT_QUEUE_SIZE, *, binary: bool = False) -> None:
        self._wire = None
        if binary:
            ensure_project_paths()
            from dummy_driver import live_wire
            self._wire = live_wire
        self._stream = stream
        self._maxlen = min(MAX_QUEUE_SIZE, max(1, int(maxlen)))
        self._buf: deque[str | bytes] = deque()
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._closed = False
        self._abort = False
        self.broken = False
        self.dropped = 0
        self.written = 0
        self._thread = threading.Thread(target=self._run, name="live-feed-writer", daemon=True)
        self._thread.start()

    def enqueue(self, record: Mapping[str, Any]) -> bool:
        if self._wire:
            meta = dict(record)
            jpeg = meta.pop("jpeg_bytes", b"")
            line = self._wire.encode_block(meta, jpeg)
        else:
            line = json.dumps(record, separators=(",", ":"), ensure_ascii=True) + "\n"
        with self._cond:
            if self.broken or self._closed or self._abort:
                return False
            if len(self._buf) >= self._maxlen:
                self._buf.popleft()
                self.dropped += 1
            self._buf.append(line)
            self._cond.notify()
            return True

    def _run(self) -> None:
        while True:
            with self._cond:
                while not self._buf and not self._closed and not self._abort:
                    self._cond.wait(timeout=0.05)
                if self._abort:
                    self._buf.clear()
                    return
                finished = not self._buf and self._closed
                if finished and not self._wire:
                    return
                line = self._wire.END if finished else self._buf.popleft()
            try:
                if self._wire:
                    # An unbuffered pipe can return a short write; never splice records.
                    remaining = memoryview(line)
                    while remaining:
                        n = self._stream.write(remaining)
                        if not n or n < 0:
                            raise BrokenPipeError("incomplete observation block")
                        remaining = remaining[n:]
                else:
                    self._stream.write(line)
                self._stream.flush()
            except (BrokenPipeError, OSError, ValueError):
                with self._cond:
                    self.broken = True
                    self._buf.clear()
                return
            if finished:
                return
            with self._cond:
                self.written += 1

    def close(self, *, drain: bool = True, timeout: float = 1.0) -> None:
        with self._cond:
            if drain:
                self._closed = True
            else:
                self._abort = True
                self._buf.clear()
            self._cond.notify_all()
        self._thread.join(timeout=timeout)
        if self._thread.is_alive():
            with self._cond:
                self._abort = True
                self.dropped += len(self._buf)
                self._buf.clear()
                self.broken = True
                self._cond.notify_all()
            self._thread.join(timeout=0.2)


def _format_camera_record(cam_name: str, frame: Any, *, binary: bool = False) -> tuple[int, dict[str, Any]] | None:
    seq = getattr(frame, "seq", None)
    received_ns = getattr(frame, "received_ns", None)
    sent_ns = getattr(frame, "sent_ns", None)
    jpeg = getattr(frame, "jpeg", None)
    if not _is_int(seq) or not _is_int(received_ns) or received_ns <= 0:
        return None
    if sent_ns is not None and not _is_int(sent_ns):
        return None
    if not isinstance(jpeg, (bytes, bytearray, memoryview)) or len(jpeg) == 0:
        return None
    if sent_ns is not None and (sent_ns <= 0 or sent_ns > received_ns):
        sent_ns = None
    record = {
        "name": cam_name,
        "seq": seq,
        "received_ns": received_ns,
        "sent_ns": sent_ns,
    }
    if binary:
        record["jpeg_bytes"] = bytes(jpeg)
    else:
        record["jpeg_b64"] = base64.b64encode(bytes(jpeg)).decode("ascii")
    return seq, record


def _recent_usb_gap_frame(client: Any, newest: Any, diag: _CameraDiagTracker, now_ns: int) -> Any:
    """Recover just one skipped, still fresh frame from this same USB reader.

    The USB thread increments seq *after* decoding each frame. If the main
    loop misses a poll, latest() can jump even though both originals are
    still in the reader's short history. Never wait or replay an old batch.
    """
    if diag.prev_seq is None or diag.prev_received_ns is None or newest.seq != diag.prev_seq + 2:
        return None
    get_history = getattr(client, "history", None)
    if not callable(get_history):
        return None
    try:
        history = get_history()
    except (OSError, RuntimeError):
        return None
    # Match by object identity to avoid crossing a reconnect or a stale history.
    for idx, current in enumerate(history):
        if current is not newest or idx < 2:
            continue
        last, item = history[idx - 2], history[idx - 1]
        if (last.seq != diag.prev_seq or last.received_ns != diag.prev_received_ns
                or item.seq != diag.prev_seq + 1 or item.name != newest.name):
            return None
        if not all(_is_int(x) for x in (last.sent_ns, item.sent_ns, newest.sent_ns,
                                         item.received_ns, newest.received_ns)):
            return None
        if (last.sent_ns < item.sent_ns < newest.sent_ns <= newest.received_ns
                and last.received_ns < item.received_ns < newest.received_ns
                and item.sent_ns <= item.received_ns
                and 0 <= now_ns - item.sent_ns <= 50_000_000):
            return item
        return None
    return None


def _precheck_arm(
    dev: Any,
    *,
    observe_stationary_enabled: bool,
    period_s: float,
    sleep_fn: Callable[[float], None],
) -> tuple[str | None, bool, list[float], int | None]:
    try:
        if dev.power() != 0:
            return "arm_not_awake", False, [], None
    except Exception:
        return "arm_read_failed", False, [], None

    all_q: list[list[float]] = []
    fresh_samples: list[list[float]] = []
    initial_enabled: bool | None = None
    prev_tick: int | None = None
    for idx in range(PRECHECK_MAX_ATTEMPTS):
        if idx > 0:
            sleep_fn(period_s)
        try:
            if dev.power() != 0:
                return "arm_not_awake", False, [], None
            snap = dev.snapshot()
            rtt_ms = getattr(dev, "rtt_ms", None)
        except Exception:
            return "arm_read_failed", False, [], None
        parsed = _extract_joints(snap)
        if parsed is None or not _is_valid_rtt(rtt_ms):
            return "arm_read_failed", False, [], None
        flags, state, fault, q_list, age_ms, tick = parsed
        err = _check_snapshot_policy(
            flags,
            state,
            fault,
            observe_stationary_enabled=observe_stationary_enabled,
            expected_enabled=initial_enabled,
        )
        if err is not None:
            return err, False, [], None
        if initial_enabled is None:
            initial_enabled = bool(flags & FLAGS_ENABLED_BIT)

        all_q.append(q_list)
        for axis in range(6):
            vals = [s[axis] for s in all_q]
            if max(vals) - min(vals) > PRECHECK_MAX_SPREAD_DEG + _EPS:
                return "arm_unstable", False, [], None

        is_fresh = _is_fresh_feedback(age_ms, float(rtt_ms), prev_tick, tick)
        if tick is not None and (prev_tick is None or _tick_advanced(prev_tick, tick)):
            prev_tick = tick
        if is_fresh:
            fresh_samples.append(q_list)
            if len(fresh_samples) >= PRECHECK_SAMPLES:
                return None, bool(initial_enabled), fresh_samples[0], prev_tick
        else:
            fresh_samples.clear()

    return "arm_stale_feedback", False, [], None


def _recheck_arm_post_start(
    dev: Any,
    *,
    observe_stationary_enabled: bool,
    initial_enabled: bool,
    initial_q: list[float],
    prev_tick: int | None,
) -> tuple[str | None, int | None]:
    try:
        if dev.power() != 0:
            return "arm_not_awake", prev_tick
        snap = dev.snapshot()
        rtt_ms = getattr(dev, "rtt_ms", None)
    except Exception:
        return "arm_read_failed", prev_tick
    parsed = _extract_joints(snap)
    if parsed is None or not _is_valid_rtt(rtt_ms):
        return "arm_read_failed", prev_tick
    flags, state, fault, q_list, age_ms, tick = parsed
    err = _check_snapshot_policy(
        flags,
        state,
        fault,
        observe_stationary_enabled=observe_stationary_enabled,
        expected_enabled=initial_enabled,
    )
    if err is not None:
        return err, prev_tick
    if any(abs(q_list[i] - initial_q[i]) > RUNTIME_MAX_DRIFT_DEG + _EPS for i in range(6)):
        return "arm_motion_detected", prev_tick
    if not _is_fresh_feedback(age_ms, float(rtt_ms), prev_tick, tick):
        return "arm_stale_feedback", prev_tick
    next_tick = tick if tick is not None else prev_tick
    return None, next_tick


def _emit_summary(stderr: Any, stats: RunStats) -> None:
    payload: dict[str, Any] = {
        "status": "ok" if stats.error is None else "error",
        "error": stats.error or "none",
        "dry_run": stats.dry_run,
        "cam_top_frames": stats.cam_top_frames,
        "cam_wrist_frames": stats.cam_wrist_frames,
        "joint_samples": stats.joint_samples,
        "dropped": stats.dropped,
        "stop_error": stats.stop_error,
        "elapsed_s": round(stats.elapsed_s, 3),
    }
    if stats.diagnostics is not None:
        payload["diagnostics"] = stats.diagnostics
    try:
        stderr.write(json.dumps(payload, separators=(",", ":"), ensure_ascii=True) + "\n")
        stderr.flush()
    except OSError:
        pass


def run_live_feed(
    *,
    seconds: float = DEFAULT_SECONDS,
    joint_hz: float = DEFAULT_JOINT_HZ,
    observe_stationary_enabled: bool = False,
    queue_size: int = DEFAULT_QUEUE_SIZE,
    frame_timeout_s: float = DEFAULT_FRAME_TIMEOUT_S,
    wrist_skip: int = DEFAULT_WRIST_SKIP,
    wrist_transport: str = DEFAULT_WRIST_TRANSPORT,
    wrist_quality: int | None = None,
    wire_format: str = "json",
    deps: HardwareDeps | None = None,
    stdout: Any = None,
    stderr: Any = None,
    clock_ns: Callable[[], int] = time.perf_counter_ns,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> RunStats:
    binary = wire_format == "binary"
    out_stream = stdout if stdout is not None else (sys.stdout.buffer if binary else sys.stdout)
    err_stream = sys.stderr if stderr is None else stderr
    stats = RunStats()
    t0_ns = clock_ns()

    quality_ok, resolved_wrist_quality = (
        _resolve_wrist_quality(wrist_transport, wrist_quality)
        if isinstance(wrist_transport, str) and wrist_transport in VALID_WRIST_TRANSPORTS
        else (False, None)
    )

    if (
        not math.isfinite(seconds)
        or seconds <= 0.0
        or seconds > MAX_SECONDS
        or not math.isfinite(joint_hz)
        or joint_hz < MIN_JOINT_HZ
        or joint_hz > MAX_JOINT_HZ
        or not _is_int(queue_size)
        or queue_size < 1
        or queue_size > MAX_QUEUE_SIZE
        or not math.isfinite(frame_timeout_s)
        or frame_timeout_s <= 0.0
        or not _is_int(wrist_skip)
        or wrist_skip not in VALID_WRIST_SKIPS
        or not isinstance(wrist_transport, str)
        or wrist_transport not in VALID_WRIST_TRANSPORTS
        or wire_format not in ("json", "binary")
        or not quality_ok
    ):
        stats.error = "invalid_args"
        _emit_summary(err_stream, stats)
        return stats

    if deps is None:
        if wrist_transport == "usb" and sys.platform == "win32":
            try:
                ros2_ws = str(ROOT / "ros2_ws")
                if ros2_ws not in sys.path:
                    sys.path.insert(0, ros2_ws)
                from idle_300.cdc_health import probe_cdc_ports

                report = probe_cdc_ports()
                cdc_ok = bool(report.ok)
                cdc_error = None if cdc_ok else report.safe_error_detail()
            except Exception:
                stats.error = "cdc_check_failed"
                stats.elapsed_s = max(0.0, (clock_ns() - t0_ns) / 1e9)
                _emit_summary(err_stream, stats)
                return stats
            if not cdc_ok:
                stats.error = "cdc_check_failed"
                stats.diagnostics = {"cdc_error": cdc_error}
                stats.elapsed_s = max(0.0, (clock_ns() - t0_ns) / 1e9)
                _emit_summary(err_stream, stats)
                return stats

        try:
            deps = _load_real_deps(
                wrist_skip=wrist_skip,
                wrist_transport=wrist_transport,
                wrist_quality=resolved_wrist_quality,
            )
        except Exception:
            stats.error = "driver_import_failed"
            stats.elapsed_s = max(0.0, (clock_ns() - t0_ns) / 1e9)
            _emit_summary(err_stream, stats)
            return stats

    try:
        ports = deps.detect_ports()
    except Exception:
        stats.error = "port_check_failed"
        stats.elapsed_s = max(0.0, (clock_ns() - t0_ns) / 1e9)
        _emit_summary(err_stream, stats)
        return stats

    if not validate_hardware_ports(ports, wrist_transport=wrist_transport):
        stats.error = "port_check_failed"
        stats.elapsed_s = max(0.0, (clock_ns() - t0_ns) / 1e9)
        _emit_summary(err_stream, stats)
        return stats

    joint_period_s = 1.0 / joint_hz
    joint_period_ns = int(round(1_000_000_000 / joint_hz))
    duration_ns = int(round(seconds * 1_000_000_000))
    frame_timeout_ns = int(round(frame_timeout_s * 1_000_000_000))
    stale_joint_timeout_ns = int(round(STALE_JOINT_TIMEOUT_S * 1_000_000_000))
    poll_step_s = min(0.005, joint_period_s * 0.5)

    try:
        dev_ctx = deps.open_usb_device()
    except Exception:
        stats.error = "device_open_failed"
        stats.elapsed_s = max(0.0, (clock_ns() - t0_ns) / 1e9)
        _emit_summary(err_stream, stats)
        return stats

    try:
        with dev_ctx as dev:
            err, initial_enabled, initial_q, last_tick = _precheck_arm(
                dev,
                observe_stationary_enabled=observe_stationary_enabled,
                period_s=joint_period_s,
                sleep_fn=sleep_fn,
            )
            if err is not None:
                stats.error = err
            else:
                hub: Any = None
                writer: BoundedJsonlWriter | None = None
                diag_trackers = {
                    "cam_top": _CameraDiagTracker(),
                    "cam_wrist": _CameraDiagTracker(),
                }
                loop_start_ns: int | None = None
                loop_end_ns: int | None = None
                try:
                    hub = _invoke_create_hub(deps.create_hub, wrist_skip, wrist_transport)
                except Exception:
                    stats.error = "camera_start_failed"

                if hub is not None:
                    top_client: Any = None
                    wrist_client: Any = None
                    try:
                        try:
                            hub.start()
                        except Exception:
                            stats.error = "camera_start_failed"

                        top_client = getattr(hub, "top_client", None)
                        wrist_client = getattr(hub, "wrist_client", None)
                        if stats.error is None and (top_client is None or wrist_client is None):
                            stats.error = "camera_start_failed"

                        if stats.error is None:
                            post_err, last_tick = _recheck_arm_post_start(
                                dev,
                                observe_stationary_enabled=observe_stationary_enabled,
                                initial_enabled=initial_enabled,
                                initial_q=initial_q,
                                prev_tick=last_tick,
                            )
                            if post_err is not None:
                                stats.error = post_err

                        if stats.error is None:
                            writer = BoundedJsonlWriter(out_stream, maxlen=queue_size, binary=binary)
                            loop_start_ns = clock_ns()
                            deadline_ns = loop_start_ns + duration_ns
                            next_joint_ns = loop_start_ns
                            last_fresh_joint_ns = loop_start_ns
                            last_frame_ns = {"cam_top": loop_start_ns, "cam_wrist": loop_start_ns}
                            last_seq: dict[str, int | None] = {"cam_top": None, "cam_wrist": None}
                            joint_seq = 0
                            clients = (("cam_top", top_client), ("cam_wrist", wrist_client))

                            while True:
                                now_ns = clock_ns()
                                if now_ns >= deadline_ns:
                                    break
                                if writer.broken:
                                    stats.error = "stdout_broken"
                                    break

                                for cam_name, client in clients:
                                    try:
                                        frame = client.latest()
                                    except Exception:
                                        stats.error = "camera_read_failed"
                                        break
                                    if frame is not None:
                                        seq = getattr(frame, "seq", None)
                                        if not _is_int(seq):
                                            stats.error = "camera_invalid_frame"
                                            break
                                        prev_seq = last_seq[cam_name]
                                        if prev_seq is None or seq > prev_seq:
                                            older = None
                                            if binary and wrist_transport == "usb":
                                                older = _recent_usb_gap_frame(
                                                    client, frame, diag_trackers[cam_name], now_ns
                                                )
                                            for candidate in ((older, frame) if older is not None else (frame,)):
                                                formatted = _format_camera_record(cam_name, candidate, binary=binary)
                                                if formatted is None:
                                                    stats.error = "camera_invalid_frame"
                                                    break
                                                new_seq, rec = formatted
                                                last_seq[cam_name] = new_seq
                                                last_frame_ns[cam_name] = now_ns
                                                diag_trackers[cam_name].record(
                                                    new_seq,
                                                    rec["received_ns"],
                                                    rec["sent_ns"],
                                                    len(getattr(candidate, "jpeg")),
                                                )
                                                if not writer.enqueue(rec):
                                                    stats.error = "stdout_broken"
                                                    break
                                                if cam_name == "cam_top":
                                                    stats.cam_top_frames += 1
                                                else:
                                                    stats.cam_wrist_frames += 1
                                                if candidate is older:
                                                    diag_trackers[cam_name].recovered_from_history += 1
                                            if stats.error is not None:
                                                break
                                    if now_ns - last_frame_ns[cam_name] > frame_timeout_ns:
                                        stats.error = "camera_no_frame"
                                        break

                                if stats.error is not None:
                                    break

                                if now_ns >= next_joint_ns:
                                    try:
                                        snap = dev.snapshot()
                                        rtt_ms = getattr(dev, "rtt_ms", None)
                                        recv_ns = clock_ns()
                                    except Exception:
                                        stats.error = "arm_read_failed"
                                        break
                                    parsed = _extract_joints(snap)
                                    if parsed is None or not _is_valid_rtt(rtt_ms):
                                        stats.error = "arm_read_failed"
                                        break
                                    flags, state, fault, q_list, age_ms, tick = parsed
                                    err = _check_snapshot_policy(
                                        flags,
                                        state,
                                        fault,
                                        observe_stationary_enabled=observe_stationary_enabled,
                                        expected_enabled=initial_enabled,
                                    )
                                    if err is not None:
                                        stats.error = err
                                        break
                                    if any(
                                        abs(q_list[i] - initial_q[i]) > RUNTIME_MAX_DRIFT_DEG + _EPS
                                        for i in range(6)
                                    ):
                                        stats.error = "arm_motion_detected"
                                        break

                                    is_fresh = _is_fresh_feedback(age_ms, float(rtt_ms), last_tick, tick)
                                    if tick is not None and (last_tick is None or _tick_advanced(last_tick, tick)):
                                        last_tick = tick
                                    joint_seq += 1
                                    if is_fresh:
                                        last_fresh_joint_ns = recv_ns
                                        rec = {
                                            "name": "joints",
                                            "seq": joint_seq,
                                            "received_ns": recv_ns,
                                            "q_deg": q_list,
                                            "age_ms": age_ms,
                                            "rtt_ms": float(rtt_ms),
                                            "enabled": bool(flags & FLAGS_ENABLED_BIT),
                                            "state": state,
                                            "fault": fault,
                                        }
                                        if not writer.enqueue(rec):
                                            stats.error = "stdout_broken"
                                            break
                                        stats.joint_samples += 1
                                    elif (recv_ns - last_fresh_joint_ns) > stale_joint_timeout_ns:
                                        stats.error = "arm_stale_feedback"
                                        break
                                    next_joint_ns += joint_period_ns
                                    if next_joint_ns <= now_ns:
                                        next_joint_ns = now_ns + joint_period_ns

                                after_ns = clock_ns()
                                remain_s = (deadline_ns - after_ns) / 1e9
                                if remain_s <= 0.0:
                                    break
                                if after_ns < next_joint_ns:
                                    step_s = min(poll_step_s, remain_s, (next_joint_ns - after_ns) / 1e9)
                                    if step_s > 0.0:
                                        sleep_fn(step_s)

                            loop_end_ns = clock_ns()
                            if stats.error is None and (
                                stats.cam_top_frames == 0 or stats.cam_wrist_frames == 0
                            ):
                                stats.error = "camera_no_frame"
                    except KeyboardInterrupt:
                        stats.error = "interrupted"
                    finally:
                        if loop_start_ns is not None and loop_end_ns is None:
                            loop_end_ns = clock_ns()
                        if writer is not None:
                            writer.close(drain=(stats.error is None), timeout=1.0)
                            if writer.broken and stats.error is None:
                                stats.error = "stdout_broken"
                            stats.dropped = writer.dropped
                        diag_trackers["cam_top"].capture_client(top_client)
                        diag_trackers["cam_wrist"].capture_client(wrist_client)
                        loop_elapsed_s = (
                            max(0.0, (loop_end_ns - loop_start_ns) / 1e9)
                            if (loop_start_ns is not None and loop_end_ns is not None)
                            else 0.0
                        )
                        diagnostics: dict[str, Any] = {
                            "wire_format": wire_format,
                            "wrist_skip": wrist_skip,
                            "wrist_transport": wrist_transport,
                            "wrist_quality": resolved_wrist_quality,
                            "cam_top": diag_trackers["cam_top"].to_dict(loop_elapsed_s),
                            "cam_wrist": diag_trackers["cam_wrist"].to_dict(loop_elapsed_s),
                        }
                        if wrist_transport == "usb" and stats.error == "camera_start_failed":
                            startup_failure = _safe_startup_failure(hub)
                            if startup_failure is not None:
                                diagnostics["startup_failure"] = startup_failure
                        stats.diagnostics = diagnostics
                        try:
                            _stop_hub(hub)
                        except Exception:
                            stats.stop_error = True
                            if stats.error is None:
                                stats.error = "camera_stop_failed"
    except KeyboardInterrupt:
        stats.error = "interrupted"
    except Exception:
        if stats.error is None:
            stats.error = "device_open_failed"

    stats.elapsed_s = max(0.0, (clock_ns() - t0_ns) / 1e9)
    _emit_summary(err_stream, stats)
    return stats


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Read-only camera and joint feed. JSONL by default or bounded binary blocks."
    )
    parser.add_argument(
        "--live",
        action="store_true",
        help="Explicitly enable live hardware read-only capture (default performs no hardware I/O).",
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=DEFAULT_SECONDS,
        help="Capture duration in seconds (0 < seconds <= 60, default 15).",
    )
    parser.add_argument(
        "--joint-hz",
        type=float,
        default=DEFAULT_JOINT_HZ,
        help="Joint snapshot polling rate in Hz (20..40, default 30).",
    )
    parser.add_argument(
        "--observe-stationary-enabled",
        action="store_true",
        help="Allow read-only observation of an already-enabled stationary arm with all 6 axes in position.",
    )
    parser.add_argument(
        "--queue-size",
        type=int,
        default=DEFAULT_QUEUE_SIZE,
        help="Bounded stdout writer queue size (1..128, default 64; drops oldest when full).",
    )
    parser.add_argument(
        "--wrist-skip",
        type=int,
        default=DEFAULT_WRIST_SKIP,
        help="Wrist camera frame skip factor (1, 2, or 3; default 1 for full frame rate).",
    )
    parser.add_argument(
        "--wrist-transport",
        choices=VALID_WRIST_TRANSPORTS,
        default=DEFAULT_WRIST_TRANSPORT,
        help="Wrist camera transport mode (udp, tcp, or usb; default udp; usb requires dual USB OTG ports with no WiFi fallback).",
    )
    parser.add_argument(
        "--wrist-quality",
        type=int,
        default=None,
        help="Wrist camera JPEG quality for UDP mode only (25, 30, 35, 40, or 45; default 25 for UDP; disallowed for TCP and USB).",
    )
    parser.add_argument("--wire-format", choices=("json", "binary"), default="json",
                        help="Keep JSONL for standalone pipelines. Binary is for the matching ROS receiver.")
    return parser


def main(
    argv: list[str] | None = None,
    *,
    deps: HardwareDeps | None = None,
    stdout: Any = None,
    stderr: Any = None,
    clock_ns: Callable[[], int] = time.perf_counter_ns,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> int:
    args = build_parser().parse_args(argv)
    err_stream = sys.stderr if stderr is None else stderr
    if args.wrist_transport == "usb" and args.wrist_quality is not None:
        _emit_summary(err_stream, RunStats(error="invalid_args"))
        return 1
    if not args.live:
        _emit_summary(err_stream, RunStats(dry_run=True))
        return 0
    stats = run_live_feed(
        seconds=args.seconds,
        joint_hz=args.joint_hz,
        observe_stationary_enabled=args.observe_stationary_enabled,
        queue_size=args.queue_size,
        wrist_skip=args.wrist_skip,
        wrist_transport=args.wrist_transport,
        wrist_quality=args.wrist_quality,
        wire_format=args.wire_format,
        deps=deps,
        stdout=stdout,
        stderr=stderr,
        clock_ns=clock_ns,
        sleep_fn=sleep_fn,
    )
    return 0 if stats.error is None else 1


if __name__ == "__main__":
    raise SystemExit(main())
