"""Request ids and lifecycle tracking for structured K230 commands."""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Dict, List, Optional

from .k230_protocol import RpcFrame


CREATED = "CREATED"
SENT = "SENT"
STARTED = "STARTED"
RETURNED = "RETURNED"
FAILED = "FAILED"
TIMED_OUT = "TIMED_OUT"

ACTIVE_PHASES = (CREATED, SENT, STARTED, TIMED_OUT)


@dataclass
class RequestState:
    request_id: int
    label: str
    phase: str
    created_at: float
    deadline: float
    result: str = ""
    error: str = ""


@dataclass(frozen=True)
class SessionUpdate:
    kind: str
    message: str


def command_timeout(label: str) -> float:
    lowered = " ".join(str(label).lower().split())
    if lowered.startswith(("robot home", "robot rest")):
        return 320.0
    if lowered.startswith(("robot calibrate-home", "joint ")) and any(
            token in lowered for token in (
                "calibrate", "apply-home-offset", "erase-configs", "reboot")):
        return 180.0
    if lowered.startswith("vision start"):
        return 90.0
    return 20.0


def _may_actuate(label: str) -> bool:
    lowered = str(label).lower().strip()
    return lowered.startswith((
        "robot ", "movej ", "movel ", "hand ", "joint ", "tuning ",
        "emergency-stop", "vision start",
    ))


class RequestTracker:
    """Thread-safe request state used by the input and serial threads."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.rpc_available: Optional[bool] = None
        self._next_id = 1
        self._requests: Dict[int, RequestState] = {}
        self._lock = threading.Lock()

    def begin(self, label: str, timeout_s: Optional[float] = None) -> RequestState:
        with self._lock:
            request_id = self._next_id
            self._next_id += 1
            if self._next_id > 0x7FFFFFFF:
                self._next_id = 1
            now = self.clock()
            timeout = command_timeout(label) if timeout_s is None else timeout_s
            state = RequestState(
                request_id=request_id,
                label=str(label),
                phase=CREATED,
                created_at=now,
                deadline=now + max(1.0, float(timeout)),
            )
            self._requests[request_id] = state
            return state

    def cancel(self, request_id: int) -> None:
        with self._lock:
            self._requests.pop(int(request_id), None)

    def mark_sent(self, request_id: int) -> None:
        with self._lock:
            state = self._requests.get(int(request_id))
            if state is not None and state.phase == CREATED:
                state.phase = SENT

    def fail_repl_syntax(self) -> List[SessionUpdate]:
        """Release a request rejected before the RPC wrapper could start."""
        with self._lock:
            pending = [state for state in self._requests.values()
                       if state.phase == SENT]
            if len(pending) != 1:
                return []
            state = pending[0]
            state.phase = FAILED
            state.error = "K230 REPL 收到的命令不完整或语法错误"
            self._requests.pop(state.request_id)
            return [SessionUpdate(
                "ERROR", "请求#%04d 失败：%s；该动作未执行，可检查串口后重试" %
                (state.request_id, state.error))]

    def has_active(self) -> bool:
        with self._lock:
            return any(state.phase in ACTIVE_PHASES
                       for state in self._requests.values())

    def active_labels(self) -> List[str]:
        with self._lock:
            return [state.label for state in self._requests.values()
                    if state.phase in ACTIVE_PHASES]

    def expects(self, frame: RpcFrame) -> bool:
        """迟到、错标和重复回执不能触发工作台后续动作。线上的标签最多 80 字符。"""
        with self._lock:
            state = self._requests.get(frame.request_id)
            return bool(state and state.phase in (SENT, STARTED)
                        and state.label[:80] == frame.label and self.clock() < state.deadline)

    def handle(self, frame: RpcFrame) -> List[SessionUpdate]:
        if frame.phase == "HELLO":
            self.rpc_available = True
            return [SessionUpdate(
                "INFO", "结构化命令通道已就绪，协议版本=%d" %
                frame.data.get("version", 0))]
        if frame.phase == "UNAVAILABLE":
            self.rpc_available = False
            return [SessionUpdate(
                "WARNING", "K230 未安装 cli_rpc.py，暂用旧版兼容模式")]
        if frame.request_id is None:
            return [SessionUpdate("WARNING", "收到缺少请求 ID 的结构化响应")]

        with self._lock:
            state = self._requests.get(frame.request_id)
            if state is None:
                return [SessionUpdate(
                    "WARNING", "收到未知请求#%04d的响应：%s" %
                    (frame.request_id, frame.phase))]
            if state.phase == TIMED_OUT:
                return [SessionUpdate(
                    "WARNING", "忽略超时请求#%04d的迟到响应，通道仍锁定" % state.request_id)]
            if frame.phase == "STARTED":
                state.phase = STARTED
                return [SessionUpdate(
                    "INFO", "请求#%04d K230 开始处理：%s" %
                    (state.request_id, state.label))]
            if frame.phase == "RETURNED":
                state.phase = RETURNED
                state.result = str(frame.data.get("result", ""))
                # 远控常驻时，每秒都有快照。仅保留未完成的请求，避免轮询越跑越慢。
                self._requests.pop(state.request_id)
                message = "请求#%04d K230 调用已返回，结果=%s" % (
                    state.request_id, state.result or "None")
                if _may_actuate(state.label):
                    message += "；这不代表机械臂物理动作已经完成"
                return [SessionUpdate("SUCCESS", message)]
            if frame.phase == "ERROR":
                state.phase = FAILED
                self._requests.pop(state.request_id)
                error_type = str(frame.data.get("error_type", "Exception"))
                detail = str(frame.data.get("message", "未知错误"))
                state.error = "%s: %s" % (error_type, detail)
                return [SessionUpdate(
                    "ERROR", "请求#%04d 失败：%s" %
                    (state.request_id, state.error))]
        return [SessionUpdate(
            "WARNING", "请求#%04d返回未知阶段：%s" %
            (frame.request_id, frame.phase))]

    def expire(self, now: Optional[float] = None) -> List[SessionUpdate]:
        now = self.clock() if now is None else float(now)
        updates = []
        with self._lock:
            for state in self._requests.values():
                if state.phase not in (CREATED, SENT, STARTED):
                    continue
                if now < state.deadline:
                    continue
                state.phase = TIMED_OUT
                updates.append(SessionUpdate(
                    "ERROR",
                    "请求#%04d等待响应超时；K230可能仍在执行，已锁定后续命令，"
                    "请先观察机械臂并使用 repl cancel 或 reopen" %
                    state.request_id,
                ))
        return updates

    def reset(self) -> None:
        with self._lock:
            self._requests.clear()
            self.rpc_available = None

    def clear_requests(self) -> None:
        """Forget pending work after an explicit Ctrl+C cancellation."""

        with self._lock:
            self._requests.clear()

