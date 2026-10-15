"""工作台唯一的 K230 串口链路：遥测轮询、命令门控和独占任务。

所有写命令都经过原 CLI 的 ``CommandParser``、``RequestTracker`` 和 K230 端的
双重运动授权；本模块只在此之上增加三条门控：

* 同一时刻只有一个未完成 RPC。用户命令最多等待一次遥测请求结束，
  遥测轮询在有用户命令排队时让路。
* 运动类命令要求实体关节反馈新鲜（``FRESH_S`` 以内）。
* 抓取等独占任务运行时暂停遥测和自动重连，任务结束后交还串口。

遥测只读：关节角 + 运动授权状态（约 4 Hz），夹爪/视觉状态（约 0.2 Hz）。
"""

from __future__ import annotations

import ast
import contextlib
import ctypes
import math
import threading
import time
from collections import deque
from dataclasses import dataclass, replace
from typing import Callable, Optional, Sequence

from cli.command import (CLEAR, CONTROL, DEMO, EMPTY, EXIT, GRASP, GRASP6D, HELP,
                         INVALID, REOPEN, SEND, CommandParser, help_text)
from cli.command_registry import COMMAND_SPECS
from cli.command_spec import (RISK_CONTROL, RISK_EMERGENCY, RISK_MAINTENANCE,
                              RISK_MOTION, RISK_READ)
from cli.main import DummyCli
from canmv.dummy_interface import JOINT_LIMITS_DEG


TELEMETRY_LABEL = "telemetry"
DEVICE_POLL_LABEL = "device-poll"
TELEMETRY_PAYLOAD = (
    "import dummy_controller as dc; "
    "(dc.joint_angles(), dc.get_controller().authorization_status(False)['motion_armed'])")
DEVICE_POLL_PAYLOAD = (
    "import local_gripper as grip; "
    "(grip.status()['state'], "
    "__import__('vision_service').get_service().status(False)['state'])")
POLL_INTERVAL_S = 0.25        # 运动中或刚发过命令：约 4 Hz
IDLE_POLL_INTERVAL_S = 0.8    # 静止 3 s 后降频，减少对 K230 Fibre 总线的占用
MOTION_HOLD_S = 3.0
DEVICE_POLL_INTERVAL_S = 5.0
RECONNECT_INTERVAL_S = 3.0
FRESH_S = 1.5        # 运动命令要求的反馈新鲜度
STALE_S = 4.0        # 超过即不再显示为“实际”姿态
CHANNEL_WAIT_S = 2.0
HANDSHAKE_TIMEOUT_S = 3.0
HANDSHAKE_RETRIES = 3
_LEVEL_SYMBOLS = (("✖", "error"), ("[X]", "error"), ("⚠", "warning"),
                  ("[!]", "warning"), ("✓", "success"), ("[OK]", "success"))


def command_risk(source: str) -> str:
    """按 CLI 命令注册表查风险等级；未知命令按最高的维护级处理。"""

    words = source.strip().split()
    best, best_literals = None, -1
    for spec in COMMAND_SPECS:
        required = [token for token in spec.tokens if not token.optional]
        if not (len(required) <= len(words) and
                (len(words) <= len(spec.tokens) or spec.tokens[-1].argument)):
            continue
        if all(token.matches(word) for token, word in zip(spec.tokens, words)):
            literals = sum(1 for token in spec.tokens if not token.argument)
            if literals > best_literals:
                best, best_literals = spec, literals
    return best.risk if best is not None else RISK_MAINTENANCE


def moves_arm(source: str) -> bool:
    """会让机械臂关节产生位移、因而要求实时反馈的命令。"""

    words = source.lower().split()
    if not words:
        return False
    if words[0] in ("movej", "move-j", "movel", "move-l"):
        return True
    if words[0] == "robot" and len(words) >= 2:
        return words[1] in ("home", "homing", "rest", "resting")
    if words[0] == "joint" and len(words) >= 3:
        return words[2] in ("position", "position-time", "velocity", "current")
    return False


def classify_level(text: str) -> str:
    for symbol, level in _LEVEL_SYMBOLS:
        if symbol in text:
            return level
    return "info"


@dataclass(frozen=True)
class LogEntry:
    seq: int
    time: float
    level: str
    text: str


@dataclass(frozen=True)
class CommandResult:
    seq: int
    time: float
    label: str
    ok: bool
    message: str


@dataclass(frozen=True)
class TaskState:
    title: str
    stages: tuple
    current: Optional[str]
    completed: tuple
    running: bool
    outcome: Optional[str]      # completed / aborted / cancelled
    message: str
    started_at: float
    finished_at: Optional[float]
    # 异常发生时所在的阶段（None = 尚未进入任何阶段）。auto_grasp 出错后还会进入
    # “停止视觉/保存记录”等收尾阶段，不能用结束时的 current 判断失败位置。
    failed_stage: Optional[str] = None
    failure_recorded: bool = False


@dataclass(frozen=True)
class Snapshot:
    port: str
    connected: bool
    rpc_ready: bool
    dummy_online: Optional[bool]
    angles_deg: Optional[tuple]       # 新鲜度在 STALE_S 以内才给出
    angles_age_s: Optional[float]
    angles_source: str                # telemetry / task
    feedback_fresh: bool
    motion_armed: Optional[bool]
    gripper_state: Optional[str]
    vision_state: Optional[str]
    channel_busy: bool
    busy_label: str
    task: Optional[TaskState]
    last_error: str
    telemetry_hz: Optional[float]


class LogBuffer:
    """非 TTY 文本流：接收 DummyCli/TaskLogger 渲染好的行，按序号保存。"""

    encoding = "utf-8"

    def __init__(self, maxlen=600, clock=time.time):
        self._lock = threading.Lock()
        self._partial = ""
        self._seq = 0
        self._entries = deque(maxlen=maxlen)
        self._clock = clock

    def isatty(self):
        return False

    def flush(self):
        pass

    def write(self, value):
        with self._lock:
            self._partial += str(value).replace("\r", "")
            while "\n" in self._partial:
                line, self._partial = self._partial.split("\n", 1)
                if line.strip():
                    self._append_locked(line)
        return len(str(value))

    def add(self, text, level=None):
        with self._lock:
            self._append_locked(str(text), level)

    def _append_locked(self, text, level=None):
        # 串口缺失时每次重连都会报同一句错误：30 s 内的连续重复只记一次。
        if (self._entries and self._entries[-1].text == text and
                self._clock() - self._entries[-1].time < 30.0):
            return
        self._seq += 1
        self._entries.append(LogEntry(self._seq, self._clock(),
                                      level or classify_level(text), text))

    def since(self, after: int):
        with self._lock:
            return [entry for entry in self._entries if entry.seq > after]


@contextlib.contextmanager
def _patched(owner, name, value):
    original = getattr(owner, name)
    setattr(owner, name, value)
    try:
        yield original
    finally:
        setattr(owner, name, original)


class RobotLink:
    def __init__(self, port: str = "COM11", baud: int = 115200, *,
                 serial_factory=None, autostart: bool = True,
                 clock: Callable[[], float] = time.monotonic, simulated: bool = False):
        self.clock = clock
        self.simulated = simulated
        self.logs = LogBuffer()
        self.parser = CommandParser()
        self._lock = threading.RLock()        # 状态字段
        self._send_lock = threading.Lock()    # “检查空闲 + 发送”原子化
        self._stop = threading.Event()
        self._user_waiting = 0
        self._angles = None
        self._angles_at = None
        self._angles_source = "telemetry"
        self._angle_times = deque(maxlen=12)
        self._motion_armed = None
        self._dummy_online = None
        self._gripper_state = None
        self._vision_state = None
        self._last_error = ""
        self._results = deque(maxlen=60)
        self._result_seq = 0
        self._next_poll = 0.0
        self._last_activity = clock()
        self._next_device_poll = 0.0
        self._next_connect = 0.0
        self._opened_at = 0.0
        self._handshake_retries = 0
        self._task: Optional[TaskState] = None
        self._task_thread: Optional[threading.Thread] = None
        # 串口借给独占任务期间为 True。只在持有 _send_lock 时修改；监督线程的
        # 重连/轮询也在同一把锁内检查它，避免在交接窗口里重开串口。
        self._exclusive = False
        self._angle_listeners = []
        self.cli = DummyCli(port, baud, color=False, stream=self.logs,
                            persist_history=False, show_banner=False,
                            serial_factory=serial_factory,
                            rpc_observer=self._on_rpc,
                            quiet_labels=(TELEMETRY_LABEL, DEVICE_POLL_LABEL))
        self._worker = None
        if autostart:
            self.start()

    # ------------------------------------------------------------------ 生命周期
    def start(self):
        if self._worker is not None:
            return
        self._worker = threading.Thread(target=self._supervise, daemon=True,
                                        name="workbench-link")
        self._worker.start()

    def close(self):
        self._stop.set()
        if self._worker is not None:
            self._worker.join(timeout=2)
        self.cli.link.close()
        self.cli.ui_log.close()

    def _task_running(self):
        return self._exclusive or (
            self._task_thread is not None and self._task_thread.is_alive())

    def _supervise(self):
        while not self._stop.wait(0.05):
            try:
                self._supervise_once()
            except Exception as error:  # 保持监督线程存活
                self._set_error("链路监督异常：%s" % error)

    def _supervise_once(self):
        now = self.clock()
        if self._task_running():
            return  # 任务独占串口：不重连、不轮询
        if not self.cli.link.connected:
            if now >= self._next_connect:
                with self._send_lock:
                    # 必须在锁内重新判断：任务可能刚在锁内借走串口，
                    # 此时 connected 为 False 并不代表断线。
                    if self._exclusive or self.cli.link.connected:
                        return
                    self._next_connect = now + RECONNECT_INTERVAL_S
                    if self.cli._open():
                        self._opened_at = now
                        self._handshake_retries = 0
            return
        session = self.cli.session
        if session.rpc_available is None:
            self._retry_handshake(now)
            return
        if session.rpc_available is not True or self._user_waiting:
            return
        if now >= self._next_device_poll:
            if self._try_send(DEVICE_POLL_LABEL, DEVICE_POLL_PAYLOAD):
                self._next_device_poll = now + DEVICE_POLL_INTERVAL_S
            return
        if now >= self._next_poll:
            if self._try_send(TELEMETRY_LABEL, TELEMETRY_PAYLOAD):
                active = now - self._last_activity < MOTION_HOLD_S
                self._next_poll = now + (POLL_INTERVAL_S if active else IDLE_POLL_INTERVAL_S)

    def _retry_handshake(self, now):
        """连上后收不到握手回应：REPL 多半停在半截输入（例如上一个程序在写入
        途中被关闭），新发的握手被当成续行。发送 Ctrl+C 回到交互提示符后重新握手。
        此时本程序没有任何请求在执行，Ctrl+C 只会打断残留的半截输入。"""
        if (now - self._opened_at < HANDSHAKE_TIMEOUT_S or
                self._handshake_retries >= HANDSHAKE_RETRIES):
            return
        with self._send_lock:
            if self._exclusive or not self.cli.link.connected:
                return
            self._handshake_retries += 1
            self._opened_at = now
            try:
                self.cli.link.send_control("\x03\x03\x02")
                time.sleep(0.3)
                self.cli.session.clear_requests()
                self.cli.link.send_line(self.cli.rpc.handshake_source())
            except Exception as error:
                self._set_error("重新握手失败：%s" % error)
                return
        self.logs.add("[SYSTEM] ⚠ %.0f s 内未收到 K230 握手回应，已发送 Ctrl+C 复位 REPL 并重新握手"
                      "（第 %d/%d 次）" % (HANDSHAKE_TIMEOUT_S, self._handshake_retries,
                                         HANDSHAKE_RETRIES), "warning")

    def _try_send(self, label, payload):
        with self._send_lock:
            if (self._exclusive or not self.cli.link.connected or
                    self.cli.session.has_active()):
                return False
            return self.cli._send(label, payload)

    # ------------------------------------------------------------------ RPC 回调
    def _on_rpc(self, frame):
        label = frame.label
        if label == TELEMETRY_LABEL:
            self._on_telemetry(frame)
            return
        if label == DEVICE_POLL_LABEL:
            if frame.phase == "RETURNED":
                try:
                    gripper, vision = ast.literal_eval(frame.data.get("result", ""))
                    with self._lock:
                        self._gripper_state, self._vision_state = str(gripper), str(vision)
                except (ValueError, SyntaxError, TypeError):
                    pass
            return
        if not label or frame.phase not in ("RETURNED", "ERROR"):
            return
        if frame.phase == "ERROR":
            ok = False
            message = "%s: %s" % (frame.data.get("error_type", "错误"),
                                  frame.data.get("message", "未知错误"))
        else:
            result = str(frame.data.get("result", "")).strip()
            ok = result != "False"
            message = "K230 返回 False，操作未获确认" if not ok else (
                result if len(result) <= 160 else result[:157] + "...")
        self._push_result(label, ok, message)

    def _on_telemetry(self, frame):
        if frame.phase == "ERROR":
            message = "%s: %s" % (frame.data.get("error_type", "错误"),
                                  frame.data.get("message", ""))
            with self._lock:
                self._dummy_online = False
                self._last_error = "关节读取失败：" + message
            return
        if frame.phase != "RETURNED":
            return
        try:
            angles, armed = ast.literal_eval(frame.data.get("result", ""))
            values = tuple(float(value) for value in angles)
            if len(values) != 6 or not all(math.isfinite(v) for v in values):
                raise ValueError("关节反馈不是 6 个有限数值")
        except (ValueError, SyntaxError, TypeError) as error:
            self._set_error("无法解析遥测：%s" % error)
            return
        with self._lock:
            self._motion_armed = bool(armed)
            self._dummy_online = True
            if self._last_error.startswith(("关节读取失败", "无法解析遥测")):
                self._last_error = ""
        self._publish_angles(values, "telemetry")

    def _publish_angles(self, values, source):
        now = self.clock()
        with self._lock:
            if self._angles is None or max(
                    abs(a - b) for a, b in zip(self._angles, values)) > 0.05:
                self._last_activity = now
            self._angles = tuple(values)
            self._angles_at = now
            self._angles_source = source
            self._angle_times.append(now)
            listeners = list(self._angle_listeners)
        for listener in listeners:
            try:
                listener(tuple(values), source)
            except Exception:
                pass

    def add_angle_listener(self, listener):
        with self._lock:
            self._angle_listeners.append(listener)

    def _set_error(self, message):
        with self._lock:
            self._last_error = message

    def _push_result(self, label, ok, message):
        with self._lock:
            self._result_seq += 1
            self._results.append(CommandResult(self._result_seq, time.time(),
                                               label, ok, message))

    def results_since(self, after: int):
        with self._lock:
            return [item for item in self._results if item.seq > after]

    # ------------------------------------------------------------------ 状态快照
    def snapshot(self) -> Snapshot:
        now = self.clock()
        with self._lock:
            connected = self.cli.link.connected or self._task_running()
            age = None if self._angles_at is None else now - self._angles_at
            show = age is not None and age <= STALE_S and connected
            times = list(self._angle_times)
            rate = None
            if len(times) >= 3 and now - times[-1] < 2.0:
                span = times[-1] - times[0]
                rate = (len(times) - 1) / span if span > 0 else None
            busy_label = ""
            if self._task_running():
                busy_label = self._task.title if self._task else "独占任务"
            elif self.cli.session.has_active():
                busy_label = "等待 K230 返回"
            return Snapshot(
                port=self.cli.port,
                connected=connected,
                rpc_ready=self.cli.session.rpc_available is True or self._task_running(),
                dummy_online=self._dummy_online,
                angles_deg=self._angles if show else None,
                angles_age_s=age,
                angles_source=self._angles_source,
                feedback_fresh=bool(show and age <= FRESH_S),
                motion_armed=self._motion_armed if connected else None,
                gripper_state=self._gripper_state,
                vision_state=self._vision_state,
                channel_busy=bool(busy_label),
                busy_label=busy_label,
                task=self._task,
                last_error=self._last_error,
                telemetry_hz=rate)

    # ------------------------------------------------------------------ 命令
    def submit(self, source: str) -> tuple:
        """执行一条 CLI 文本命令，返回 (是否已发送, 说明)。"""

        if not isinstance(source, str) or not source.strip() or len(source) > 300:
            return False, "命令为空或过长"
        source = " ".join(source.split())
        parsed = self.parser.parse(source)
        if parsed.action == INVALID:
            return False, parsed.error
        if parsed.action in (EMPTY, EXIT, CLEAR, DEMO):
            return False, "这条命令只在终端 CLI 中有意义"
        if parsed.action == HELP:
            return True, help_text(parsed.payload)
        if source.lower().startswith("py "):
            return False, "工作台不执行原始 py 代码；需要时关闭工作台后用原 CLI"
        if self._task_running():
            return False, "独占任务运行中；先等待结束或取消任务"
        if parsed.action == REOPEN:
            return self.reopen()
        if parsed.action == CONTROL:
            return self.cancel_repl()
        if parsed.action in (GRASP, GRASP6D):
            return self._start_cli_task(parsed.action, parsed.payload, source)
        if parsed.action != SEND:
            return False, "该命令不适用于工作台"
        if moves_arm(source) and not self.snapshot().feedback_fresh:
            return False, "实体关节反馈未就绪或已超过 %.1f s，拒绝新的运动命令" % FRESH_S
        return self._send_user(source, parsed.payload)

    def submit_and_wait(self, source: str, timeout_s: float = 5.0) -> tuple:
        """发送并等待 K230 对这条命令的返回（RETURNED / ERROR）。"""

        with self._lock:
            after = self._result_seq
        ok, message = self.submit(source)
        if not ok:
            return ok, message
        label = " ".join(source.split())
        deadline = self.clock() + timeout_s
        while self.clock() < deadline:
            for result in self.results_since(after):
                if result.label == label:
                    return result.ok, result.message
            time.sleep(0.02)
        return False, "等待 K230 返回超时：%s" % label

    def _send_user(self, label, payload) -> tuple:
        if not self.cli.link.connected:
            return False, "串口未连接；工作台正在自动重连"
        if self.cli.session.rpc_available is not True:
            return False, "K230 结构化 RPC 未就绪，命令未发送"
        deadline = self.clock() + CHANNEL_WAIT_S
        with self._lock:
            self._user_waiting += 1
        try:
            while True:
                with self._send_lock:
                    if self._exclusive:
                        return False, "独占任务运行中；先等待结束或取消任务"
                    if not self.cli.session.has_active():
                        if self.cli._send(label, payload):
                            with self._lock:
                                self._last_activity = self.clock()
                                self._next_poll = 0.0
                            return True, "已发送，等待 K230 返回"
                        return False, "串口写入失败，详见日志"
                if self.clock() >= deadline:
                    return False, "上一条命令仍未返回；本次命令未发送"
                time.sleep(0.02)
        finally:
            with self._lock:
                self._user_waiting -= 1

    def move_joints(self, target_deg: Sequence[float]) -> tuple:
        values = [float(value) for value in target_deg]
        if len(values) != 6 or not all(math.isfinite(v) for v in values):
            return False, "目标必须是 6 个有限角度"
        for index, (value, (lower, upper)) in enumerate(zip(values, JOINT_LIMITS_DEG)):
            if not lower <= value <= upper:
                return False, "J%d=%.2f° 超出限位 %.0f°～%.0f°" % (
                    index + 1, value, lower, upper)
        return self.submit("movej " + " ".join("%.3f" % v for v in values))

    def reopen(self) -> tuple:
        with self._send_lock:
            if self._task_running():
                return False, "独占任务运行中，不能重开串口"
            self.cli.link.close()
            self._next_connect = 0.0
        return True, "已关闭串口，将自动重新连接"

    def cancel_repl(self) -> tuple:
        """发送 Ctrl+C 并清空待处理请求；用于请求超时后的通道复位。"""
        with self._send_lock:
            if self._exclusive:
                return False, "独占任务运行中；请用“取消任务”"
            if not self.cli.link.connected:
                return False, "串口未连接"
            try:
                self.cli.link.send_control("\x03")
            except Exception as error:
                return False, "Ctrl+C 发送失败：%s" % error
            self.cli.session.clear_requests()
        self.logs.add("[SYSTEM] ⚠ 已发送 Ctrl+C 并清空待处理请求；请确认机械臂状态", "warning")
        return True, "已复位命令通道"

    # ------------------------------------------------------------------ 独占任务
    def task_state(self) -> Optional[TaskState]:
        with self._lock:
            return self._task

    def start_grasp(self, mode: str, color: str, place_joints_deg=None) -> tuple:
        mode = mode.lower()
        if mode not in ("preview", "execute", "override"):
            return False, "模式必须是 preview / execute / override"
        if (mode == "override") != (place_joints_deg is not None):
            return False, "只有临时放行模式需要、也必须提供放置关节角"
        if place_joints_deg is not None:
            place_joints_deg = tuple(float(value) for value in place_joints_deg)
            if len(place_joints_deg) != 6:
                return False, "放置关节角必须是 6 个数值"
        try:
            from tools.grasp import auto_grasp
            from cli.task_logger import grasp_stages
        except ImportError as error:
            return False, "抓取依赖未安装：%s" % error
        try:
            if mode == "execute":
                auto_grasp.require_execution_evidence()
            elif mode == "override":
                auto_grasp.require_operator_override_evidence()
            if mode != "preview":
                auto_grasp.require_no_board_alignment_hold()
        except Exception as error:
            return False, "抓取未开始：%s" % error
        title = "%s · %s" % (color.upper(), {"preview": "只读预览", "execute": "抓取",
                                             "override": "临时放行抓取"}[mode])
        stages = tuple(grasp_stages(mode != "preview", place_joints_deg is not None))

        def operation(port, emit, on_stage):
            link = self

            class StageLogger(auto_grasp.TaskLogger):
                def stage(self, key):
                    super().stage(key)
                    on_stage(key)

                def debug_exception(self, error):
                    # auto_grasp 在进入收尾阶段之前调用它：此刻的阶段才是失败位置。
                    link._on_failure()
                    super().debug_exception(error)

            original_joints = auto_grasp._joints

            def observed_joints(serial_port):
                values = original_joints(serial_port)
                link._publish_angles(tuple(float(v) for v in values), "task")
                return values

            with _patched(auto_grasp, "TaskLogger", StageLogger), \
                    _patched(auto_grasp, "_joints", observed_joints):
                record = auto_grasp.run(
                    self.cli.port, color, execute=mode != "preview",
                    operator_override=mode == "override",
                    place_joints_deg=place_joints_deg, port=port, emit=emit,
                    log_mode="NORMAL", log_color=False, log_stream=self.logs)
            return "结果：%s" % record.get("result", record.get("status", "完成"))

        return self._start_task(title, stages, operation)

    def start_pose6d_preview(self) -> tuple:
        from tools.grasp.pose6d_workflow import run_preview

        def operation(port, emit, on_stage):
            result = run_preview(self.cli.port, port=port, emit=emit)
            return "纸面 6D 预览%s" % ("通过" if result.get("preview_valid") else "未通过")

        return self._start_task("6D 纸面预览", (), operation)

    def _start_cli_task(self, action, payload, source):
        if payload == "status":
            return self._task_status_text(action)
        if action == GRASP6D:
            return self.start_pose6d_preview()
        parts = payload.split()
        mode, color = parts[:2]
        place = tuple(float(v) for v in parts[2:8]) if mode == "override" else None
        return self.start_grasp(mode, color, place)

    @staticmethod
    def _task_status_text(action):
        try:
            if action == GRASP:
                from tools.grasp.auto_grasp import execution_status
                state = execution_status()
                lines = ["执行条件已满足" if state["execution_allowed"] else "执行条件未满足"]
                lines += list(state["block_reasons"])
                return True, "\n".join(lines)
            from tools.grasp.pose6d_workflow import local_status
            return True, "\n".join(local_status()["block_reasons"]) or "无阻断项"
        except Exception as error:
            return False, str(error)

    def _start_task(self, title, stages, operation) -> tuple:
        if self.simulated:
            return False, "模拟模式不支持抓取任务（任务使用原始 REPL 交互）"
        with self._lock:
            if self._task_running():
                return False, "已有独占任务在运行"
        if not self.cli.link.connected:
            return False, "串口未连接"
        deadline = self.clock() + CHANNEL_WAIT_S
        with self._lock:
            self._user_waiting += 1
        try:
            while True:
                with self._send_lock:
                    if self._exclusive:
                        return False, "已有独占任务在运行"
                    if not self.cli.session.has_active():
                        # 先置位再借出：take_exclusive 等读线程退出的约 0.1 s 里
                        # connected 为 False，监督线程必须把它当作“借出”而非断线。
                        self._exclusive = True
                        try:
                            port = self.cli.link.take_exclusive()
                        except Exception as error:
                            self._exclusive = False
                            return False, "无法接管串口：%s" % error
                        break
                if self.clock() >= deadline:
                    return False, "上一条命令仍未返回；任务未开始"
                time.sleep(0.02)
        finally:
            with self._lock:
                self._user_waiting -= 1
        with self._lock:
            self._task = TaskState(title, tuple(stages), None, (), True, None,
                                   "运行中", time.time(), None)
        thread = threading.Thread(target=self._task_worker,
                                  args=(port, operation), daemon=True,
                                  name="workbench-task")
        self._task_thread = thread
        thread.start()
        return True, "任务已开始：" + title

    def _on_stage(self, key):
        with self._lock:
            task = self._task
            if task is None:
                return
            completed = task.completed
            if task.current is not None and task.current not in completed:
                completed = completed + (task.current,)
            self._task = replace(task, current=key, completed=completed)

    def _on_failure(self):
        """记录第一次异常发生时的阶段；收尾阶段不会覆盖它。"""
        with self._lock:
            task = self._task
            if task is not None and not task.failure_recorded:
                self._task = replace(task, failed_stage=task.current, failure_recorded=True)

    def _task_worker(self, port, operation):
        outcome, message = "aborted", ""
        try:
            message = operation(port, self._task_emit, self._on_stage) or "完成"
            outcome = "completed"
        except KeyboardInterrupt:
            self._on_failure()
            outcome, message = "cancelled", "已取消；剩余动作已中止，请现场确认机械臂状态"
        except BaseException as error:  # 任务内部已记录详细日志
            self._on_failure()
            message = "%s: %s" % (type(error).__name__, error)
        finally:
            with self._send_lock:
                try:
                    self.cli.link.release_exclusive()
                except Exception as error:
                    self.cli.link.close()
                    self._next_connect = 0.0
                    self._set_error("任务结束后串口未能交还：%s；正在重连" % error)
                self._exclusive = False
            with self._lock:
                task = self._task
                completed = task.completed
                if task.current and task.current not in completed and (
                        outcome == "completed" or task.failure_recorded):
                    # 失败后的收尾阶段（停止视觉、保存记录）确实执行完了。
                    completed = completed + (task.current,)
                self._task = replace(task, completed=completed, running=False,
                                     outcome=outcome, message=message,
                                     finished_at=time.time())
            self._push_result("任务 " + task.title, outcome == "completed", message)

    def _task_emit(self, block):
        for line in str(block).replace("\r", "").split("\n"):
            if line.strip():
                self.logs.add(line)

    def cancel_task(self) -> tuple:
        thread = self._task_thread
        if thread is None or not thread.is_alive():
            return False, "没有运行中的任务"
        # 与 CLI 中按 Ctrl+C 等价：在任务线程抛出 KeyboardInterrupt，
        # auto_grasp 会执行 recover() 并停止后续动作。
        result = ctypes.pythonapi.PyThreadState_SetAsyncExc(
            ctypes.c_ulong(thread.ident), ctypes.py_object(KeyboardInterrupt))
        if result != 1:
            return False, "取消信号未送达任务线程"
        return True, "已请求取消；当前动作结束后停止"


__all__ = ["RobotLink", "Snapshot", "TaskState", "LogEntry", "CommandResult",
           "command_risk", "FRESH_S", "STALE_S", "RISK_READ", "RISK_CONTROL",
           "RISK_MOTION", "RISK_MAINTENANCE", "RISK_EMERGENCY"]
