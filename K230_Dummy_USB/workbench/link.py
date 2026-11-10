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
import ctypes
import math
import re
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
from cli.logger import ERROR
from cli.main import DummyCli
from canmv.dummy_interface import JOINT_LIMITS_DEG


TELEMETRY_LABEL = "telemetry"
DEVICE_POLL_LABEL = "device-poll"
TELEMETRY_PAYLOAD = (
    "import dummy_controller as dc; "
    "(dc.joint_angles(), dc.get_controller().authorization_status(False)['motion_armed'])")
# 第三项：板上伺服 / 跟随代码的版本（track_servo.paste_source 写的 _TK_SRC_TAG），None = K230 重启后还没粘过
DEVICE_POLL_PAYLOAD = (
    "import local_gripper as grip; "
    "(grip.status()['state'], "
    "__import__('vision_service').get_service().status(False)['state'], "
    "globals().get('_TK_SRC_TAG'))")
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
# 空闲预热板端代码（11-05）：K230 重启后第一次视觉伺服 / 主动臂跟随要先经串口粘约 37 KB 代码（约 3.5 s），
# 挪到连上后的空闲时间做。机械臂静止、没有命令在等这么久才借串口；每次 K230 重启最多试这么多次
PREWARM_IDLE_S = 5.0
PREWARM_RETRIES = 2
PREWARM_WAIT_S = 15.0         # 命令 / 任务赶上预热时最多等它这么久（实测约 4 s）
_UNSET = object()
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
class PlanState:
    """抓取任务的规划/预演状态。与实测关节角完全分开：只描述“将要去哪里”。

    status：preview（IK 已解，整段预演）/ verified（路径校验通过）/
    executing（本段 MoveJ 即将发送）/ arrived（本段已到位）/ failed / done（任务正常
    结束，保留只读预演结果）/ cleared（无规划）。
    """
    seq: int
    status: str
    label: str
    start: Optional[tuple]            # 发布规划时的实测关节角（路径起点）
    sequence: tuple                   # ((标签, 关节角), ...)
    target_center_mm: Optional[tuple]
    target_color: Optional[str]
    message: str
    time: float


@dataclass(frozen=True)
class HeldCube:
    """抓取任务中目标方块的**显示**状态（只供 3D 画面使用，从不回写抓取判断）。

    state：held（夹爪已闭合，方块随夹爪移动）/ at_source（复查发现原位仍有方块，
    画回原位）/ released（已松爪，按松爪时的实测关节角确定落点）。任务中止时保持
    最后状态；下一次抓取开始时清除。
    """
    seq: int
    state: str
    color: Optional[str]
    source_center_mm: Optional[tuple]
    release_joints_deg: Optional[tuple] = None


@dataclass(frozen=True)
class ServoState:
    """斜向接近视觉闭环的实时状态（来自板端逐帧事件，10-19）。

    三类位置严格分开：planned_center_mm = 主观察位锁定、规划所用的方块位置（不再更新）；
    estimate_center_mm = 板端由最新一帧算出的方块位置**估计**（d，纸面 xy 位移），
    estimate_age_ms = 它距最后一次有效检测的时间（丢帧时增长，绝不冒充实时）；
    控制目标 = 路径点 k + 修正 off_mm。实测关节另走 _publish_angles。
    """
    seq: int
    running: bool
    status: str                       # running / converged / replan / lost / ...
    state: str                        # APPROACH / TRACK / RETREAT
    why: str
    reason: str
    step: int
    steps: int
    color: Optional[str]
    planned_center_mm: Optional[tuple]
    estimate_center_mm: Optional[tuple]
    estimate_age_ms: Optional[int]
    offset_mm: Optional[tuple]        # 控制修正（纸面 x 接近方向、y 横向）
    target_offset_mm: Optional[tuple]  # d：方块相对规划位置的位移估计
    error_px: Optional[tuple]         # 特征误差（像素）
    box: Optional[tuple]              # 检测框 (x, y, w, h)，400×240
    feature_target: Optional[tuple]   # 本帧特征目标（像素）
    board_t_ms: Optional[int]         # 板端时间戳（闭环开始起算）
    received_at: float                # 电脑收到这一帧的时间（time.time）
    approach_allowed: bool
    close_allowed: bool
    frames: int


@dataclass(frozen=True)
class TrackState:
    """板端跟踪闭环（视觉伺服两种模式，10-24）的实时显示状态：只转述板端逐帧事件，电脑端不另做控制决策。

    mode：grasp（模式 A 视觉伺服抓取的跟踪对准段）/ hold（模式 B 保持距离追踪）。
    estimate_mm = 板端由最新一帧算出的方块点（底座系 mm，框左右沿中点与上沿），age_ms 起是它的数据年龄；
    standoff_mm = 板端当前的目标留距（夹爪中心沿接近方向离“夹住时相对位置”的距离）；
    command_deg = 板端已下发的目标关节（领先实测，幽灵臂显示它）。accepting：板端循环在跑、可以收暂停 / 继续。
    """
    seq: int
    mode: str
    running: bool
    accepting: bool
    status: str                       # running / centered / done / lost / stopped / halted / error / ...
    state: str                        # SEARCH / FOLLOW / CLOSE / CENTER / RETRACT / HOLD / PAUSE
    why: str
    reason: str
    color: Optional[str]
    settings: dict
    estimate_mm: Optional[tuple]
    standoff_mm: Optional[float]
    error_px: Optional[tuple]
    box: Optional[tuple]
    joints_deg: Optional[tuple]
    command_deg: Optional[tuple]
    rate: Optional[str]               # 板端循环频率（'31 Hz'）
    board_t_ms: Optional[int]
    age_ms: Optional[int]
    received_at: float
    frames: int
    result: Optional[dict] = None
    offset_mm: Optional[tuple] = None   # 方块相对留距目标的误差（接近方向, 横向）mm：实际距离 ≈ 留距 + 接近方向误差


# 任务里夹爪脉宽的含义：≤1500 µs 视为闭合夹持（抓取用 1100 µs），≥1900 µs 视为张开。
HELD_CLOSE_MAX_US = 1500
HELD_OPEN_MIN_US = 1900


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
    # 渲染层用：最后一次有效实测姿态（不论新旧）与夹爪脉宽。显示层永远用它摆放
    # 实际臂，过期只做标注，不隐藏模型。
    last_angles_deg: Optional[tuple] = None
    gripper_pulse_us: Optional[int] = None
    rejected_samples: int = 0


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


class TaskIncomplete(Exception):
    """任务函数正常返回、但记录显示没有完成（auto_grasp 的 aborted / stopped_unverified）。"""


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
        self._rejected_samples = 0
        self._gripper_pulse = None
        self._plan = PlanState(0, "cleared", "", None, (), None, None, "", 0.0)
        self._held: Optional[HeldCube] = None
        self._held_seq = 0
        self._servo: Optional[ServoState] = None
        self._servo_seq = 0
        self._track: Optional[TrackState] = None
        self._track_seq = 0
        self._task_port = None                # 独占任务借走的串口（暂停 / 继续写单字节用）
        self._track_io_lock = threading.Lock()
        self._board_tag = _UNSET              # 设备轮询报告的板上代码版本；_UNSET = 还没收到（或板端不报）
        self._local_tag = None                # 本机板端代码的版本（预热线程第一次算出后缓存）
        self._prewarm_thread: Optional[threading.Thread] = None
        self._prewarm_tries = 0
        self._prewarming = False              # 预热正借着串口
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
        if self._maybe_prewarm(now):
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

    # ------------------------------------------------------------------ 空闲预热板端代码
    def _maybe_prewarm(self, now) -> bool:
        """板上没有当前版本的伺服 / 跟随代码、机械臂静止且没有命令在等：起后台线程把代码粘上去。"""
        if self.simulated:
            return False
        with self._lock:
            thread = self._prewarm_thread
            if thread is not None and thread.is_alive():
                return False
            # 普通视觉开着时不预热：板子忙，大段 raw-paste 偶尔丢字节（11-06 实测，见 track_servo.BOARD_SETTLE_S）
            if (self._board_tag is _UNSET or self._prewarm_tries >= PREWARM_RETRIES or
                    (self._local_tag is not None and self._board_tag == self._local_tag) or
                    self._vision_state in ("RUNNING", "STARTING") or
                    now - self._last_activity < PREWARM_IDLE_S or now - self._opened_at < PREWARM_IDLE_S):
                return False
            self._prewarm_tries += 1
            self._prewarm_thread = thread = threading.Thread(
                target=self._prewarm_worker, daemon=True, name="workbench-prewarm")
        thread.start()
        return True

    def _prewarm_worker(self):
        try:
            from tools.servo import track_servo
            tag = self._local_tag or track_servo.board_source()[1]
        except Exception as error:             # 安装包缺板端代码：不预热，用到时照常粘贴
            self.logs.add("[SYSTEM] ⚠ 板端伺服代码无法生成，跳过预热：%s" % error, "warning")
            with self._lock:
                self._prewarm_tries = PREWARM_RETRIES
            return
        with self._lock:
            self._local_tag = tag
            if self._board_tag == tag:
                return
        with self._send_lock:
            if (self._exclusive or not self.cli.link.connected or self._user_waiting or
                    self.cli.session.has_active() or self.clock() - self._last_activity < PREWARM_IDLE_S):
                with self._lock:
                    self._prewarm_tries -= 1       # 只是没赶上空闲，不算失败
                return
            self._exclusive = self._prewarming = True
            try:
                port = self.cli.link.take_exclusive()
            except Exception as error:
                self._exclusive = self._prewarming = False
                self._set_error("预热时无法接管串口：%s" % error)
                return
        started = time.monotonic()
        try:
            how = track_servo.prewarm(port)
            with self._lock:
                self._board_tag = tag
            if how != "cached":
                self.logs.add("[SYSTEM] ✓ 已在空闲时把视觉伺服 / 主动臂跟随代码预热到 K230（%.1f s），"
                              "首次进入伺服不用再等" % (time.monotonic() - started), "success")
        except Exception as error:
            self.logs.add("[SYSTEM] ⚠ 板端代码预热失败（第一次伺服时照常粘贴）：%s" % error, "warning")
        finally:
            with self._send_lock:
                try:
                    self.cli.link.release_exclusive()
                except Exception as error:
                    self.cli.link.close()
                    self._next_connect = 0.0
                    self._set_error("预热结束后串口未能交还：%s；正在重连" % error)
                self._exclusive = self._prewarming = False
            with self._lock:
                self._next_poll = 0.0

    def _hold_prewarm(self):
        """用户命令 / 任务来了：推迟新的预热（记一次活动），等正在进行的预热做完（约 4 s）。"""
        with self._lock:
            self._last_activity = self.clock()
            thread = self._prewarm_thread
        if thread is not None and thread is not threading.current_thread() and thread.is_alive():
            self.logs.add("[SYSTEM] · 正在预热板端代码，命令稍后发送")
            thread.join(PREWARM_WAIT_S)

    # ------------------------------------------------------------------ RPC 回调
    def _on_rpc(self, frame):
        label = frame.label
        if label == TELEMETRY_LABEL:
            self._on_telemetry(frame)
            return
        if label == DEVICE_POLL_LABEL:
            if frame.phase == "RETURNED":
                try:
                    values = ast.literal_eval(frame.data.get("result", ""))
                    gripper, vision = values[:2]
                    with self._lock:
                        self._gripper_state, self._vision_state = str(gripper), str(vision)
                        match = re.search(r"pulse=(\d+)", self._gripper_state)
                        self._gripper_pulse = int(match.group(1)) if match else None
                        if len(values) > 2 and values[2] != self._board_tag:
                            # 板上代码版本变了（多半是 K230 重启后变成 None）：重新允许预热
                            self._board_tag, self._prewarm_tries = values[2], 0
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
        try:
            values = tuple(float(value) for value in values)
            if len(values) != 6 or not all(math.isfinite(value) for value in values):
                raise ValueError(values)
        except (TypeError, ValueError):
            # 无效运动学数据在入口拦截：不更新姿态、不通知渲染层，只计数并记录。
            with self._lock:
                self._rejected_samples += 1
                count = self._rejected_samples
            if count <= 3 or count % 50 == 0:
                self.logs.add("[SYSTEM] ⚠ 拒绝无效关节数据（来源 %s，累计 %d 次）：%r"
                              % (source, count, values), "warning")
            return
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
            if self._prewarming:
                busy_label = "预热板端代码"
            elif self._task_running():
                busy_label = self._task.title if self._task else "独占任务"
            else:
                # 只把用户命令算作“占用”；后台遥测每秒数次，计入会让状态来回跳。
                user = [label for label in self.cli.session.active_labels()
                        if label not in (TELEMETRY_LABEL, DEVICE_POLL_LABEL)]
                if user:
                    busy_label = "执行中：%s" % user[0][:24]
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
                telemetry_hz=rate,
                last_angles_deg=self._angles,
                gripper_pulse_us=self._gripper_pulse,
                rejected_samples=self._rejected_samples)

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
        self._hold_prewarm()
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

    def switch_port(self, port: str) -> tuple:
        """改用另一个串口；监督线程随后自动连接并握手。"""
        port = str(port or "").strip()
        if self.simulated:
            return False, "模拟模式不使用串口"
        if not port:
            return False, "请先选择串口"
        with self._send_lock:
            if self._task_running():
                return False, "独占任务运行中，不能切换串口"
            self.cli.link.close()
            self.cli.port = port
            self.cli.link.port = port
            self._next_connect = 0.0
        self.logs.add("[SYSTEM] → 切换到串口 %s" % port)
        return True, "已切换到 %s，正在连接" % port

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
        override = mode == "override"
        if override != (place_joints_deg is not None):
            return False, "只有临时放行模式需要、也必须提供放置关节角"
        if place_joints_deg is not None:
            place_joints_deg = tuple(float(value) for value in place_joints_deg)
            if len(place_joints_deg) != 6:
                return False, "放置关节角必须是 6 个数值"
        try:
            from tools.grasp import auto_grasp
            from cli.task_logger import grasp_stages
            from workbench import grasp_hooks
        except ImportError as error:
            return False, "抓取依赖未安装：%s" % error
        if place_joints_deg is not None:
            # 放置角超限在动臂前就拒绝（以前要先走到观察位、定位完方块才在抓取前检查里报错）
            problems = auto_grasp.place_joint_problems(place_joints_deg)
            if problems:
                return False, "放置角超出关节限位：%s；可用“按位置算放置角”" % "；".join(problems)
        missing = grasp_hooks.missing_hook_points(auto_grasp)
        if missing:
            return False, "auto_grasp 接口已变化，工作台挂钩缺失：%s" % "、".join(missing)
        try:
            if mode == "execute":
                auto_grasp.require_execution_evidence()
            elif override:
                auto_grasp.require_operator_override_evidence()
            if mode != "preview":
                auto_grasp.require_no_board_alignment_hold()
        except Exception as error:
            return False, "抓取未开始：%s" % error
        title = "%s · %s" % (color.upper(), {"preview": "只读预览", "execute": "抓取",
                                             "override": "临时放行抓取"}[mode])
        stages = tuple(grasp_stages(mode != "preview", place_joints_deg is not None))

        def operation(port, emit, on_stage):
            self.clear_plan()
            self.clear_held()
            self.clear_servo()
            try:
                with grasp_hooks.observe_grasp(self, auto_grasp, color.upper(), on_stage):
                    record = auto_grasp.run(
                        self.cli.port, color, execute=mode != "preview",
                        operator_override=override,
                        place_joints_deg=place_joints_deg, port=port, emit=emit,
                        log_mode="NORMAL", log_color=False, log_stream=self.logs)
            except BaseException as error:
                self.update_plan("failed", message="任务停止：%s" % error)
                raise
            # 执行模式结束后清除规划；只读预览保留“未执行的预演结果”供查看。
            if mode == "preview":
                self.update_plan("done", label="预览结果（未执行）")
            else:
                self.clear_plan()
            summary = "结果：%s" % record.get("result", record.get("status", "完成"))
            if record.get("status") not in (None, "completed"):
                # auto_grasp 正常返回但任务没有走完（如抓取未获确认、停止搬运）：界面不能显示“已完成”。
                raise TaskIncomplete(summary)
            return summary

        return self._start_task(title, stages, operation)

    def note_refusal(self, title, message):
        """任务未能开始的原因写进日志面板和 cli_events.log（弹窗消失后仍可追查）。"""
        text = "%s未开始：%s" % (title, message)
        self.logs.add("[SYSTEM] ✖ " + text, "error")
        try:
            self.cli._event(ERROR, text)
        except Exception:
            pass

    # ------------------------------------------------------------------ 规划状态
    def plan_state(self) -> PlanState:
        with self._lock:
            return self._plan

    def publish_plan(self, status, label, *, start=None, sequence=(),
                     target_center_mm=None, target_color=None, message=""):
        sequence = tuple((str(name), tuple(float(v) for v in joints))
                         for name, joints in sequence)
        for name, joints in sequence:
            if len(joints) != 6 or not all(math.isfinite(v) for v in joints):
                raise ValueError("规划关节角无效：%s %r" % (name, joints))
        start = None if start is None else tuple(float(v) for v in start)
        center = (None if target_center_mm is None else
                  tuple(float(v) for v in target_center_mm))
        with self._lock:
            previous = self._plan
            if center is None and previous.status != "cleared":
                center, target_color = previous.target_center_mm, previous.target_color
            self._plan = PlanState(previous.seq + 1, status, label, start, sequence, center,
                                   target_color, message, time.time())

    def update_plan(self, status, *, label=None, message=None):
        with self._lock:
            previous = self._plan
            if previous.status == "cleared":
                return
            self._plan = replace(previous, seq=previous.seq + 1, status=status,
                                 label=previous.label if label is None else label,
                                 message=previous.message if message is None else message,
                                 time=time.time())

    def clear_plan(self):
        with self._lock:
            self._plan = PlanState(self._plan.seq + 1, "cleared", "", None, (), None, None,
                                   "", time.time())

    def set_gripper_pulse(self, pulse_us):
        with self._lock:
            self._gripper_pulse = int(pulse_us)

    # ------------------------------------------------------------------ 方块显示状态
    def held_state(self) -> Optional[HeldCube]:
        with self._lock:
            return self._held

    def _set_held(self, state, **changes):
        self._held_seq += 1
        base = self._held or HeldCube(0, state, None, None)
        self._held = replace(base, seq=self._held_seq, state=state, **changes)

    def clear_held(self):
        with self._lock:
            if self._held is not None:
                self._held_seq += 1
                self._held = None

    def note_task_gripper(self, pulse_us):
        """抓取任务里夹爪指令已被确认：闭合 → 方块随夹爪；夹持中张开 → 松爪落点。"""
        with self._lock:
            plan, held = self._plan, self._held
            if pulse_us <= HELD_CLOSE_MAX_US:
                if plan.target_center_mm is not None:
                    self._set_held("held", color=plan.target_color,
                                   source_center_mm=plan.target_center_mm,
                                   release_joints_deg=None)
            elif pulse_us >= HELD_OPEN_MIN_US and held is not None and held.state == "held":
                self._set_held("released", release_joints_deg=self._angles)

    def note_source_check(self, state):
        """抬升后原位复查：仍有方块（present）说明没夹走，画回原位。"""
        with self._lock:
            if state == "present" and self._held is not None and self._held.state == "held":
                self._set_held("at_source")

    # ------------------------------------------------------------------ 视觉闭环状态
    def servo_state(self) -> Optional[ServoState]:
        with self._lock:
            return self._servo

    def start_servo(self, *, steps, color, planned_center_mm):
        with self._lock:
            self._servo_seq += 1
            center = None if planned_center_mm is None else tuple(float(v) for v in planned_center_mm)
            self._servo = ServoState(
                self._servo_seq, True, "running", "APPROACH", "start", "等待板端第一帧", 0, int(steps),
                color, center, None, None, None, None, None, None, None, None, time.time(), False, False, 0)

    def publish_servo(self, event, reason, *, estimate_center_mm=None):
        """板端一帧事件 → 显示状态。只转述板端判断，不在电脑端另做控制决策。"""
        def pair(value):
            return None if value is None else tuple(float(v) for v in value)

        with self._lock:
            previous = self._servo
            if previous is None:
                return
            self._servo_seq += 1
            state = str(event.get("s") or previous.state)
            box = event.get("box")
            error = pair(event.get("e"))
            feature = None
            if box is not None and error is not None:
                feature = (box[0] + box[2] / 2.0 - error[0], box[1] - error[1])
            estimate = (previous.estimate_center_mm if estimate_center_mm is None
                        else tuple(float(v) for v in estimate_center_mm))
            self._servo = replace(
                previous, seq=self._servo_seq, state=state, why=str(event.get("why")), reason=str(reason),
                step=int(event.get("k", previous.step)),
                estimate_center_mm=estimate, estimate_age_ms=event.get("age"),
                offset_mm=pair(event.get("off")) or previous.offset_mm,
                target_offset_mm=pair(event.get("d")) or previous.target_offset_mm,
                error_px=error, box=None if box is None else tuple(box), feature_target=feature,
                board_t_ms=event.get("t"), received_at=float(event.get("pc_time") or time.time()),
                approach_allowed=state == "APPROACH" and box is not None and event.get("why") in ("adv", "final"),
                close_allowed=False, frames=previous.frames + 1)

    def finish_servo(self, status, reason):
        with self._lock:
            if self._servo is None:
                return
            self._servo_seq += 1
            self._servo = replace(self._servo, seq=self._servo_seq, running=False, status=str(status),
                                  reason=str(reason), approach_allowed=False,
                                  close_allowed=status == "converged")

    def clear_servo(self):
        with self._lock:
            if self._servo is not None:
                self._servo_seq += 1
                self._servo = None

    # ------------------------------------------------------------------ 板端跟踪（视觉伺服双模式）
    def track_state(self) -> Optional[TrackState]:
        with self._lock:
            return self._track

    def start_track(self, mode, color, settings):
        with self._lock:
            self._track_seq += 1
            self._track = TrackState(self._track_seq, str(mode), True, False, "running", "SEARCH", "start",
                                     "等待板端第一帧", color, dict(settings or {}), None, None, None, None, None,
                                     None, None, None, None, time.time(), 0)

    def publish_track(self, event, reason):
        """板端一帧事件 → 显示状态（只转述）。"""
        def values(key):
            value = event.get(key)
            return None if value is None else tuple(float(v) for v in value)

        with self._lock:
            previous = self._track
            if previous is None or not previous.running:
                return
            self._track_seq += 1
            self._track = replace(
                previous, seq=self._track_seq, accepting=True, state=str(event.get("s") or previous.state),
                why=str(event.get("why")), reason=str(reason),
                estimate_mm=values("X") or previous.estimate_mm,
                standoff_mm=None if event.get("d") is None else float(event["d"]),
                error_px=values("e"), box=values("box"), offset_mm=values("off"),
                joints_deg=values("q") or previous.joints_deg,
                command_deg=values("cmd") or previous.command_deg, rate=event.get("fb") or previous.rate,
                board_t_ms=event.get("t"), age_ms=event.get("age"),
                received_at=float(event.get("pc_time") or time.time()), frames=previous.frames + 1)

    def finish_track(self, status, reason, result=None):
        with self._track_io_lock:          # 之后不再往串口写暂停 / 继续
            with self._lock:
                if self._track is None:
                    return
                self._track_seq += 1
                self._track = replace(self._track, seq=self._track_seq, running=False, accepting=False,
                                      status=str(status), reason=str(reason), result=result)

    def clear_track(self):
        with self._lock:
            if self._track is not None:
                self._track_seq += 1
                self._track = None

    def _track_command(self, byte, label):
        with self._track_io_lock:
            with self._lock:
                track, port = self._track, self._task_port
            if track is None or not track.running or not track.accepting or port is None:
                return False, "板端跟踪没有在运行（只有跟踪阶段能%s）" % label
            try:
                port.write(byte)
            except Exception as error:
                return False, "%s指令未发出：%s" % (label, error)
        self.logs.add("[SYSTEM] %s：已通知板端（%s）" % (label, track.mode))
        return True, "已%s；板端下一帧生效" % label

    def pause_track(self) -> tuple:
        """暂停：板端照常取帧、给主控发保持包，只是不发新目标（臂原地保持）；暂停时间不计入时长。"""
        from tools.servo.servo_modes import PAUSE
        return self._track_command(PAUSE, "暂停")

    def resume_track(self) -> tuple:
        from tools.servo.servo_modes import RESUME
        return self._track_command(RESUME, "继续")

    def start_visual_servo(self, mode: str, settings, place_joints_deg=None) -> tuple:
        """视觉伺服两种模式（工作台“视觉伺服”页）。共用板端跟踪闭环，各自的任务、阶段与退出逻辑：

        * grasp（模式 A）：auto_grasp 临时放行抓取，主观察位起板端跟踪一路收到夹取位、原地闭合（acquire="servo"）；
        * hold（模式 B）：servo_modes.run_hold 保持距离追踪，全程不闭合夹爪，结束回主观察位。
        同一时刻只能有一个独占任务（_start_task 拒绝第二个），两个控制器不会同时向机械臂发指令。"""
        try:
            from tools.grasp import auto_grasp
            from tools.servo import servo_modes
            from cli.task_logger import grasp_stages
            from workbench import grasp_hooks
        except ImportError as error:
            return False, "视觉伺服依赖未安装：%s" % error
        if mode not in servo_modes.MODE_LABELS:
            return False, "模式必须是 grasp / hold"
        if not isinstance(settings, servo_modes.TrackSettings):
            try:
                settings = servo_modes.settings_from(settings or {})
            except (TypeError, ValueError) as error:
                return False, "参数无效：%s" % error
        problems = settings.problems(mode)
        if problems:
            return False, "参数不合格：%s" % "；".join(problems)
        at_source = mode == servo_modes.MODE_GRASP and place_joints_deg == "source"
        if at_source:
            place_joints_deg = None
        elif mode == servo_modes.MODE_GRASP:
            if place_joints_deg is None:
                return False, "视觉伺服抓取需要放置位置（原位、格号或纸面 x y）"
            place_joints_deg = tuple(float(value) for value in place_joints_deg)
            if len(place_joints_deg) != 6:
                return False, "放置关节角必须是 6 个数值"
            problems = auto_grasp.place_joint_problems(place_joints_deg)
            if problems:
                return False, "放置角超出关节限位：%s" % "；".join(problems)
        elif place_joints_deg is not None:
            return False, "保持距离追踪不搬运、不需要放置位置"
        missing = grasp_hooks.missing_hook_points(auto_grasp) + grasp_hooks.missing_track_points()
        if missing:
            return False, "接口已变化，工作台挂钩缺失：%s" % "、".join(missing)
        try:
            auto_grasp.require_operator_override_evidence()
            auto_grasp.require_no_board_alignment_hold()
        except Exception as error:
            return False, "未开始：%s" % error
        color = settings.color.upper()
        title = "%s · %s" % (color, servo_modes.MODE_LABELS[mode])
        if mode == servo_modes.MODE_GRASP:
            stages = tuple(grasp_stages(True, True))
        else:
            # (代码, 中文名) 对：任务卡按对解包。10-24 只传了代码，任务卡出错把整个渲染线程带停，3D 从此不再更新
            stages = tuple(servo_modes.HOLD_STAGES)

        def operation(port, emit, on_stage):
            self.clear_plan()
            self.clear_held()
            self.clear_servo()
            self.clear_track()
            try:
                if mode == servo_modes.MODE_GRASP:
                    with grasp_hooks.observe_grasp(self, auto_grasp, color, on_stage), \
                            grasp_hooks.observe_tracking(self, mode, color, settings, motion=False):
                        record = auto_grasp.run(
                            self.cli.port, color, execute=True, operator_override=True,
                            place_joints_deg=place_joints_deg, port=port, emit=emit, log_mode="NORMAL",
                            log_color=False, log_stream=self.logs, acquire="servo", track_settings=settings,
                            place_at_source=at_source)
                    summary = "结果：%s" % record.get("result", record.get("status", "完成"))
                    if record.get("status") not in (None, "completed"):
                        raise TaskIncomplete(summary)
                    return summary
                with grasp_hooks.observe_tracking(self, mode, color, settings, motion=True):
                    record = servo_modes.run_hold(port, settings, emit=emit, on_stage=on_stage)
                result = record.get("result") or {}
                return "追踪结束（%s），%s Hz，已回主观察位" % (result.get("status"), result.get("hz"))
            except BaseException as error:
                self.update_plan("failed", message="任务停止：%s" % error)
                raise
            finally:
                if self.plan_state().status != "failed":
                    self.clear_plan()

        return self._start_task(title, stages, operation)

    def start_tele(self, settings, channel, on_event=None) -> tuple:
        """主动臂真机跟随：独占串口跑 tele_stream.run_session，帧由调用方经 channel 发，实测关节进 3D。"""
        from tools.servo import tele_stream

        problems = settings.problems()
        if problems:
            return False, "参数不合格：%s" % "；".join(problems)

        def operation(port, emit, on_stage):
            self.clear_plan()
            self.clear_held()
            self.clear_servo()
            self.clear_track()

            def event(ev):
                if ev.get("q"):
                    self._publish_angles([value / 10.0 for value in ev["q"]], "task")
                if on_event is not None:
                    on_event(ev)

            record = tele_stream.run_session(port, settings, channel, emit=emit, on_stage=on_stage, on_event=event)
            result = record.get("result") or {}
            where = "臂停在原地" if record.get("status") == "stopped_in_place" else "已回主观察位"
            return "跟随结束（%s），%s" % (tele_stream.WHY_LABELS.get(result.get("why"), result.get("why")), where)

        return self._start_task("主动臂真机跟随", tele_stream.STAGES, operation)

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
        self._hold_prewarm()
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
            self._task_port = port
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

    def _on_incomplete(self):
        """任务正常返回但未走完：把第一个被跳过的阶段标为失败位置（收尾阶段已执行）。"""
        with self._lock:
            task = self._task
            if task is None or task.failure_recorded:
                return
            done = set(task.completed) | ({task.current} if task.current else set())
            keys = [stage[0] if isinstance(stage, tuple) else stage for stage in task.stages]
            skipped = next((key for key in keys if key not in done), None)
            self._task = replace(task, failed_stage=skipped, failure_recorded=True)

    def _task_worker(self, port, operation):
        outcome, message = "aborted", ""
        try:
            message = operation(port, self._task_emit, self._on_stage) or "完成"
            outcome = "completed"
        except KeyboardInterrupt:
            self._on_failure()
            outcome, message = "cancelled", "已取消；剩余动作已中止，请现场确认机械臂状态"
        except TaskIncomplete as error:
            self._on_incomplete()
            message = str(error)
        except BaseException as error:  # 任务内部已记录详细日志
            self._on_failure()
            message = "%s: %s" % (type(error).__name__, error)
        finally:
            with self._track_io_lock:
                with self._lock:
                    self._task_port = None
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
        if getattr(self, "_cancel_sent_for", None) is thread:
            # 已经请求过：板端正在减速停下 / 退出流式，再发一次会打断它（10-24 实机停止按了两次）
            return True, "正在停止，请等机械臂停稳"
        self._cancel_sent_for = thread
        # 与 CLI 中按 Ctrl+C 等价：在任务线程抛出 KeyboardInterrupt，
        # auto_grasp 会执行 recover() 并停止后续动作。
        result = ctypes.pythonapi.PyThreadState_SetAsyncExc(
            ctypes.c_ulong(thread.ident), ctypes.py_object(KeyboardInterrupt))
        if result != 1:
            return False, "取消信号未送达任务线程"
        return True, "已请求取消；当前动作结束后停止"


__all__ = ["RobotLink", "Snapshot", "TaskState", "TrackState", "LogEntry", "CommandResult",
           "command_risk", "FRESH_S", "STALE_S", "RISK_READ", "RISK_CONTROL",
           "RISK_MOTION", "RISK_MAINTENANCE", "RISK_EMERGENCY"]
