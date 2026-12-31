"""Dummy Robot CLI: stable interactive UI over the K230 COM11 UART."""

from __future__ import annotations

import argparse
import codecs
import os
import re
import sys
import threading
import time
from collections import deque
from pathlib import Path
from typing import Callable, Deque, Optional

from .command import (
    CLEAR,
    CONTROL,
    DEMO,
    EMPTY,
    EXIT,
    HELP,
    GRASP,
    GRASP6D,
    help_text,
    INVALID,
    REOPEN,
    SEND,
    CommandParser,
)
from .logger import (
    DEBUG,
    ERROR,
    HEARTBEAT,
    INFO,
    K230,
    ROBOT,
    SUCCESS,
    USER,
    VISION,
    WARNING,
    CliLogger,
    DEVICE_LOG_RE,
    RESET,
    COLORS,
    terminal_supports_ansi,
)
from .events import HeartbeatCoalescer
from .history import CommandHistory
from .k230_protocol import K230RpcProtocol
from .session import RequestTracker
from .terminal import InteractiveTerminal
from .task_logger import TaskLogger


class SerialLineFramer:
    """Turn arbitrary UART byte chunks into CR/LF-independent text lines."""

    def __init__(self, emit: Callable[[str], None]):
        self.emit = emit
        self.decoder = codecs.getincrementaldecoder("utf-8")("replace")
        self.pending = ""
        self.last_was_cr = False

    def feed(self, data: bytes) -> None:
        for char in self.decoder.decode(data):
            if char == "\r":
                self.emit(self.pending)
                self.pending = ""
                self.last_was_cr = True
            elif char == "\n":
                if not self.last_was_cr:
                    self.emit(self.pending)
                    self.pending = ""
                self.last_was_cr = False
            else:
                self.last_was_cr = False
                self.pending += char
                if len(self.pending) >= 8192:
                    self.emit(self.pending)
                    self.pending = ""

    def flush(self) -> None:
        tail = self.decoder.decode(b"", final=True)
        if tail:
            self.pending += tail
        if self.pending:
            self.emit(self.pending)
            self.pending = ""


# 实机事件日志。只有真实串口才写入；模拟器/测试注入的串口不写，避免模拟数据混进实机记录。
EVENT_LOG_PATH: Optional[Path] = (
    Path(__file__).resolve().parents[1] / "calibration_data" / "cli_events.log")
_REAL_SERIAL_ONLY = object()

_VERBOSE_VISION_MARKERS = (
    "状态/过滤/耗时=", "原始候选=", "过滤后=", "填充率=", "中心估计=",
    "LAB=", "来源=", "框=(", "像素=",
)


def _is_verbose_vision_diagnostic(record):
    """识别旧版 Vision 的逐帧诊断；原文仍由 trace 写入文件。"""
    if record.kind not in (VISION, K230):
        return False
    text = str(record.text)
    return any(marker in text for marker in _VERBOSE_VISION_MARKERS)


_GRIPPER_PULSE_RE = re.compile(r"(?:last_cli_pulse_us['\"]:\s*|pulse=)(\d+)")
_GRIPPER_STATE_RE = re.compile(r"['\"]state['\"]:\s*['\"]([^'\"]+)['\"]")


def _brief_rpc_result(frame):
    """One useful terminal line; the complete response stays in the trace."""
    label = frame.label or "命令"
    result = str(frame.data.get("result", "")).strip()
    if label.lower() == "hand status":
        state = _GRIPPER_STATE_RE.search(result)
        if state:
            if state.group(1).startswith("pulse="):
                return "%s：PWM 开启，当前 %s µs" % (
                    label, state.group(1)[len("pulse="):-len("us")])
            return "%s：%s" % (label, state.group(1))
    if label.lower().startswith("hand "):
        pulse = _GRIPPER_PULSE_RE.search(result)
        if pulse:
            return "%s：夹爪脉宽 %s µs 已设置；夹持未验证" % (
                label, pulse.group(1))
        return "%s：K230 已返回；夹爪状态请用 hand status 查看" % label
    if label.lower().startswith(("robot ", "movej ", "movel ", "joint ",
                                 "tuning ", "emergency-stop")):
        return "%s：K230 已返回%s；动作是否完成需现场确认" % (
            label, " %s" % result if result and len(result) <= 16 else "")
    if result and (len(result) <= 180 or label.lower().endswith(" status")):
        return "%s：%s" % (label, result)
    return "%s：K230 已返回；详情见日志" % label


class SerialConnection:
    """Small non-blocking pyserial wrapper with one background reader."""

    def __init__(self, port: str, baudrate: int,
                 on_line: Callable[[str], None],
                 on_disconnect: Callable[[str], None],
                 on_idle: Optional[Callable[[], None]] = None,
                 serial_factory=None):
        self.port = port
        self.baudrate = baudrate
        self.on_line = on_line
        self.on_disconnect = on_disconnect
        self.on_idle = on_idle
        self.serial_factory = serial_factory
        self.serial = None
        self._lent = None  # take_exclusive 借出的串口对象，交还前不允许重开
        self._stop = threading.Event()
        self._write_lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None

    @property
    def connected(self) -> bool:
        return bool(self.serial is not None and
                    getattr(self.serial, "is_open", True) and
                    not self._stop.is_set())

    def open(self) -> None:
        if self._lent is not None:
            raise RuntimeError("串口已交给独占任务，任务结束前不能重开")
        self.close()
        factory = self.serial_factory
        if factory is None:
            import serial
            connection = serial.Serial(port=None, baudrate=self.baudrate,
                                       timeout=0.1, write_timeout=1.0)
            connection.dtr = False
            connection.rts = False
            connection.port = self.port
            connection.open()
            self.serial = connection
        else:
            self.serial = factory(port=self.port, baudrate=self.baudrate,
                                  timeout=0.1, write_timeout=1.0)
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._reader_loop,
            name="dummy-cli-serial-reader",
            daemon=True,
        )
        self._thread.start()

    def _reader_loop(self) -> None:
        framer = SerialLineFramer(self.on_line)
        try:
            while not self._stop.is_set():
                waiting = int(getattr(self.serial, "in_waiting", 0) or 0)
                data = self.serial.read(max(1, min(waiting, 512)))
                if data:
                    framer.feed(data)
                elif self.on_idle is not None:
                    self.on_idle()
        except Exception as error:  # serial backends use platform-specific errors
            if not self._stop.is_set():
                self._stop.set()
                self.on_disconnect("%s: %s" % (type(error).__name__, error))
        finally:
            framer.flush()

    def send_line(self, line: str) -> None:
        if not self.connected:
            raise RuntimeError("串口未连接")
        payload = line.encode("utf-8") + b"\r"
        with self._write_lock:
            # K230 friendly REPL can lose bytes from a long USB UART burst
            # while Vision is running. Keep the pacing used by the uploader.
            for offset in range(0, len(payload), 32):
                chunk = payload[offset:offset + 32]
                written = self.serial.write(chunk)
                if written != len(chunk):
                    raise IOError("串口命令未完整写入")
                self.serial.flush()
                if offset + 32 < len(payload):
                    time.sleep(0.003)

    def send_control(self, char: str) -> None:
        if not self.connected:
            raise RuntimeError("串口未连接")
        with self._write_lock:
            self.serial.write(char.encode("latin-1"))
            self.serial.flush()

    def take_exclusive(self):
        """Stop the reader without closing/resetting the physical connection."""
        if not self.connected:
            raise RuntimeError("串口未连接")
        self._stop.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=2)
            if thread.is_alive():
                self._stop.clear()
                raise RuntimeError("串口读线程尚未退出，无法交接")
        self._thread = None
        self._lent = self.serial
        return self.serial

    def release_exclusive(self) -> None:
        lent, self._lent = self._lent, None
        if self.serial is None or not getattr(self.serial, "is_open", True):
            raise RuntimeError("抓取任务结束后串口已关闭，请输入 reopen")
        if lent is not None and self.serial is not lent:
            raise RuntimeError("任务期间串口被重新打开，交还的句柄已失效")
        if self._thread is not None and self._thread.is_alive():
            # 已有读线程时再起一个会让两个线程抢读同一串口、把每行拆碎。
            raise RuntimeError("串口读线程仍在运行，拒绝重复启动")
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader_loop,
                                        name="dummy-cli-serial-reader", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        current = self.serial
        self.serial = None
        self._lent = None
        if current is not None:
            try:
                current.close()
            except Exception:
                pass
        thread = self._thread
        # 另一线程可能刚创建读线程还没 start（任务交还串口时正好关闭）：未启动的线程
        # 不能 join；它启动后会看到 _stop 已置位并立即退出。
        if (thread is not None and thread.ident is not None and
                thread is not threading.current_thread()):
            thread.join(timeout=0.5)
        self._thread = None


class DummyCli:
    def __init__(self, port: str, baudrate: int, *, color: Optional[bool],
                 show_banner: bool = True, stream=sys.stdout,
                 input_stream=sys.stdin, serial_factory=None,
                 heartbeat_interval: float = float("inf"),
                 history_file: Optional[str] = None,
                 persist_history: bool = True,
                 log_mode: str = "NORMAL", rpc_observer=None,
                 quiet_labels=(), event_log_path=_REAL_SERIAL_ONLY):
        self.port = port
        self.baudrate = baudrate
        self.logger = CliLogger(color=color, stream=stream)
        self.log_mode = str(log_mode).upper()
        terminal_ansi = terminal_supports_ansi(stream)
        prompt_prefix = COLORS[USER] if self.logger.color else ""
        prompt_suffix = RESET if self.logger.color else ""
        history_store = (CommandHistory(history_file)
                         if persist_history else None)
        self.terminal = InteractiveTerminal(
            stream=stream,
            input_stream=input_stream,
            ansi=terminal_ansi,
            prompt="CMD > ",
            prompt_prefix=prompt_prefix,
            prompt_suffix=prompt_suffix,
            history_store=history_store,
        )
        self.ui_log = TaskLogger(
            self.terminal.write_event, mode=self.log_mode,
            color=self.logger.color, stream=stream,
            file_path=(EVENT_LOG_PATH if serial_factory is None else None)
            if event_log_path is _REAL_SERIAL_ONLY else event_log_path)
        self.heartbeat = HeartbeatCoalescer(heartbeat_interval)
        self.rpc = K230RpcProtocol()
        self.rpc_observer = rpc_observer
        self.quiet_labels = frozenset(quiet_labels)
        self.session = RequestTracker()
        self.parser = CommandParser()
        self.show_banner = show_banner
        self._sent: Deque[str] = deque(maxlen=8)
        self._sent_lock = threading.Lock()
        self.link = SerialConnection(
            port,
            baudrate,
            self._on_serial_line,
            self._on_disconnect,
            self._on_serial_idle,
            serial_factory=serial_factory,
        )

    def _event(self, kind: str, message: str) -> None:
        category, level = {
            HEARTBEAT: ("STATUS", "INFO"),
            INFO: ("SYSTEM", "INFO"),
            SUCCESS: ("SYSTEM", "SUCCESS"),
            VISION: ("VISION", "INFO"),
            ROBOT: ("MOTION", "INFO"),
            WARNING: ("SYSTEM", "WARNING"),
            ERROR: ("SYSTEM", "ERROR"),
            DEBUG: ("SYSTEM", "DEBUG"),
            K230: ("SYSTEM", "INFO"),
        }.get(kind, ("SYSTEM", "INFO"))
        self.ui_log.event(category, message, level=level,
                          essential=kind == SUCCESS)

    def _last_sent(self) -> str:
        with self._sent_lock:
            return self._sent[-1] if self._sent else ""

    def _on_serial_line(self, line: str) -> None:
        normalized = self.logger.normalize_serial_line(line, self._last_sent())
        if normalized is not None:
            frame = self.rpc.parse_line(normalized)
            # 工作台的高频遥测帧不写入 trace 文件，避免日志按 MB/小时增长。
            if frame is None or frame.label not in self.quiet_labels:
                self.ui_log.trace("UART RX | " + normalized)
            if frame is not None:
                # 工作台按匹配的回执决定是否继续回位。错标或迟到的帧不能释放通道。
                if (self.rpc_observer is not None and frame.phase not in ("HELLO", "UNAVAILABLE")
                        and not self.session.expects(frame)):
                    self._event(WARNING, "忽略与当前请求不匹配或已过期的 K230 回执")
                    return
                updates = self.session.handle(frame)
                if self.rpc_observer is not None:
                    try:
                        self.rpc_observer(frame)
                    except Exception:
                        pass
                if frame.label in self.quiet_labels:
                    return
                if (frame.phase == "RETURNED" and
                        str(frame.data.get("result", "")).strip() == "False"):
                    self._event(WARNING, "%s：K230 返回 False；控制操作未获确认" % frame.label)
                    return
                if self.log_mode == "DEBUG":
                    for update in updates:
                        self._event(update.kind, update.message)
                elif frame.phase == "RETURNED" and any(
                        update.kind == SUCCESS for update in updates):
                    self._event(SUCCESS, _brief_rpc_result(frame))
                elif frame.phase not in ("HELLO", "STARTED"):
                    for update in updates:
                        self._event(update.kind, update.message)
                return
            if normalized.strip().startswith("SyntaxError:"):
                updates = self.session.fail_repl_syntax()
                for update in updates:
                    self._event(update.kind, update.message)
                if updates:
                    return
            record = self.logger.classify(normalized)
            # 设备尚未热更新时也保持简洁终端。完整原文已在上面的 trace
            # 文件日志中保留；DEBUG 模式仍用于现场逐帧排查。
            if self.log_mode != "DEBUG" and _is_verbose_vision_diagnostic(record):
                return
            if record.kind == HEARTBEAT:
                decision = self.heartbeat.process(record.text)
                if not decision.emit:
                    return
                record = type(record)(record.kind, decision.text)
            display_text = DEVICE_LOG_RE.sub("", record.text, count=1).strip()
            self._event(record.kind, display_text or record.text)

    def _on_serial_idle(self) -> None:
        for update in self.session.expire():
            self._event(update.kind, update.message)

    def _on_disconnect(self, reason: str) -> None:
        self.heartbeat.reset()
        self.session.reset()
        self._event(ERROR, "串口已断开：%s；检查线缆后输入 reopen" % reason)

    def _banner(self) -> None:
        connected = self.link.connected
        dot = "●"
        status = "%s 已连接" % dot if connected else "%s 未连接" % dot
        lines = [
            "========================================",
            " Dummy Robot CLI Tool",
            "",
            " 设备：K230 -> Dummy V2",
            " 串口：%s @ %d" % (self.port, self.baudrate),
            " 状态：%s" % status,
            "========================================",
        ]
        kind = INFO if connected else ERROR
        self.terminal.write_event(self.logger.paint(kind, "\n".join(lines)))

    def _open(self) -> bool:
        self.session.reset()
        with self._sent_lock:
            self._sent.clear()
        try:
            self.link.open()
        except Exception as error:
            # pyserial 在 Windows 上会把系统异常包在 SerialException 文本里。
            if isinstance(error, FileNotFoundError) or "FileNotFoundError" in str(error):
                hint = "系统未找到该串口，请检查 USB 连接、集线器和端口号"
            elif isinstance(error, PermissionError) or "PermissionError" in str(error):
                hint = "串口访问被拒绝，请检查设备是否掉线或被其他程序占用"
            else:
                hint = "请检查串口和设备状态"
            self._event(ERROR, "无法打开 %s：%s；%s" % (self.port, error, hint))
            return False
        self._event(INFO, "串口已连接；输入 help 查看命令，输入 repl cancel 清除 ... 状态")
        self.heartbeat.reset()
        handshake = self.rpc.handshake_source()
        try:
            with self._sent_lock:
                self._sent.append(handshake)
            self.link.send_line(handshake)
        except Exception as error:
            self._event(WARNING, "结构化通道探测失败，继续使用兼容模式：%s" % error)
        return True

    def _send(self, display_command: str, payload: str) -> bool:
        if self.session.has_active():
            self._event(
                WARNING,
                "上一条结构化请求尚未结束；为避免指令排队，本次命令未发送。"
                "如确认需要中断，请输入 repl cancel",
            )
            return False

        request = None
        wire_payload = payload
        if self.session.rpc_available is True:
            request = self.session.begin(display_command)
            wrapped = self.rpc.wrap_call(
                request.request_id, display_command, payload)
            if wrapped is not None:
                wire_payload = wrapped
                self.session.mark_sent(request.request_id)
            else:
                self.session.cancel(request.request_id)
                request = None

        if request is None or self.log_mode == "DEBUG":
            self.terminal.write_event(self.logger.format_user(display_command))
        try:
            with self._sent_lock:
                self._sent.append(wire_payload)
            self.link.send_line(wire_payload)
        except Exception as error:
            if request is not None:
                self.session.cancel(request.request_id)
            self._event(ERROR, "命令发送失败：%s" % error)
            return False
        if request is not None and self.log_mode == "DEBUG":
            self._event(
                INFO, "请求#%04d 已发送：%s" %
                (request.request_id, display_command))
        return True

    def _run_grasp(self, payload: str) -> None:
        """Run synchronously with exclusive UART ownership; Ctrl+C stays live."""
        try:
            from tools.grasp.auto_grasp import (execution_status, require_execution_evidence,
                                                require_operator_override_evidence, run)
        except ImportError as error:
            self._event(ERROR, "抓取依赖未安装：%s；请安装 numpy scipy pyserial" % error)
            return
        if payload == "status":
            state = execution_status()
            self._event(INFO, "支持 red/blue/skin/yellow/green，方块边长 25 mm")
            if state["execution_allowed"]:
                self._event(SUCCESS, "本地抓取验收配置有效，执行前仍检查实时目标和路径")
            for reason in state["block_reasons"]:
                self._event(WARNING, reason)
            if state["operator_override_available"]:
                self._event(WARNING, "全域包络尚未实物验收；使用 grasp override <颜色> <J1> <J2> <J3> <J4> <J5> <J6>")
            elif state["operator_override_block_reason"]:
                self._event(WARNING, "临时放行不可用：" + state["operator_override_block_reason"])
            return
        if self.session.has_active():
            self._event(WARNING, "上一条请求尚未结束，本次抓取命令未发送")
            return
        parts = payload.split()
        mode, color = parts[:2]
        place_joints_deg = tuple(float(value) for value in parts[2:8]) if mode == "override" else None
        if mode == "execute":
            try:
                require_execution_evidence()
            except Exception as error:
                self._event(ERROR, "抓取未开始：%s；输入 grasp status 查看条件" % error)
                return
        elif mode == "override":
            try:
                require_operator_override_evidence()
            except Exception as error:
                self._event(ERROR, "临时放行未开始：%s" % error)
                return
            from tools.grasp.auto_grasp import place_joint_problems
            problems = place_joint_problems(place_joints_deg)
            if problems:
                self._event(ERROR, "临时放行未开始：放置角超出关节限位：%s" % "；".join(problems))
                return
        exclusive = False
        run_started = False
        try:
            port = self.link.take_exclusive()
            exclusive = True
            run_started = True
            run(self.port, color, execute=mode != "preview",
                         operator_override=mode == "override",
                         place_joints_deg=place_joints_deg, port=port,
                         emit=self.terminal.write_event, log_mode=self.log_mode,
                         log_color=self.logger.color, log_stream=self.terminal.stream)
        except KeyboardInterrupt:
            if not run_started:
                self._event(WARNING, "任务已中断；保持处理结果需现场确认")
        except Exception as error:
            if not getattr(error, "_grasp_logged", False):
                self._event(ERROR, "抓取任务停止：%s" % error)
        finally:
            if exclusive:
                try:
                    self.link.release_exclusive()
                except Exception as error:
                    self._event(ERROR, str(error))

    def _run_grasp6d(self, payload: str) -> None:
        """Borrow UART exclusively for a read-only, same-frame 6D preview."""
        from tools.grasp.pose6d_workflow import local_status, run_preview
        if payload == "status":
            for reason in local_status()["block_reasons"]:
                self._event(WARNING, reason)
            return
        if self.session.has_active():
            self._event(WARNING, "上一条请求尚未结束，6D 预览未开始")
            return
        exclusive = False
        try:
            borrowed = self.link.take_exclusive()
            exclusive = True
            result = run_preview(self.port, port=borrowed,
                                 emit=lambda message: self._event(INFO, message))
            if not result["preview_valid"]:
                self._event(WARNING, "6D 纸面预览未通过，详见保存的证据")
        except Exception as error:
            self._event(ERROR, "6D 纸面预览停止：%s" % error)
        finally:
            if exclusive:
                try:
                    self.link.release_exclusive()
                except Exception as error:
                    self._event(ERROR, str(error))

    def run(self) -> int:
        if not self._open():
            self.ui_log.close()
            return 2
        if self.show_banner:
            self._banner()

        try:
            while True:
                try:
                    source = self.terminal.readline(
                        "CMD > ", completer=self.parser.complete)
                except KeyboardInterrupt:
                    self._event(
                        WARNING,
                        "已清除电脑端当前输入；如需中断 CanMV REPL，请输入 repl cancel",
                    )
                    continue
                except EOFError:
                    break

                parsed = self.parser.parse(source)
                if parsed.action == EMPTY:
                    continue
                if parsed.action == EXIT:
                    break
                if parsed.action == CLEAR:
                    self.terminal.clear_screen()
                    if self.show_banner:
                        self._banner()
                    continue
                if parsed.action == HELP:
                    self.terminal.write_event(
                        self.logger.paint(INFO, help_text(parsed.payload)))
                    continue
                if parsed.action == DEMO:
                    samples = (
                        (USER, "CMD > status"),
                        (HEARTBEAT, "K230在线 | Dummy已连接"),
                        (INFO, "系统已就绪"),
                        (SUCCESS, "命令已被接受"),
                        (VISION, "检测到红色方块 x=320 y=240"),
                        (ROBOT, "关节控制反馈示例"),
                        (K230, "CanMV REPL 返回：True"),
                        (DEBUG, "TX/RX 详细调试示例"),
                        (WARNING, "通信重试警告示例"),
                        (ERROR, "Dummy 断开错误示例"),
                    )
                    for kind, message in samples:
                        self._event(kind, message)
                    continue
                if parsed.action == INVALID:
                    self._event(WARNING, parsed.error)
                    continue
                if parsed.action == GRASP:
                    self._run_grasp(parsed.payload)
                    continue
                if parsed.action == GRASP6D:
                    self._run_grasp6d(parsed.payload)
                    continue
                if parsed.action == REOPEN:
                    self.link.close()
                    if self._open() and self.show_banner:
                        self._banner()
                    continue
                if parsed.action == CONTROL:
                    self.terminal.write_event(self.logger.format_user("repl cancel"))
                    try:
                        self.link.send_control(parsed.payload)
                        self.session.clear_requests()
                        self._event(
                            WARNING,
                            "已发送 Ctrl+C，并清除电脑端待处理请求记录")
                    except Exception as error:
                        self._event(ERROR, "控制字符发送失败：%s" % error)
                    continue
                if parsed.action == SEND:
                    self._send(source, parsed.payload)
        finally:
            self.link.close()
            self._event(INFO, "Dummy Robot CLI 已退出，串口已释放")
            self.ui_log.close()
        return 0


def build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="K230 + Dummy V2 彩色交互串口 CLI")
    parser.add_argument("port", nargs="?", default="COM11",
                        help="串口名称，默认 COM11")
    parser.add_argument("--baud", type=int, default=115200,
                        help="波特率，默认 115200")
    parser.add_argument("--no-color", action="store_true",
                        help="禁用 ANSI 颜色并使用纯文本降级")
    parser.add_argument("--log-level", choices=("quiet", "normal", "debug"),
                        default=os.environ.get("DUMMY_LOG", "normal").lower(),
                        help="终端日志模式：quiet、normal、debug（或 DUMMY_LOG）")
    parser.add_argument("--no-banner", action="store_true",
                        help="不显示启动横幅")
    parser.add_argument(
        "--heartbeat-interval", type=float, default=float("inf"),
        help="稳定心跳的显示间隔秒数，默认仅状态变化时显示；设为 0 显示每一条")
    parser.add_argument("--history-file",
                        help="自定义 UTF-8 命令历史文件路径")
    parser.add_argument("--no-history", action="store_true",
                        help="本次运行不读取或保存历史命令")
    return parser


def main(argv=None) -> int:
    args = build_argument_parser().parse_args(argv)
    cli = DummyCli(
        args.port,
        args.baud,
        color=False if args.no_color else None,
        show_banner=not args.no_banner,
        heartbeat_interval=args.heartbeat_interval,
        history_file=args.history_file,
        persist_history=not args.no_history,
        log_mode=args.log_level,
    )
    return cli.run()


if __name__ == "__main__":
    raise SystemExit(main())
