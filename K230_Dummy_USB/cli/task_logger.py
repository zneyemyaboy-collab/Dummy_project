"""Presentation-only, failure-isolated logging for a grasp task.

No robot, serial or vision operation belongs in this module.  The file sink is
best-effort and asynchronous; a broken terminal or disk cannot abort a task.
"""

from __future__ import annotations

import os
import queue
import re
import sys
import threading
import traceback
from datetime import datetime
from functools import wraps
from pathlib import Path
from .gripper_settings import GRASP_PULSE_US


CATEGORIES = frozenset(("SYSTEM", "VISION", "TARGET", "CHECK", "MOTION",
                        "GRIPPER", "SAFETY", "RECORD", "ACTION", "STATUS"))
LEVELS = frozenset(("DEBUG", "INFO", "SUCCESS", "NOTE", "WARNING",
                    "ERROR", "CRITICAL"))
SYMBOL = {"DEBUG": "·", "INFO": "→", "SUCCESS": "✓", "NOTE": "ℹ",
          "WARNING": "⚠", "ERROR": "✖", "CRITICAL": "✖"}
ASCII = str.maketrans({"✓": "[OK]", "✖": "[X]", "⚠": "[!]", "→": "->",
                       "↓": "v", "↑": "^", "ℹ": "[i]", "▶": ">",
                       "⏹": "[STOP]", "═": "=", "─": "-", "·": "."})
ANSI = {"SYSTEM": "\x1b[36m", "VISION": "\x1b[34m", "TARGET": "\x1b[94m",
        "CHECK": "\x1b[35m", "MOTION": "\x1b[96m", "GRIPPER": "\x1b[33m",
        "SAFETY": "\x1b[33m", "RECORD": "\x1b[90m", "ACTION": "\x1b[1m",
        "STATUS": "\x1b[90m", "DEBUG": "\x1b[90m", "SUCCESS": "\x1b[32;1m",
        "WARNING": "\x1b[33;1m", "ERROR": "\x1b[91;1m",
        "CRITICAL": "\x1b[41;97;1m"}

COMPACT_MOTION_LABELS = {
    "抓取后抬升": "抬升",
    "带物搬运到 MoveJ 放置位": "搬运至放置位",
    "松爪后返回 resting": "返回 RESTING",
}


def _one_line(value):
    return " ".join(str(value).split())


def _compact_record_reference(record_path):
    """Show a searchable 16-hex run ID; preserve the full name in the file."""
    if not record_path:
        return "记录=未保存"
    name = Path(record_path).name
    match = re.fullmatch(r"grasp_([0-9a-f]{32})\.json", name)
    return ("记录ID=" + match.group(1)[:16]) if match else ("记录=" + name)


def _compact_event(category, level, message, details):
    """Shorten terminal wording only; the file retains the original event."""
    message = _one_line(message)
    details = tuple(_one_line(item) for item in details)
    if category == "MOTION" and level == "INFO":
        message = message.removesuffix(" | MoveJ 指令待发送")
        message = COMPACT_MOTION_LABELS.get(message, message)
    elif category == "GRIPPER" and level == "SUCCESS":
        message = message.replace(
            "%d μs 闭合指令已确认，未验证物体是否夹持" % GRASP_PULSE_US,
            "闭合指令已确认 | 夹持未验证").replace(
            "2000 μs 张开指令已确认，物体落位未复核",
            "松爪指令已确认 | 落位未验证")
    elif category == "SAFETY" and level == "WARNING":
        if message.endswith(" 尚未完成全工作空间实测，当前为操作者临时放行"):
            message = message.replace(
                " 尚未完成全工作空间实测，当前为操作者临时放行",
                " 临时放行（全工作空间未实测）")
            details = tuple(item.replace("执行期间 Ctrl+C 可中止后续动作",
                                         "Ctrl+C 可中止") for item in details)
        elif message == "放置位位于已标定区域之外":
            message = "放置位超出标定区"
            details = ("板面净空已校验；外部接收区未校验，需现场确认",)
    elif category == "VISION" and level == "SUCCESS":
        message = message.replace(" | XYZ=", " | Board XYZ=").replace(
            "轮廓误差=", "拟合误差=")
    return message, details

STAGES_PREVIEW = (("DETECT", "目标检测"), ("PLAN", "坐标解析"),
                  ("VISION_STOP", "停止视觉"), ("RECORD", "保存记录"))
STAGES_EXECUTE = (("DETECT", "目标检测"), ("PLAN", "坐标解析"),
                  ("CHECK", "抓取前检查"), ("VERIFY", "运动前复核"),
                  ("APPROACH", "接近目标"), ("DESCEND", "闭环到夹取位"),
                  ("CLOSE", "闭合夹爪"), ("LIFT", "抬升"),
                  ("VERIFY_GRASP", "抓取结果复查"),
                  ("VISION_STOP", "停止视觉"), ("RECORD", "保存记录"))
STAGES_PLACE = STAGES_EXECUTE[:9] + (("CARRY", "搬运"),
                 ("RELEASE", "放置松爪"), ("RETURN", "返回 Resting"),
                 ("VERIFY_PLACE", "放置结果复查"), ("VISION_STOP", "停止视觉"),
                 ("RECORD", "保存记录"))


def safe_log(function):
    @wraps(function)
    def wrapped(self, *args, **kwargs):
        try:
            return function(self, *args, **kwargs)
        except Exception:
            return None
    return wrapped


class TaskLogger:
    """One task's stage, severity and summary renderer.

    ``sink`` receives one complete rendered block (InteractiveTerminal already
    serializes and redraws input).  No log exception escapes to control code.
    """

    def __init__(self, sink=None, *, mode="NORMAL", color=False, stream=None,
                 file_path=None, stages=STAGES_PREVIEW, compact=False):
        self.sink = sink or (lambda line: print(line))
        self.mode = str(mode).upper() if str(mode).upper() in (
            "QUIET", "NORMAL", "DEBUG") else "NORMAL"
        self.stream = stream or sys.stdout
        self.color = bool(color) and os.environ.get("NO_COLOR") is None
        self.stages = tuple(stages)
        self.compact = bool(compact)
        self.current = None
        self.completed = []
        self._lock = threading.RLock()
        self._file_queue = queue.Queue(maxsize=4096) if file_path else None
        self._worker = None
        if file_path:
            try:
                self._worker = threading.Thread(target=self._write_file,
                                                args=(Path(file_path),), daemon=True,
                                                name="dummy-task-log")
                self._worker.start()
            except Exception:
                self._worker = None
                self._file_queue = None

    def _write_file(self, path):
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("a", encoding="utf-8") as output:
                while True:
                    item = self._file_queue.get()
                    if item is None:
                        return
                    output.write(item + "\n")
                    output.flush()
        except (OSError, UnicodeError):
            # Console logging remains usable when disk logging is unavailable.
            pass

    @safe_log
    def close(self):
        if self._file_queue is not None:
            try:
                self._file_queue.put_nowait(None)
            except queue.Full:
                pass
            if self._worker is not None:
                self._worker.join(timeout=.3)

    @safe_log
    def trace(self, message):
        """File-only diagnostic; safe to call from a serial reader thread."""
        if self._file_queue is None:
            return
        try:
            line = "%s [DEBUG] %s" % (
                datetime.now().isoformat(timespec="milliseconds"), message)
            self._file_queue.put_nowait(line)
        except Exception:
            pass

    def _write(self, plain, *, category=None, level="INFO", essential=False,
               terminal=True, file_plain=None):
        try:
            stamp = datetime.now()
            file_line = "\n".join(
                "%s %s" % (stamp.isoformat(timespec="milliseconds"), line)
                for line in (plain if file_plain is None else file_plain).split("\n"))
            if self._file_queue is not None:
                try:
                    self._file_queue.put_nowait(file_line)
                except queue.Full:
                    pass
            if not terminal:
                return
            if self.mode == "QUIET" and not essential and level not in (
                    "WARNING", "ERROR", "CRITICAL"):
                return
            if self.mode != "DEBUG" and level == "DEBUG":
                return
            rendered = plain
            if self.mode == "DEBUG":
                rendered = stamp.strftime("%H:%M:%S.%f")[:-3] + " " + rendered
            try:
                encoding = getattr(self.stream, "encoding", None) or "utf-8"
                rendered.encode(encoding)
            except (UnicodeError, LookupError):
                rendered = rendered.translate(ASCII)
                try:
                    rendered.encode(encoding)
                except (UnicodeError, LookupError):
                    rendered = rendered.encode(encoding, "replace").decode(encoding)
            if self.color and category:
                rendered = (ANSI.get(level, ANSI.get(category, "")) + rendered +
                            "\x1b[0m")
            with self._lock:
                self.sink(rendered)
        except Exception:
            pass

    @safe_log
    def event(self, category, message, level="INFO", *, details=(), essential=False):
        category = str(category).upper()
        level = str(level).upper()
        if category not in CATEGORIES or level not in LEVELS:
            return
        details = tuple(details)
        original_lines = ["[%s] %s %s" % (category, SYMBOL[level], message)]
        original_lines.extend("         %s" % detail for detail in details)
        file_plain = "\n".join(original_lines)
        hidden = False
        if self.compact and self.mode != "DEBUG":
            if ((category == "MOTION" and level == "SUCCESS") or
                    (category == "GRIPPER" and level == "INFO") or
                    (category == "RECORD" and level == "INFO") or
                    level == "NOTE" or
                    (category == "SYSTEM" and level == "SUCCESS" and
                     str(message).startswith("视觉服务已确认停止")) or
                    (category == "ACTION" and str(message) == "剩余动作已中止")):
                hidden = True
            message, details = _compact_event(category, level, message, details)
            rendered = "[%s] %s %s" % (category, SYMBOL[level], message)
            if details:
                rendered += " | " + " | ".join(details)
        else:
            lines = ["[%s] %s %s" % (category, SYMBOL[level], message)]
            lines.extend("         %s" % detail for detail in details)
            rendered = "\n".join(lines)
        self._write(rendered, category=category, level=level,
                    essential=essential, terminal=not hidden,
                    file_plain=file_plain)

    def system(self, msg, **kw): self.event("SYSTEM", msg, **kw)
    def vision(self, msg, **kw): self.event("VISION", msg, **kw)
    def target(self, msg, **kw): self.event("TARGET", msg, **kw)
    def check(self, msg, **kw): self.event("CHECK", msg, **kw)
    def motion(self, msg, **kw): self.event("MOTION", msg, **kw)
    def gripper(self, msg, **kw): self.event("GRIPPER", msg, **kw)
    def safety(self, msg, **kw): self.event("SAFETY", msg, **kw)
    def record(self, msg, **kw): self.event("RECORD", msg, **kw)
    def action(self, msg, **kw): self.event("ACTION", msg, **kw)
    def debug(self, msg, **kw): self.event("SYSTEM", msg, level="DEBUG", **kw)
    def success(self, cat, msg, **kw): self.event(cat, msg, level="SUCCESS", **kw)
    def warning(self, cat, msg, **kw): self.event(cat, msg, level="WARNING", **kw)
    def error(self, cat, msg, **kw): self.event(cat, msg, level="ERROR", **kw)
    def critical(self, cat, msg, **kw): self.event(cat, msg, level="CRITICAL", **kw)

    @safe_log
    def debug_exception(self, error):
        self.debug("原始异常：%s" % "".join(traceback.format_exception(
            type(error), error, error.__traceback__)))

    @safe_log
    def joint_limit_error(self, message):
        """Structure the existing exception text without changing its decision."""
        match = re.search(r"J(\d+)=(-?\d+(?:\.\d+)?)°\s*([<>])\s*"
                          r"(?:上限|下限)\s*(-?\d+(?:\.\d+)?)°", str(message))
        if not match:
            self.error("SAFETY", message)
            return
        axis, actual, operator, limit = match.groups()
        direction = "上限" if operator == ">" else "下限"
        if self.compact and self.mode != "DEBUG":
            self.error("SAFETY", "J%s 反馈 %s° %s %s°（超出 %.3f°）" % (
                axis, actual, operator, limit,
                abs(float(actual) - float(limit))))
            return
        details = ["关节    : J%s" % axis,
                   "反馈    : %s°" % actual,
                   "%s    : %s°" % (direction, limit),
                   "超出    : %.3f°" % abs(float(actual) - float(limit))]
        axes = re.search(r"六轴角度=\[([^]]+)\]°", str(message))
        if axes:
            for i, value in enumerate(axes.group(1).split(","), 1):
                details.append("J%d      %s°%s" % (
                    i, value.strip(), "  ← LIMIT" if i == int(axis) else ""))
        self.error("SAFETY", "关节反馈超限 Joint limit violation", details=details)

    @safe_log
    def start(self, target, task_label="抓取"):
        if self.compact and self.mode != "DEBUG":
            self._write("[SYSTEM] → %s %s开始" % (target, task_label),
                        category="SYSTEM", essential=True)
            return
        self._write("────────────────────────────────────────\n"
                    " DUMMY V2 · VISION GRASP\n Target : %s     Mode : %s\n"
                    "────────────────────────────────────────" % (target, self.mode),
                    essential=True)

    @safe_log
    def stage(self, key):
        try:
            index = next(i for i, (code, _) in enumerate(self.stages, 1) if code == key)
        except (StopIteration, TypeError):
            return
        if self.current == key:
            return
        if self.current is not None and self.current not in self.completed:
            self.completed.append(self.current)
        self.current = key
        self._write("[%02d/%02d] ▶ %s  %s" % (
            index, len(self.stages), self.stages[index - 1][1], key),
            category="SYSTEM", terminal=not (
                self.compact and self.mode != "DEBUG"),
            essential=(not self.compact and key in (
                "APPROACH", "CLOSE", "CARRY", "RELEASE", "RETURN")))

    @safe_log
    def status(self, **fields):
        # Low-frequency, ordinary output: no prompt cursor manipulation.
        self.event("STATUS", " | ".join("%s:%s" % item for item in fields.items()),
                   level="DEBUG")

    @safe_log
    def summary(self, result, *, reason="", robot_state="UNKNOWN",
                record_path=None, completed=(), failed_stage=None,
                target=None, vision_error_px=None, physical_grasp_verified=None,
                grasp_verdict=None, place_verdict=None,
                task_label="GRASP", vision_stopped=None):
        physical_failure = (result == "completed" and
                            (grasp_verdict == "failed" or place_verdict == "failed"))
        label = {"completed": "%s SEQUENCE COMPLETED ✓" % task_label,
                 "aborted": "%s ABORTED ✖" % task_label,
                 "cancelled": "%s CANCELLED ⏹ (操作者中断)" % task_label}.get(result, result)
        if physical_failure:
            label = "%s PHYSICAL OUTCOME FAILED ✖" % task_label
        current = next(((i, name) for i, (code, name) in enumerate(self.stages, 1)
                        if code == (failed_stage or self.current)), None)
        lines = ["════════════════════════════════════════", " " + label]
        if target:
            lines.append(" 目标        : " + str(target))
        if vision_error_px is not None:
            lines.append(" 视觉误差    : %.2f px" % vision_error_px)
        if result != "completed" and current:
            lines.append(" 失败阶段    : [%02d/%02d] %s" %
                         (current[0], len(self.stages), current[1]))
        if completed:
            lines.append(" 已完成      : " + "  ".join(completed))
        if reason:
            lines.append(" 原因        : " + str(reason))
        verdict_labels = {"success": "视觉确认成功", "likely_success": "视觉支持，未确认",
                          "released": "视觉确认已离开夹爪", "failed": "视觉判定失败",
                          "unknown": "无法判定"}
        if grasp_verdict is not None and task_label != "PREVIEW":
            lines.append(" 抓取判定    : " + verdict_labels.get(grasp_verdict, grasp_verdict))
        if place_verdict is not None and task_label != "PREVIEW":
            lines.append(" 放置判定    : " + verdict_labels.get(place_verdict, place_verdict))
        if (grasp_verdict is None and physical_grasp_verified is False and
                result == "completed"):
            lines.append(" 物体夹持    : 未经实物反馈验证")
        lines.extend((" 结果        : " + ("PHYSICAL FAILURE" if physical_failure
                                       else result.upper()),
                      " 机械臂状态  : " + robot_state,
                      " 记录        : " + (Path(record_path).name if record_path else "未保存"),
                      "════════════════════════════════════════"))
        if self.compact and self.mode != "DEBUG":
            noun = "预览" if task_label == "PREVIEW" else "抓取"
            result_cn = {"completed": "指令序列完成", "aborted": "中止",
                         "cancelled": "已取消"}.get(result, result)
            if physical_failure:
                result_cn = "实物判定失败"
            symbol = "✓" if result == "completed" and not physical_failure else "✖"
            head = "[SYSTEM] %s %s %s%s" % (symbol, target or "目标", noun, result_cn)
            fields = []
            if current and result != "completed":
                fields.append("阶段=%s" % current[1])
            if reason:
                fields.append("原因=%s" % _one_line(
                    str(reason).split("；六轴角度=", 1)[0]))
            fields.extend(("Robot=%s" % robot_state,
                           "Vision=%s" % ("STOPPED" if vision_stopped else "UNKNOWN"),
                           _compact_record_reference(record_path)))
            if grasp_verdict is not None and task_label != "PREVIEW":
                fields.append("抓取=%s" % verdict_labels.get(grasp_verdict, grasp_verdict))
            if place_verdict is not None and task_label != "PREVIEW":
                fields.append("放置=%s" % verdict_labels.get(place_verdict, place_verdict))
            if (grasp_verdict is None and physical_grasp_verified is False and
                    result == "completed"):
                fields.append("实物=未验证")
            if result != "completed" and completed:
                fields.append("已完成=%s" % "/".join(
                    str(item).replace(" ✓", "") for item in completed))
            self._write(" | ".join((head, *fields)),
                        category="SYSTEM", level="SUCCESS" if result == "completed" and not physical_failure
                        else "ERROR", essential=True,
                        file_plain="\n".join(lines))
            return
        self._write("\n".join(lines), essential=True)


def grasp_stages(execute, place):
    return STAGES_PLACE if place else STAGES_EXECUTE if execute else STAGES_PREVIEW
