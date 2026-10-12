"""Log classification and ANSI styling for the PC serial CLI."""

from __future__ import annotations

import os
import re
import sys
from dataclasses import dataclass
from datetime import datetime
from typing import Optional, TextIO


USER = "USER"
HEARTBEAT = "HEARTBEAT"
INFO = "INFO"
SUCCESS = "SUCCESS"
VISION = "VISION"
ROBOT = "ROBOT"
WARNING = "WARNING"
ERROR = "ERROR"
DEBUG = "DEBUG"
K230 = "K230"


RESET = "\x1b[0m"
COLORS = {
    USER: "\x1b[96m",       # bright cyan
    HEARTBEAT: "\x1b[2;32m",  # dim green: lower-priority status
    INFO: "\x1b[94m",       # bright blue
    SUCCESS: "\x1b[32;1m",  # bold green
    VISION: "\x1b[95m",     # bright magenta
    ROBOT: "\x1b[93m",      # bright yellow/orange
    WARNING: "\x1b[33;1m",  # yellow
    ERROR: "\x1b[91;1m",    # bright red
    DEBUG: "\x1b[90m",      # dim gray
    K230: "\x1b[97m",       # bright white
}

ANSI_RE = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
DEVICE_LOG_RE = re.compile(
    r"\[(?P<time>\d{2,}:\d{2}:\d{2}\.\d{3})\]"
    r"\[(?P<module>[A-Za-z0-9_-]+)\]"
    r"\[(?P<level>[A-Za-z0-9_-]+)\]"
)
PROMPT_RE = re.compile(r"^(?:(?:>>>|\.\.\.)\s*)+")


@dataclass(frozen=True)
class SerialRecord:
    """One normalized line received from the K230 UART."""

    kind: str
    text: str


def strip_ansi(text: str) -> str:
    return ANSI_RE.sub("", text)


def _enable_windows_vt(stream: TextIO) -> bool:
    if os.name != "nt":
        return True
    try:
        import ctypes
        import msvcrt

        handle = msvcrt.get_osfhandle(stream.fileno())
        mode = ctypes.c_uint32()
        kernel32 = ctypes.windll.kernel32
        if not kernel32.GetConsoleMode(handle, ctypes.byref(mode)):
            return False
        enable_virtual_terminal_processing = 0x0004
        return bool(kernel32.SetConsoleMode(
            handle, mode.value | enable_virtual_terminal_processing))
    except (AttributeError, OSError, ValueError):
        return False


def terminal_supports_ansi(stream: TextIO = sys.stdout) -> bool:
    """Return True only when ANSI rendering is safe for this stream."""

    if os.environ.get("NO_COLOR") is not None:
        return False
    try:
        if not stream.isatty():
            return False
    except (AttributeError, OSError):
        return False
    if os.environ.get("TERM", "").lower() == "dumb":
        return False
    return _enable_windows_vt(stream)


class CliLogger:
    """Classify device logs and add optional terminal colors."""

    def __init__(self, color: Optional[bool] = None,
                 stream: TextIO = sys.stdout):
        self.color = terminal_supports_ansi(stream) if color is None else bool(color)

    def paint(self, kind: str, text: str) -> str:
        if not self.color:
            return text
        return "%s%s%s" % (COLORS.get(kind, COLORS[K230]), text, RESET)

    def format(self, kind: str, message: str, *, timestamp: bool = False) -> str:
        message = str(message).replace("\r", " ").replace("\n", " ")
        prefix = "[%s]" % kind
        if timestamp:
            prefix = "[%s]%s" % (datetime.now().strftime("%H:%M:%S.%f")[:-3], prefix)
        return self.paint(kind, "%s %s" % (prefix, message))

    def format_user(self, command: str) -> str:
        return self.format(USER, "CMD > %s" % command)

    def classify(self, line: str) -> SerialRecord:
        """Map a normalized K230 line to the requested user-facing category."""

        match = DEVICE_LOG_RE.search(line)
        if not match:
            simple = re.match(
                r"^\[(?P<module>[A-Za-z0-9_-]+)\]"
                r"(?:\[(?P<level>[A-Za-z0-9_-]+)\])?",
                line,
            )
            if simple:
                module = simple.group("module").upper()
                level = (simple.group("level") or "INFO").upper()
                if level in ("ERROR", "FATAL"):
                    return SerialRecord(ERROR, line)
                if level in ("WARN", "WARNING"):
                    return SerialRecord(WARNING, line)
                if level == "DEBUG":
                    return SerialRecord(DEBUG, line)
                if module in ("STATUS", "HEARTBEAT"):
                    return SerialRecord(HEARTBEAT, line)
                if level in ("OK", "SUCCESS", "PASS"):
                    return SerialRecord(SUCCESS, line)
                if module in ("VISION", "TARGET"):
                    return SerialRecord(VISION, line)
                if module in (
                        "ROBOT", "DUMMY", "GRIPPER", "HAND", "JOINT", "MOTION"):
                    return SerialRecord(ROBOT, line)
            return SerialRecord(K230, line)

        module = match.group("module").upper()
        level = match.group("level").upper()
        if level in ("ERROR", "FATAL"):
            kind = ERROR
        elif level in ("WARN", "WARNING"):
            kind = WARNING
        elif level == "DEBUG":
            kind = DEBUG
        elif module in ("STATUS", "HEARTBEAT"):
            kind = HEARTBEAT
        elif level in ("OK", "SUCCESS", "PASS"):
            kind = SUCCESS
        elif module in ("VISION", "TARGET"):
            kind = VISION
        elif module in (
                "ROBOT", "DUMMY", "GRIPPER", "HAND", "JOINT", "MOTION"):
            kind = ROBOT
        else:
            kind = INFO
        return SerialRecord(kind, line)

    def normalize_serial_line(self, line: str, echoed_command: str = "") -> Optional[str]:
        """Remove REPL prompts/echo while retaining a device log appended to it."""

        text = strip_ansi(line).replace("\x00", "").strip()
        text = PROMPT_RE.sub("", text).strip()
        if not text:
            return None

        # A heartbeat can arrive directly after the REPL echo. Keep the device
        # record even when both share one physical UART line.
        match = DEVICE_LOG_RE.search(text)
        if match and match.start() > 0:
            text = text[match.start():]
        elif echoed_command:
            echo = echoed_command.strip()
            if text == echo:
                return None
            if text.startswith(echo):
                text = text[len(echo):].strip()
                if not text:
                    return None
        return text

    def format_serial(self, line: str) -> str:
        record = self.classify(line)
        return self.format(record.kind, record.text)
