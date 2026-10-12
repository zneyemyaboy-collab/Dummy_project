"""Non-blocking terminal input that survives asynchronous serial logs."""

from __future__ import annotations

import contextlib
import os
import shutil
import sys
import threading
import unicodedata
from dataclasses import dataclass, field
from typing import Callable, List, Optional, TextIO

from .history import CommandHistory
from .task_logger import ASCII


KEY_ENTER = "ENTER"
KEY_BACKSPACE = "BACKSPACE"
KEY_DELETE = "DELETE"
KEY_LEFT = "LEFT"
KEY_RIGHT = "RIGHT"
KEY_UP = "UP"
KEY_DOWN = "DOWN"
KEY_HOME = "HOME"
KEY_END = "END"
KEY_CTRL_C = "CTRL_C"
KEY_CTRL_D = "CTRL_D"
KEY_CTRL_A = "CTRL_A"
KEY_CTRL_E = "CTRL_E"
KEY_CTRL_L = "CTRL_L"
KEY_CTRL_R = "CTRL_R"
KEY_CTRL_U = "CTRL_U"
KEY_CTRL_W = "CTRL_W"
KEY_TAB = "TAB"


@dataclass
class LineBuffer:
    """Editable command line independent from what background logs print."""

    chars: List[str] = field(default_factory=list)
    cursor: int = 0

    @property
    def text(self) -> str:
        return "".join(self.chars)

    def set(self, value: str) -> None:
        self.chars = list(value)
        self.cursor = len(self.chars)

    def clear(self) -> None:
        self.chars = []
        self.cursor = 0

    def insert(self, value: str) -> None:
        if not value:
            return
        self.chars[self.cursor:self.cursor] = list(value)
        self.cursor += len(value)

    def backspace(self) -> None:
        if self.cursor > 0:
            del self.chars[self.cursor - 1]
            self.cursor -= 1

    def delete(self) -> None:
        if self.cursor < len(self.chars):
            del self.chars[self.cursor]

    def left(self) -> None:
        self.cursor = max(0, self.cursor - 1)

    def right(self) -> None:
        self.cursor = min(len(self.chars), self.cursor + 1)

    def home(self) -> None:
        self.cursor = 0

    def end(self) -> None:
        self.cursor = len(self.chars)

    def kill_before_cursor(self) -> None:
        if self.cursor:
            del self.chars[:self.cursor]
            self.cursor = 0

    def delete_previous_word(self) -> None:
        if self.cursor <= 0:
            return
        start = self.cursor
        while start > 0 and self.chars[start - 1].isspace():
            start -= 1
        while start > 0 and not self.chars[start - 1].isspace():
            start -= 1
        del self.chars[start:self.cursor]
        self.cursor = start


def display_width(text: str) -> int:
    """Approximate terminal-cell width, including Chinese wide characters."""

    width = 0
    for char in str(text):
        if unicodedata.combining(char):
            continue
        category = unicodedata.category(char)
        if category.startswith("C"):
            continue
        width += 2 if unicodedata.east_asian_width(char) in ("W", "F") else 1
    return width


@contextlib.contextmanager
def _raw_stdin(stream: TextIO):
    if os.name == "nt" or not getattr(stream, "isatty", lambda: False)():
        yield
        return
    import termios
    import tty

    fd = stream.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        yield
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


class InteractiveTerminal:
    """Render one stable command line while other threads print logs."""

    def __init__(self, *, stream: TextIO = sys.stdout,
                 input_stream: TextIO = sys.stdin, ansi: bool = True,
                 prompt: str = "CMD > ", prompt_prefix: str = "",
                 prompt_suffix: str = "",
                 history_store: Optional[CommandHistory] = None,
                 columns: Optional[int] = None):
        self.stream = stream
        self.input_stream = input_stream
        self.ansi = bool(ansi)
        self.prompt = prompt
        self.prompt_prefix = prompt_prefix
        self.prompt_suffix = prompt_suffix
        self.buffer = LineBuffer()
        self._lock = threading.RLock()
        self._reading = False
        self._last_draw_width = 0
        self._history_store = history_store
        self._history: List[str] = (
            history_store.load() if history_store is not None else [])
        self._history_index = 0
        self._reverse_query: Optional[str] = None
        self._reverse_index = 0
        self._columns = columns

    def _write(self, value: str) -> None:
        try:
            self.stream.write(value)
        except UnicodeEncodeError:
            encoding = getattr(self.stream, "encoding", None) or "utf-8"
            fallback = value.translate(ASCII).encode(encoding, "replace").decode(encoding)
            self.stream.write(fallback)
        self.stream.flush()

    def _erase_line(self) -> None:
        if self.ansi:
            self._write("\r\x1b[2K")
        else:
            width = max(
                self._last_draw_width,
                display_width(self.prompt) + 2,
            )
            self._write("\r%s\r" % (" " * width))

    def _terminal_columns(self) -> int:
        if self._columns is not None:
            return max(10, int(self._columns))
        return max(10, shutil.get_terminal_size(fallback=(80, 24)).columns)

    def _visible_window(self):
        """Keep the editable input on one terminal row, with cursor visible."""

        available = max(
            1, self._terminal_columns() - display_width(self.prompt) - 1)
        chars = self.buffer.chars
        cursor = self.buffer.cursor
        start = 0
        while (start < cursor and
               display_width("".join(chars[start:cursor])) > available):
            start += 1

        end = start
        used = 0
        while end < len(chars):
            char_width = display_width(chars[end])
            if used + char_width > available:
                break
            used += char_width
            end += 1
        return "".join(chars[start:end]), cursor - start

    def _draw_input(self) -> None:
        # Keep both the prompt and the pending user command in USER color.
        visible_text, visible_cursor = self._visible_window()
        rendered_input = "%s%s%s%s" % (
            self.prompt_prefix, self.prompt, visible_text,
            self.prompt_suffix)
        self._write(rendered_input)
        tail = display_width(visible_text[visible_cursor:])
        if tail:
            if self.ansi:
                self._write("\x1b[%dD" % tail)
            else:
                self._write("\b" * tail)
        self._last_draw_width = (
            display_width(self.prompt) + display_width(visible_text))

    def begin_input(self, prompt: Optional[str] = None) -> None:
        """Start/redraw an input line; public so rendering can be tested."""

        with self._lock:
            if prompt is not None:
                self.prompt = prompt
            self._reading = True
            self._erase_line()
            self._draw_input()

    def write_event(self, rendered_line: str) -> None:
        """Print logs atomically, restoring pending text and cursor position."""

        lines = str(rendered_line).replace("\r", "").split("\n")
        with self._lock:
            if self._reading:
                self._erase_line()
            for line in lines:
                if line:
                    self._write(line)
                self._write("\n")
            if self._reading:
                self._draw_input()

    def clear_screen(self) -> None:
        with self._lock:
            if self.ansi:
                self._write("\x1b[2J\x1b[H")
            else:
                self._write("\n" * 40)
            if self._reading:
                self._draw_input()

    def _history_move(self, delta: int) -> None:
        if not self._history:
            return
        self._history_index = min(
            len(self._history), max(0, self._history_index + delta))
        if self._history_index == len(self._history):
            self.buffer.clear()
        else:
            self.buffer.set(self._history[self._history_index])

    def _record_history(self, value: str) -> None:
        if not value.strip():
            return
        if not self._history or self._history[-1] != value:
            self._history.append(value)
        if self._history_store is not None:
            self._history = self._history[-self._history_store.limit:]
            self._history_store.save(self._history)

    def _reverse_history_search(self) -> None:
        if not self._history:
            return
        if self._reverse_query is None:
            self._reverse_query = self.buffer.text
            self._reverse_index = len(self._history)
        for index in range(self._reverse_index - 1, -1, -1):
            if self._reverse_query in self._history[index]:
                self._reverse_index = index
                self.buffer.set(self._history[index])
                return

    def _read_key_windows(self) -> str:
        import msvcrt

        char = msvcrt.getwch()
        if char in ("\x00", "\xe0"):
            return {
                "K": KEY_LEFT, "M": KEY_RIGHT, "H": KEY_UP,
                "P": KEY_DOWN, "G": KEY_HOME, "O": KEY_END,
                "S": KEY_DELETE,
            }.get(msvcrt.getwch(), "")
        return {
            "\r": KEY_ENTER,
            "\n": KEY_ENTER,
            "\x08": KEY_BACKSPACE,
            "\x03": KEY_CTRL_C,
            "\x04": KEY_CTRL_D,
            "\x01": KEY_CTRL_A,
            "\x05": KEY_CTRL_E,
            "\x0c": KEY_CTRL_L,
            "\x12": KEY_CTRL_R,
            "\x15": KEY_CTRL_U,
            "\x17": KEY_CTRL_W,
            "\x09": KEY_TAB,
        }.get(char, char)

    def _read_key_posix(self) -> str:
        char = self.input_stream.read(1)
        if char != "\x1b":
            return {
                "\r": KEY_ENTER,
                "\n": KEY_ENTER,
                "\x7f": KEY_BACKSPACE,
                "\x08": KEY_BACKSPACE,
                "\x03": KEY_CTRL_C,
                "\x04": KEY_CTRL_D,
                "\x01": KEY_CTRL_A,
                "\x05": KEY_CTRL_E,
                "\x0c": KEY_CTRL_L,
                "\x12": KEY_CTRL_R,
                "\x15": KEY_CTRL_U,
                "\x17": KEY_CTRL_W,
                "\x09": KEY_TAB,
            }.get(char, char)

        # Arrow/delete escape sequences are short and arrive as one terminal
        # key event. Reading the following bytes in raw mode is safe here.
        second = self.input_stream.read(1)
        if second != "[":
            return ""
        third = self.input_stream.read(1)
        if third == "3":
            self.input_stream.read(1)  # trailing '~'
            return KEY_DELETE
        return {
            "A": KEY_UP, "B": KEY_DOWN, "C": KEY_RIGHT,
            "D": KEY_LEFT, "H": KEY_HOME, "F": KEY_END,
        }.get(third, "")

    def _read_key(self) -> str:
        if os.name == "nt":
            return self._read_key_windows()
        return self._read_key_posix()

    def readline(self, prompt: Optional[str] = None,
                 completer: Optional[Callable] = None) -> str:
        self.buffer.clear()
        self._history_index = len(self._history)
        self._reverse_query = None
        self._reverse_index = len(self._history)
        last_completion = None
        self.begin_input(prompt)
        try:
            with _raw_stdin(self.input_stream):
                while True:
                    key = self._read_key()
                    with self._lock:
                        if key == KEY_ENTER:
                            value = self.buffer.text
                            self._erase_line()
                            self._reading = False
                            self._write("\n")
                            self._record_history(value)
                            return value
                        if key == KEY_CTRL_C:
                            self._erase_line()
                            self._reading = False
                            raise KeyboardInterrupt
                        if key == KEY_CTRL_D and not self.buffer.text:
                            self._erase_line()
                            self._reading = False
                            raise EOFError
                        if key == KEY_TAB:
                            if completer is None:
                                continue
                            before = (self.buffer.text, self.buffer.cursor)
                            result = completer(*before)
                            self.buffer.set(result.text)
                            self.buffer.cursor = result.cursor
                            current_completion = (
                                self.buffer.text, self.buffer.cursor,
                                result.options)
                            listed = False
                            if (result.options and
                                    current_completion == last_completion):
                                self.write_event(
                                    "[COMPLETION] %s" %
                                    "  ".join(result.options))
                                listed = True
                            last_completion = current_completion
                            if not listed:
                                self._erase_line()
                                self._draw_input()
                            continue
                        if key == KEY_CTRL_L:
                            self._reverse_query = None
                            self.clear_screen()
                            continue
                        if key == KEY_CTRL_R:
                            self._reverse_history_search()
                            self._erase_line()
                            self._draw_input()
                            continue
                        last_completion = None
                        self._reverse_query = None
                        if key == KEY_BACKSPACE:
                            self.buffer.backspace()
                        elif key == KEY_DELETE or key == KEY_CTRL_D:
                            self.buffer.delete()
                        elif key == KEY_LEFT:
                            self.buffer.left()
                        elif key == KEY_RIGHT:
                            self.buffer.right()
                        elif key == KEY_HOME:
                            self.buffer.home()
                        elif key == KEY_END:
                            self.buffer.end()
                        elif key == KEY_CTRL_A:
                            self.buffer.home()
                        elif key == KEY_CTRL_E:
                            self.buffer.end()
                        elif key == KEY_CTRL_U:
                            self.buffer.kill_before_cursor()
                        elif key == KEY_CTRL_W:
                            self.buffer.delete_previous_word()
                        elif key == KEY_UP:
                            self._history_move(-1)
                        elif key == KEY_DOWN:
                            self._history_move(1)
                        elif len(key) == 1 and key >= " ":
                            self.buffer.insert(key)
                        else:
                            continue
                        self._erase_line()
                        self._draw_input()
        finally:
            with self._lock:
                self._reading = False
