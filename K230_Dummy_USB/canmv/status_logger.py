"""Small timestamped logger shared by the CanMV Dummy controller."""

import time


LEVEL_DEBUG = "DEBUG"
LEVEL_INFO = "INFO"
LEVEL_WARN = "WARN"
LEVEL_ERROR = "ERROR"
LEVEL_OK = "OK"


def ticks_ms():
    if hasattr(time, "ticks_ms"):
        return time.ticks_ms()
    if hasattr(time, "monotonic"):
        return int(time.monotonic() * 1000)
    return int(time.time() * 1000)


def ticks_diff(new_value, old_value):
    if hasattr(time, "ticks_diff"):
        return time.ticks_diff(new_value, old_value)
    return new_value - old_value


def format_elapsed(elapsed_ms):
    if elapsed_ms < 0:
        elapsed_ms = 0
    total_seconds = elapsed_ms // 1000
    milliseconds = elapsed_ms % 1000
    seconds = total_seconds % 60
    minutes = (total_seconds // 60) % 60
    hours = total_seconds // 3600
    return "%02d:%02d:%02d.%03d" % (
        hours, minutes, seconds, milliseconds)


class StatusLogger:
    """Print compact COM11-friendly logs without writing the SD card."""

    def __init__(self, debug_enabled=False, clock=None, output=None):
        self.debug_enabled = bool(debug_enabled)
        self._clock = clock or ticks_ms
        self._output = output or print
        self._started_ms = self._clock()

    def uptime_ms(self):
        return ticks_diff(self._clock(), self._started_ms)

    def set_debug(self, enabled):
        self.debug_enabled = bool(enabled)
        self.log("LOG", LEVEL_INFO,
                 "调试日志=%s(debug=%s)" %
                 ("开启" if self.debug_enabled else "关闭",
                  "on" if self.debug_enabled else "off"))
        return self.debug_enabled

    def log(self, module, level, message):
        if level == LEVEL_DEBUG and not self.debug_enabled:
            return
        # Keep every serial record on one physical line, even when an
        # exception or a backend provides embedded CR/LF characters.
        message = str(message).replace("\r", " ").replace("\n", " ")
        line = "[%s][%s][%s] %s" % (
            format_elapsed(self.uptime_ms()), module, level, message)
        self._output(line)

    def debug(self, module, message):
        self.log(module, LEVEL_DEBUG, message)

    def info(self, module, message):
        self.log(module, LEVEL_INFO, message)

    def warn(self, module, message):
        self.log(module, LEVEL_WARN, message)

    def error(self, module, message):
        self.log(module, LEVEL_ERROR, message)

    def ok(self, module, message):
        self.log(module, LEVEL_OK, message)
