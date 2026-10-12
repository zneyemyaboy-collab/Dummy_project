"""显示 DummyStudio 的 Unity 日志；不会打开串口，也不会向机械臂发送指令。"""
from __future__ import annotations

import os
import re
import sys
import tkinter as tk
from pathlib import Path
from tkinter import ttk


APP_NAME = "DummyStudio"
LOG_DIR = Path(os.environ["USERPROFILE"]) / "AppData" / "LocalLow" / "pengzhihui" / APP_NAME
CURRENT_LOG = LOG_DIR / "Player.log"
PREVIOUS_LOG = LOG_DIR / "Player-prev.log"
HIGHLIGHT_RE = re.compile(
    r"error|exception|fail(?:ed|ure)?|timeout|disconnect|denied|"
    r"serialport.*open|open error|warning|assert|crash|stopped|stall",
    re.IGNORECASE,
)


class LogMonitor(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("DummyStudio 日志监控（只读）")
        self.geometry("920x540")
        self.minsize(640, 360)
        self.offset = 0
        self.error_count = 0
        self.last_log_identity: tuple[int, int] | None = None
        self.auto_scroll = tk.BooleanVar(value=True)
        self.only_alerts = tk.BooleanVar(value=False)
        self.status = tk.StringVar(value="等待 DummyStudio 写入 Player.log…")
        self._build_ui()
        self._load_existing_log()
        self.after(300, self._poll)

    def _build_ui(self) -> None:
        top = ttk.Frame(self, padding=(8, 8, 8, 0))
        top.pack(fill=tk.X)
        ttk.Label(top, text="监控文件：").pack(side=tk.LEFT)
        ttk.Label(top, text=str(CURRENT_LOG)).pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Checkbutton(top, text="仅显示告警", variable=self.only_alerts).pack(side=tk.RIGHT)
        ttk.Checkbutton(top, text="自动滚动", variable=self.auto_scroll).pack(side=tk.RIGHT, padx=(0, 12))

        body = ttk.Frame(self, padding=8)
        body.pack(fill=tk.BOTH, expand=True)
        self.text = tk.Text(body, wrap=tk.WORD, state=tk.DISABLED, font=("Consolas", 10))
        self.text.tag_configure("alert", foreground="#b00020", background="#fff1f1")
        self.text.tag_configure("info", foreground="#1f4e79")
        scroll = ttk.Scrollbar(body, orient=tk.VERTICAL, command=self.text.yview)
        self.text.configure(yscrollcommand=scroll.set)
        self.text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)

        bottom = ttk.Frame(self, padding=(8, 0, 8, 8))
        bottom.pack(fill=tk.X)
        ttk.Button(bottom, text="清空显示", command=self._clear).pack(side=tk.LEFT)
        ttk.Button(bottom, text="打开日志目录", command=self._open_log_directory).pack(side=tk.LEFT, padx=8)
        ttk.Label(bottom, textvariable=self.status).pack(side=tk.RIGHT)

    def _clear(self) -> None:
        self.text.configure(state=tk.NORMAL)
        self.text.delete("1.0", tk.END)
        self.text.configure(state=tk.DISABLED)
        self.error_count = 0
        self._update_status()

    def _open_log_directory(self) -> None:
        if LOG_DIR.exists():
            os.startfile(LOG_DIR)  # noqa: S606 - intentionally opens a local folder.

    def _append(self, line: str) -> None:
        is_alert = bool(HIGHLIGHT_RE.search(line))
        if self.only_alerts.get() and not is_alert:
            return
        self.text.configure(state=tk.NORMAL)
        self.text.insert(tk.END, line, "alert" if is_alert else "info" if "ExternalConfig" in line else "")
        self.text.configure(state=tk.DISABLED)
        if is_alert:
            self.error_count += 1
            self.bell()
        if self.auto_scroll.get():
            self.text.see(tk.END)

    def _read_from_offset(self) -> None:
        try:
            stat = CURRENT_LOG.stat()
        except FileNotFoundError:
            self.status.set("尚未发现 Player.log；请先启动 DummyStudio。")
            return

        identity = (stat.st_ino, stat.st_size)
        if self.last_log_identity is None or stat.st_size < self.offset:
            self.offset = 0
        self.last_log_identity = identity

        with CURRENT_LOG.open("r", encoding="utf-8", errors="replace") as stream:
            stream.seek(self.offset)
            chunk = stream.read()
            self.offset = stream.tell()
        for line in chunk.splitlines(keepends=True):
            self._append(line)
        self._update_status()

    def _load_existing_log(self) -> None:
        if not CURRENT_LOG.exists() and PREVIOUS_LOG.exists():
            self._append("[提示] 当前 Player.log 尚未生成；下面是上次运行的日志。\n")
            for line in PREVIOUS_LOG.read_text(encoding="utf-8", errors="replace").splitlines(keepends=True)[-200:]:
                self._append(line)
        self._read_from_offset()

    def _update_status(self) -> None:
        self.status.set(f"已发现 {self.error_count} 条软件/串口告警；未访问机械臂串口")

    def _poll(self) -> None:
        self._read_from_offset()
        self.after(300, self._poll)


if __name__ == "__main__":
    try:
        LogMonitor().mainloop()
    except tk.TclError as exc:
        sys.exit(f"无法启动图形日志窗口：{exc}")
