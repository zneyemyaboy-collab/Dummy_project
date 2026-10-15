"""桌面版入口：在独立窗口（Windows 自带的 WebView2）里运行工作台，像 DummyStudio 一样。

    python -m workbench.desktop            # 连接实机（自动识别 K230 串口）
    python -m workbench.desktop --sim      # 离线模拟演示

打包后的 DummyK230Studio.exe 就是这个入口。后端与网页版完全相同（同一个 WorkbenchApp），
只是把浏览器换成了程序自己的窗口；关闭窗口即断开串口并退出。
"""

from __future__ import annotations

import argparse
import ctypes
import os
import sys
import threading
import time
import traceback
import webbrowser
from pathlib import Path

APP_NAME = "Dummy K230 Studio"
ROOT = Path(__file__).resolve().parents[1]
LOG_PATH = ROOT / "calibration_data" / "workbench" / "desktop.log"
HTTP_PORT = 8090
LOADING_HTML = """<!doctype html><html><head><meta charset="utf-8"><style>
html,body{margin:0;height:100%;background:#0d1117;color:#c9d1d9;
font-family:"Times New Roman","Microsoft YaHei UI",serif}
.c{height:100%;display:flex;flex-direction:column;align-items:center;justify-content:center}
.t{font-size:30px;letter-spacing:2px;color:#f0f3f6}.s{margin-top:14px;font-size:16px;color:#8b949e}
.b{margin-top:26px;width:240px;height:3px;background:#21262d;overflow:hidden;border-radius:2px}
.b i{display:block;width:40%;height:100%;background:#e8590c;animation:m 1.2s infinite ease-in-out}
@keyframes m{0%{margin-left:-40%}100%{margin-left:100%}}</style></head><body><div class="c">
<div class="t">DUMMY V2 · K230 STUDIO</div><div class="s">正在加载机械臂模型与串口…</div>
<div class="b"><i></i></div></div></body></html>"""


def _message_box(text, title=APP_NAME, error=False):
    flags = 0x10 if error else 0x40   # MB_ICONERROR / MB_ICONINFORMATION
    try:
        ctypes.windll.user32.MessageBoxW(None, str(text), title, flags)
    except Exception:
        print(text, file=sys.stderr)


def _redirect_output():
    """无控制台的打包程序没有 stdout/stderr，输出写到日志文件，便于排查。"""
    if sys.stdout is not None and sys.stderr is not None:
        return
    try:
        LOG_PATH.parent.mkdir(parents=True, exist_ok=True)
        stream = open(LOG_PATH, "a", encoding="utf-8", buffering=1)
    except OSError:
        import io
        stream = io.StringIO()
    stream.write("\n==== %s 启动 %s ====\n" % (APP_NAME, time.strftime("%Y-%m-%d %H:%M:%S")))
    sys.stdout = sys.stdout or stream
    sys.stderr = sys.stderr or stream


class DesktopRuntime:
    """后台启动 RobotLink + WorkbenchApp；窗口关闭时负责收尾。"""

    def __init__(self, args):
        self.args = args
        self.app = None
        self.link = None
        self.error = None
        self.ready = threading.Event()

    def start(self):
        from workbench.app import WorkbenchApp
        from workbench.link import RobotLink
        from workbench.ports import choose_port, load_settings

        try:
            factory = None
            if self.args.sim:
                from workbench.simulator import SimulatedK230Serial
                factory = SimulatedK230Serial
                port = "SIM"
            else:
                port = self.args.port or choose_port(load_settings().get("port"))
            self.link = RobotLink(port, serial_factory=factory, simulated=self.args.sim)
            self.app = WorkbenchApp(self.link, port=self.args.http_port,
                                    appearance=self.args.appearance)
            threading.Thread(target=self.app.run_forever, daemon=True,
                             name="workbench-render").start()
            print("已启动：%s（%s）" % (self.url, port), flush=True)
        except BaseException as error:   # 启动失败要在窗口里告诉用户，而不是静默退出
            self.error = error
            traceback.print_exc()
        finally:
            self.ready.set()

    @property
    def url(self):
        return "http://127.0.0.1:%d/" % self.args.http_port

    def stop(self):
        try:
            if self.app is not None:
                self.app.stop()
        finally:
            if self.link is not None:
                self.link.close()


def _port_in_use(port):
    import socket

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.settimeout(0.5)
        return probe.connect_ex(("127.0.0.1", port)) == 0


def _run_in_window(runtime):
    import webview

    window = webview.create_window(
        APP_NAME + ("（模拟演示）" if runtime.args.sim else ""), html=LOADING_HTML,
        width=1600, height=960, min_size=(1100, 680), background_color="#0d1117")

    def boot():
        runtime.start()
        if runtime.error is not None:
            _message_box("启动失败：%s\n\n详细信息见 %s" % (runtime.error, LOG_PATH), error=True)
            window.destroy()
            return
        window.load_url(runtime.url)

    webview.start(boot, gui="edgechromium", private_mode=False,
                  storage_path=str(ROOT / "calibration_data" / "workbench" / "webview"))


def _run_in_browser(runtime):
    """没有 WebView2 时的退路：用默认浏览器打开，关闭对话框即退出。"""
    runtime.start()
    runtime.ready.wait()
    if runtime.error is not None:
        _message_box("启动失败：%s\n\n详细信息见 %s" % (runtime.error, LOG_PATH), error=True)
        return
    webbrowser.open(runtime.url)
    _message_box("%s 正在运行，界面已在浏览器中打开：\n%s\n\n点击“确定”退出程序并断开串口。"
                 % (APP_NAME, runtime.url))


def main(argv=None):
    _redirect_output()
    parser = argparse.ArgumentParser(description=APP_NAME)
    parser.add_argument("--sim", action="store_true", help="离线模拟演示，不打开串口")
    parser.add_argument("--port", default=None, help="K230 串口（默认自动识别）")
    parser.add_argument("--appearance", default=None)
    parser.add_argument("--browser", action="store_true", help="用浏览器而不是独立窗口")
    parser.add_argument("--http-port", type=int, default=HTTP_PORT, help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if _port_in_use(args.http_port):
        _message_box("%s（或开发版工作台）已经在运行。\n同一时间只能有一个程序占用 K230 串口，"
                     "请先关闭已打开的窗口。" % APP_NAME)
        return 3
    if not getattr(sys, "frozen", False):
        from workbench.app import _ensure_cad_assets
        _ensure_cad_assets()
    runtime = DesktopRuntime(args)
    try:
        if args.browser:
            _run_in_browser(runtime)
        else:
            try:
                _run_in_window(runtime)
            except Exception as error:   # 缺少 WebView2 运行时等
                print("独立窗口不可用，改用浏览器：%s" % error, flush=True)
                if runtime.app is None:
                    _run_in_browser(runtime)
                else:
                    webbrowser.open(runtime.url)
                    _message_box("独立窗口不可用（%s），界面已在浏览器中打开。\n"
                                 "点击“确定”退出程序。" % error)
    finally:
        runtime.stop()
    return 0


def run_and_exit(argv=None):
    """入口：收尾（串口、日志）完成后立即结束进程。

    viser / pywebview 会留下非守护线程，正常退出时 Python 还要等它们 3～6 s，
    期间再次启动会被判为“已在运行”。串口和日志此时都已关闭，可以直接退出。
    """
    code = main(argv)
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.flush()
        except Exception:
            pass
    os._exit(code)


if __name__ == "__main__":
    run_and_exit()
