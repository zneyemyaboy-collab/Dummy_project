"""python -m dummy_studio 或 Windows 便携版。"""
import argparse
import logging
import os
from pathlib import Path
import sys
import threading
import webbrowser
import subprocess
import time
import traceback
import secrets
from functools import lru_cache

from . import Dummy
from .sdk import DEFAULT_PORT

TITLE="Dummy Studio X"

@lru_cache(maxsize=1)
def data_root():
    local=Path(sys.executable).resolve().parent if getattr(sys,"frozen",False) else Path(__file__).resolve().parents[1]
    preferred=Path(os.environ.get("LOCALAPPDATA",Path.home()/".local/share"))/"DummyStudioX"
    for root in (preferred,local/"runtime",Path(os.environ.get("TEMP","/tmp"))/"DummyStudioX"):
        try:
            root.mkdir(exist_ok=True,parents=True)
            probe=root/(".probe-"+secrets.token_hex(5))
            with probe.open("xb") as file:
                file.write(b"ok")
            probe.unlink()
            return root
        except OSError:
            continue
    return None


def notify(message):
    if sys.platform=="win32" and not sys.stderr:
        import ctypes
        ctypes.windll.user32.MessageBoxW(0,message,TITLE,0x10)
    else:
        print(message,file=sys.stderr)


def start():
    os.environ["OPENBLAS_NUM_THREADS"]="1"
    os.environ["OMP_NUM_THREADS"]="1"
    from .server import LocalServer,STATIC
    from logging.handlers import RotatingFileHandler
    p=argparse.ArgumentParser(description="Dummy Studio X · 仿真工作台")
    p.add_argument("--port",type=int,default=DEFAULT_PORT)
    p.add_argument("--headless",action="store_true",help="仅启动本地服务")
    p.add_argument("--browser",action="store_true",help="在浏览器中打开")
    p.add_argument("--phone",action="store_true",help="打开手机同步面板，手动开启局域网配对")
    p.add_argument("--desktop-smoke",type=Path,help=argparse.SUPPRESS)
    args=p.parse_args()
    if not (STATIC/"app.js").is_file():
        raise RuntimeError("没有找到前端资源，请先运行 web/build.mjs")
    home=data_root()
    try:
        handler=RotatingFileHandler(home/f"studio-{args.port}.log",maxBytes=800000,backupCount=2,encoding="utf8") if home else logging.NullHandler()
    except OSError:
        handler=logging.NullHandler()
    logging.basicConfig(level=logging.INFO,handlers=[handler],
                        format="%(asctime)s %(levelname)s %(message)s")
    try:
        server=LocalServer(args.port)
    except OSError as error:
        try:
            info=Dummy(port=args.port,timeout=2).info()
            if info["app"]!=TITLE or info.get("simulation") is not True:
                raise ValueError()
        except Exception:
            raise RuntimeError(f"端口 {args.port} 不可用。请关闭冲突程序或指定 --port。") from error
        if args.phone and "phone_prompt" in info:
            Dummy(port=args.port,timeout=3)._request("phone/show",{})
            return
        if not args.headless:
            webbrowser.open(f"http://127.0.0.1:{args.port}/")
        return
    if args.phone:
        server.phone.handle("show",{})
    thread=threading.Thread(target=server.serve_forever,name="studio-http",daemon=True)
    thread.start()
    logging.info("已启动 %s",server.url)
    if sys.stdout:
        print(TITLE,server.url,flush=True)
    try:
        if not (args.headless or args.browser) and sys.platform=="win32":
            shell=Path(__file__).resolve().parent/"windows"/"StudioWindow.exe"
            if not shell.is_file():
                shell=Path(__file__).resolve().parents[1]/"build/shell/StudioWindow.exe"
            if not shell.is_file():
                shell=Path(__file__).resolve().parents[1]/"dist/Dummy Studio X/_internal/dummy_studio/windows/StudioWindow.exe"
            try:
                if home is None:
                    raise OSError("未找到可写的窗口配置目录")
                # 窗口与服务可能拥有不同的用户目录写入范围。源码入口优先使用随项目移动的独立配置。
                portable_root=Path(__file__).resolve().parents[1]/"runtime"
                storage=portable_root if not getattr(sys,"frozen",False) and portable_root.is_dir() else home
                profile=storage/("test-profile" if args.desktop_smoke else "profile")
                target=str(args.desktop_smoke.resolve()) if args.desktop_smoke else ""
                result=subprocess.run([str(shell),server.url,str(profile),target],
                                      stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,
                                      stderr=subprocess.PIPE,timeout=85 if args.desktop_smoke else None)
                if result.returncode==0:
                    return
                raise RuntimeError("WebView2 启动失败 %d %s"%(result.returncode,
                                   result.stderr.decode("utf8",errors="replace")[:600]))
            except Exception as e:
                if args.desktop_smoke:
                    raise
                logging.warning("桌面容器不可用，转到浏览器 %s",e)
        if not args.headless:
            webbrowser.open(server.url)
        while thread.is_alive():
            thread.join(1.)
            if not args.headless and time.monotonic()-server.studio.last_seen>180 and server.studio.planner.phase in ("idle","error","ready"):
                return
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        logging.info("已停止本机服务")

def main():
    try:
        start()
    except Exception as e:
        logging.error(traceback.format_exc())
        if "--desktop-smoke" in sys.argv or "--headless" in sys.argv:
            if sys.stderr:
                print(str(e),file=sys.stderr)
            raise SystemExit(1)
        notify(str(e))

if __name__=="__main__":
    main()
