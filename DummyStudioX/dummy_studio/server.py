"""本机 HTTP 接口，不对局域网开放。不提供终端、真实运动或脚本执行入口。"""
from __future__ import annotations
import json
import logging
import os
import secrets
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import time
from urllib.parse import urlsplit
import re

from . import __version__
from .motion import ASSETS, pose, solve_ik, task, waypoint, boxes
from .planner import Planner, validate_result
from .collision import Scene
from .sdk import DEFAULT_PORT
from .observation import Observation
from .phone import PhoneLink
from .bench import Bench
from .lab import Lab

STATIC=Path(__file__).resolve().parent/"static"
LOG=logging.getLogger("studio")
FILES={"":("index.html","text/html; charset=utf-8"), "index.html":("index.html","text/html; charset=utf-8"),
       "app.js":("app.js","text/javascript; charset=utf-8"),"app.css":("app.css","text/css; charset=utf-8"),
       "logo.svg":("logo.svg","image/svg+xml"), "display.woff2":("display.woff2","font/woff2"),
       "tinos-regular.woff2":("tinos-regular.woff2","font/woff2"), "tinos-bold.woff2":("tinos-bold.woff2","font/woff2"),
       "sc.woff2":("sc.woff2","font/woff2"),
       "licenses.txt":("licenses.txt","text/plain; charset=utf-8")}


class Studio:
    def __init__(self):
        self.planner=Planner()
        self.observation=Observation()
        self.bench=Bench()
        self.lab=Lab()
        self.lock=threading.Lock()
        self.last=None
        self.revision=0
        self.busy=threading.BoundedSemaphore(3)
        self.windows={}
        self.id=secrets.token_hex(8)
        self.last_seen=time.monotonic()
        self.phone_prompt=0

    def info(self):
        return dict(app="Dummy Studio X",version=__version__,session=self.id,simulation=True,
                    observe_available=self.observation.available(),observer=self.observation.indicator(),execution_allowed=False,
                    ros=self.planner.status(),revision=self.revision,phone_prompt=self.phone_prompt)

    def submit(self,route,data):
        if not isinstance(data,dict):
            raise ValueError("请求必须为 JSON 对象")
        if route.startswith("lab/"):
            return self.lab.handle(route[4:],data)
        if route.startswith("bench/"):
            return self.bench.handle(route[6:],data)
        if route.startswith("observe/"):
            return self.observation.handle(route[8:],data)
        if route=="fk":
            return pose(data.get("q"),data.get("tool","gripper_center"))
        if route=="ik":
            q=solve_ik(data.get("q"),data.get("xyz"),data.get("rpy"),data.get("tool","gripper_center"),data.get("quick") is True)
            return {"q":q}
        if route=="check":
            pt=waypoint(data)
            return {"collision":Scene(boxes(data.get("boxes",[]))).check(pt["q"],pt["gap"])}
        if route=="validate":
            return task(data,minimum=1)
        if route in ("demo/detour","recording"):
            if route=="demo/detour":
                data=json.loads((ASSETS/"detour.json").read_text(encoding="utf8"))
            request=task(data.get("request"))
            if request["engine"]!="moveit" or any(p["gap"]!=25. for p in request["points"]):
                raise ValueError("请使用与固定开口模型相符的 MoveIt 记录")
            plan=validate_result(data.get("result"),request)
            count=Scene(request["boxes"]).audit(plan["rows"])
            return dict(task=request, plan=dict(rows=plan["rows"],marks=plan["marks"],source="moveit",
                                               checked=count,recorded=True))
        if route=="ros/start":
            return self.planner.start(attach=False)
        if route=="ros/attach":
            if data:raise ValueError("只允许连接预先配置的 Ubuntu 规划服务，不接受自定义地址或参数")
            return self.planner.start(attach=True)
        if route=="ros/stop":
            self.planner.close(release=data.get("release") is True)
            return self.planner.status()
        if route not in ("plan","preview"):
            raise ValueError("此接口不可用")
        request=task(data,minimum=1 if route=="preview" else 2)
        window=data.get("window")
        replaceable=(route=="plan" and request["engine"]=="local" and
                     isinstance(window,str) and re.fullmatch("[a-zA-Z0-9-]{8,48}",window))
        cancel=threading.Event()
        if replaceable:
            with self.lock:
                if window in self.windows:
                    self.windows[window].set()
                if len(self.windows)>30:
                    raise RuntimeError("打开的工作台过多")
                self.windows[window]=cancel
        acquired=False
        try:
            acquired=self.busy.acquire(timeout=2.)
            if not acquired:
                raise RuntimeError("已有规划请求在计算，请稍后重试")
            result=None
            if len(request["points"])>1:
                try:
                    result=self.planner.plan(request,cancel)
                except InterruptedError:
                    return {"superseded":True}
            if route=="plan":
                return result
            with self.lock:
                self.revision+=1
                self.last=dict(revision=self.revision,task=request,plan=result,play=data.get("play",True) is True)
                return dict(revision=self.revision,simulation=True,points=len(request["points"]),
                            duration=result["marks"][-1] if result else 0.,
                            source=result["source"] if result else "pose")
        finally:
            if acquired:
                self.busy.release()
            if replaceable:
                with self.lock:
                    if self.windows.get(window) is cancel:
                        self.windows.pop(window)


class LocalServer(ThreadingHTTPServer):
    daemon_threads=True
    allow_reuse_address=os.name!="nt"
    request_queue_size=24
    def __init__(self,port=DEFAULT_PORT):
        super().__init__(("127.0.0.1",port),Handler)
        self.studio=Studio()
        self.phone=PhoneLink(self.studio,self.server_port)
        self.authorities={f"127.0.0.1:{self.server_port}",f"localhost:{self.server_port}"}
        self.url=f"http://127.0.0.1:{self.server_port}/"
    def server_close(self):
        if hasattr(self,"phone"):
            self.phone.close()
        if hasattr(self,"studio"):
            self.studio.bench.close()
            self.studio.observation.close()
            self.studio.planner.close(release=True)
        super().server_close()


class Handler(BaseHTTPRequestHandler):
    server_version="DummyStudioX"
    sys_version=""
    def log_message(self,*args):
        pass

    def respond(self,code,body,kind="application/json; charset=utf-8",compressed=False):
        if not isinstance(body,bytes):
            body=json.dumps(body,separators=(",",":"),allow_nan=False,ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type",kind)
        self.send_header("Content-Length",str(len(body)))
        if compressed:
            self.send_header("Content-Encoding","gzip")
        self.send_header("Cache-Control","no-store")
        self.send_header("Content-Security-Policy","default-src 'self'; object-src 'none'; style-src 'self' 'unsafe-inline'; img-src 'self' data: blob:; connect-src 'self' ws://127.0.0.1:*; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
        self.send_header("X-Content-Type-Options","nosniff")
        self.send_header("Cross-Origin-Resource-Policy","same-origin")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (ConnectionError,BrokenPipeError):
            pass

    def same_host(self):
        host=self.headers.get("Host","")
        origin=self.headers.get("Origin")
        return host in self.server.authorities and (origin is None or origin==f"http://{host}")

    def do_GET(self):
        if not self.same_host():
            return self.respond(403,{"error":"仅支持本机访问"})
        url=urlsplit(self.path)
        path=url.path[1:]
        studio=self.server.studio
        if path=="api/info":
            studio.last_seen=time.monotonic()
            return self.respond(200,studio.info())
        if path=="api/events":
            return self.respond(200,studio.last or {})
        if path=="api/model":
            return self.respond(200,(ASSETS/"model.json").read_bytes())
        if path=="api/observation":
            return self.respond(200,(ASSETS/"observation.json").read_bytes())
        if path=="arm.bin":
            return self.respond(200,(ASSETS/"arm.bin.gz").read_bytes(),"application/octet-stream",True)
        if path=="studio-sdk.py":
            return self.respond(200,Path(__file__).with_name("sdk.py").read_bytes(),"text/plain; charset=utf-8")
        if path in FILES:
            file,kind=FILES[path]
            if (STATIC/file).is_file():
                return self.respond(200,(STATIC/file).read_bytes(),kind)
        return self.respond(404,{"error":"未找到资源"})

    def reject_post(self, code, message):
        # Windows 下带有未读请求体的连接可能被重置，客户端收不到已发出的错误响应。
        # 先返回拒绝结果。限时丢弃小请求的剩余字节，不解析 JSON，也不调用业务接口。
        self.close_connection=True
        self.respond(code,{"error":message})
        try:
            length=int(self.headers.get("Content-Length","0"))
            if 0<length<=65536 and not self.headers.get("Transfer-Encoding"):
                deadline=time.monotonic()+.15
                while length>0:
                    remaining=deadline-time.monotonic()
                    if remaining<=0:break
                    self.connection.settimeout(remaining)
                    chunk=self.rfile.read1(min(8192,length))
                    if not chunk:break
                    length-=len(chunk)
        except (OSError,ValueError):
            pass

    def do_POST(self):
        if not self.same_host() or self.headers.get("X-Dummy-Studio")!="1" or self.headers.get_content_type()!="application/json":
            return self.reject_post(403,"请通过本机上位机或 SDK 调用")
        try:
            n=int(self.headers.get("Content-Length","-1"))
            maximum=2_000_000 if self.path=="/api/bench/inspect" else 262144
            if not 0<=n<=maximum:
                return self.reject_post(413,"请求长度无效")
            if not self.path.startswith("/api/"):
                return self.reject_post(404,"接口不存在")
            data=json.loads(self.rfile.read(n))
            if self.path.startswith("/api/phone/"):
                result=self.server.phone.handle(self.path[11:],data)
                return self.respond(200,result)
            result=self.server.studio.submit(self.path[5:],data)
            return self.respond(200,result)
        except (ValueError,TypeError,OverflowError,RecursionError) as e:
            self.respond(422,{"error":str(e)[:400]})
        except (RuntimeError,TimeoutError) as e:
            if self.path.startswith("/api/phone/"):
                LOG.info("手机同步不可用 %s",e)
            else:
                LOG.warning("规划不可用 %s %s",e,list(self.server.studio.planner.log))
            self.respond(503,{"error":str(e)[:400]})
        except Exception:
            LOG.exception("API error")
            self.respond(500,{"error":"计算未完成，请检查输入与本地运行日志"})
