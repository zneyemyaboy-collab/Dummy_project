"""Dummy Studio X 的临时局域网伴随屏。仅转发配对窗口的编辑动作与显示状态。

桌面 HTTP / SDK 保持回环。这里没有设备连接、脚本执行、文件系统浏览或规划入口。
一个配对窗口、一台手机。控制与 JPEG 分开传输，重连只恢复最新快照。
"""
from __future__ import annotations

import asyncio
from collections import deque
import gzip
import ipaddress
import json
import logging
import math
import secrets
import socket
import struct
import threading
import time
from http import HTTPStatus
from pathlib import Path

from .motion import ASSETS, MODEL

LOG = logging.getLogger("studio.phone")
STATIC = Path(__file__).resolve().parent / "static"
LOOPBACK = "127.0.0.1"
DEFAULT_PHONE_PORT = 8793
PAIR_SECONDS = 180
RESUME_SECONDS = 90
ALLOWED_NETWORKS = tuple(ipaddress.ip_network(x) for x in ("192.168.0.0/16", "172.16.0.0/12", "10.0.0.0/8"))
PUBLIC = {
    "/": ("phone.html", "text/html; charset=utf-8"),
    "/phone.js": ("phone.js", "text/javascript; charset=utf-8"),
    "/phone.css": ("phone.css", "text/css; charset=utf-8"),
    "/logo.svg": ("logo.svg", "image/svg+xml"),
    "/tinos-regular.woff2": ("tinos-regular.woff2", "font/woff2"),
    "/tinos-bold.woff2": ("tinos-bold.woff2", "font/woff2"),
    "/display.woff2": ("phone-display.woff2", "font/woff2"),
    "/sc.woff2": ("phone-sc.woff2", "font/woff2"),
    "/licenses.txt": ("licenses.txt", "text/plain; charset=utf-8"),
}
PRIVATE = {
    "/model.json": ("mobile-model.json", "application/json"),
    "/arm.bin": ("mobile-arm.bin.gz", "application/octet-stream"),
}


def interfaces():
    """优先 Wi-Fi，过滤回环、链路本地、代理 TUN 和非私有地址。无需访问互联网。"""
    found = {}
    try:
        import psutil
        stats = psutil.net_if_stats()
        for label, values in psutil.net_if_addrs().items():
            if label in stats and not stats[label].isup:
                continue
            for entry in values:
                if entry.family == socket.AF_INET:
                    found[entry.address] = label
    except (ImportError, OSError):
        pass
    try:
        for entry in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            found.setdefault(entry[4][0], "")
    except OSError:
        pass
    result = []
    for address, label in found.items():
        ip = ipaddress.ip_address(address)
        if not any(ip in net for net in ALLOWED_NETWORKS):
            continue
        name = label.lower()
        priority = 0 if any(k in name for k in ("wi-fi", "wlan", "无线", "wifi")) else 1
        if any(k in name for k in ("virtual", "vmware", "vbox", "vpn", "tun", "wsl")) or address == "192.168.56.1":
            priority = 2
        result.append((priority, address, label))
    out = [dict(address=addr, name=label or "局域网") for _, addr, label in sorted(result)]
    return out + [dict(address=LOOPBACK, name="仅本机预览")]


def _json(data):
    return json.dumps(data, separators=(",", ":"), ensure_ascii=False, allow_nan=False)


def _decode(data):
    if not isinstance(data, str):
        raise ValueError("仅接受文本操作")
    v = json.loads(data)
    if not isinstance(v, dict):
        raise ValueError("操作格式错误")
    return v


def _same(a, b):
    return (isinstance(a, str) and isinstance(b, str) and bool(b) and a.isascii()
            and secrets.compare_digest(a, b))


def _number(value, low, high):
    return type(value) in (float, int) and low <= value <= high and math.isfinite(value)


def _index(value, limit):
    return type(value) is int and 0 <= value < limit


def command(message):
    """构造全新对象，额外字段绝不透传。角度、步长、点位均限制在工作台支持的范围。"""
    action, index, value = message.get("action"), message.get("i"), message.get("value")
    if not _index(message.get("id"), 2**31) or not isinstance(action, str):
        raise ValueError("无效操作")
    out = {"type": "command", "id": message["id"], "action": action}
    if action == "axis" and _index(index, 7):
        bounds = MODEL["limits"][index] if index < 6 else (0, 60)
        if _number(value, *bounds):
            return dict(out, i=index, value=value)
    elif action == "tcp" and _index(index, 6) and _number(value, -1200, 1200):
        return dict(out, i=index, value=value, end=message.get("end") is True)
    elif action in ("select", "pick", "historySeek"):
        if _index(index, {"select": 7, "pick": 48, "historySeek": 100000}[action]):
            return dict(out, i=index)
    elif action == "step" and _number(value, .1, 5) and value in (.1, 1, 5):
        return dict(out, value=value)
    elif action in ("seek", "trialSeek") and _number(value, 0, 1):
        return dict(out, value=value)
    elif action == "rate" and _number(value, .25, 4) and value in (.25, .5, 1, 1.5, 2, 4):
        return dict(out, value=value)
    elif action == "speed" and _number(value, 1, 20):
        return dict(out, value=value)
    elif action == "rename" and isinstance(value, str) and 0 < len(value.strip()) <= 40 and value.isprintable():
        return dict(out, value=value.strip())
    elif action in ("loop", "lock", "overlay", "sync", "play", "historyPlay", "path", "trialPlay", "trialPath") and type(value) is bool:
        return dict(out, value=value)
    elif action == "page" and value in ("pose", "tcp", "teach", "observe"):
        return dict(out, value=value)
    elif action == "preset" and value in ("home", "resting", "observation", "work"):
        return dict(out, value=value)
    elif action == "tool" and value in ("tcp", "gripper_center"):
        return dict(out, value=value)
    elif action in ("record", "update", "restore", "undo", "redo", "previous", "next",
                    "history", "historyClose", "up", "down", "remove"):
        return out
    raise ValueError("不支持此操作或数值越界")


def _now():
    return time.perf_counter() * 1000


class PhoneLink:
    """由 LocalServer 拥有。打开工作台、读状态和列网卡时均不会开启局域网监听。"""
    def __init__(self, studio, desktop_port):
        self.studio = studio
        self.port = desktop_port
        self.lock = threading.Lock()
        self.room = None
        self.closed = False

    def handle(self, action, data):
        with self.lock:
            if self.closed:
                raise RuntimeError("工作台正在关闭")
            if not isinstance(data, dict):
                raise ValueError("请重新打开手机同步")
            if self.room and not self.room.thread.is_alive():
                self.room = None
            if action == "show":
                # 仅唤起已打开窗口的配对面板，不开监听，不更换现有会话。
                self.studio.phone_prompt = int(time.time()*1000)
                return {"show": True}
            if action == "options":
                return {"interfaces": interfaces(), "busy": self.room is not None}
            if action == "start":
                if self.room:
                    raise RuntimeError("已有窗口开启了手机同步，请先在该窗口结束同步")
                address = data.get("address")
                if address not in [v["address"] for v in interfaces()]:
                    raise ValueError("请选择电脑当前使用的局域网地址")
                room = Room(self.studio, self.port, address, data.get("cameras") is True)
                result = room.open()
                self.room = room
                return result
            if action == "stop":
                if self.room:
                    if not _same(data.get("key"), self.room.host_key):
                        raise ValueError("请在原配对窗口结束同步")
                    self.room.close()
                    self.room = None
                return {"closed": True}
            raise ValueError("未知同步请求")

    def close(self):
        with self.lock:
            self.closed = True
            if self.room:
                self.room.close()
                self.room = None


class Room:
    def __init__(self, studio, desktop_port, address, cameras):
        self.studio = studio
        self.origins = {f"http://{host}:{desktop_port}" for host in (LOOPBACK, "localhost")}
        self.address = address
        self.cameras = cameras
        self.host_key = secrets.token_urlsafe(32)
        self.invite = secrets.token_urlsafe(24)
        self.pin = f"{secrets.randbelow(1_000_000):06d}"
        self.session = ""
        self.attempts = 0
        self.ready = threading.Event()
        self.halt = threading.Event()
        self.error = None
        self.host = self.phone = self.camera = None
        self.video = None
        self.pending = None
        self.video_task = None
        self.thread = threading.Thread(target=self._entry, daemon=True, name="studio-phone")
        self.resources = {}
        self.port = 0

    def open(self):
        self.thread.start()
        if not self.ready.wait(7) or self.error:
            self.close()
            raise RuntimeError(self.error or "开启手机同步超时，请重试")
        return dict(address=self.address, url=self.base + "/", key=self.host_key,
                    invite=self.invite, pin=self.pin, expires=PAIR_SECONDS, cameras=self.cameras,
                    socket=f"ws://{LOOPBACK}:{self.port}/host")

    def close(self):
        self.halt.set()
        self.thread.join(3)

    def _entry(self):
        try:
            asyncio.run(self._serve())
        except ImportError:
            self.error = "缺少手机同步依赖，请安装 websockets 15–17 或使用新版便携程序"
        except Exception:
            self.error = "无法开启手机同步，请检查所选网卡与端口"
            LOG.exception("手机同步服务异常")
        finally:
            self.ready.set()

    async def _serve(self):
        from websockets.asyncio.server import serve
        for path, (name, mime) in {**PUBLIC, **PRIVATE}.items():
            payload = ((ASSETS if path in PRIVATE else STATIC) / name).read_bytes()
            zipped = path in ("/phone.js", "/phone.css", "/model.json")
            if zipped:
                payload = gzip.compress(payload, compresslevel=3, mtime=0)
            self.resources[path] = (payload, mime, zipped or path == "/arm.bin")
        config = dict(process_request=self._http, compression=None, server_header=None, max_size=65536,
                      max_queue=8, ping_interval=4, ping_timeout=6, open_timeout=3, close_timeout=.45)
        servers = []
        try:
            for port in (DEFAULT_PHONE_PORT, 0):
                try:
                    local = await serve(self._connection, LOOPBACK, port, **config)
                    servers.append(local)
                    self.port = local.sockets[0].getsockname()[1]
                    if self.address != LOOPBACK:
                        servers.append(await serve(self._connection, self.address, self.port, **config))
                    break
                except OSError:
                    for server in servers:
                        server.close()
                        await server.wait_closed()
                    servers.clear()
                    if port == 0:
                        raise
            self.base = f"http://{self.address}:{self.port}"
            self.deadline = time.monotonic() + PAIR_SECONDS
            started = time.monotonic()
            self.ready.set()
            while not self.halt.is_set():
                await asyncio.sleep(.08)
                now = time.monotonic()
                if self.host is None and now - started > 10:
                    break
                if self.phone is None and now > self.deadline:
                    if self.host:
                        await self.host.send('{"type":"expired"}')
                    break
        finally:
            self.halt.set()
            for server in servers:
                server.close()
            for server in servers:
                await server.wait_closed()
            self.resources.clear()

    def _http(self, conn, request):
        from websockets.datastructures import Headers
        from websockets.http11 import Response
        path, headers = request.path, request.headers
        host = f"{conn.local_address[0]}:{self.port}"
        if self.halt.is_set() or headers.get_all("Host") != [host]:
            return conn.respond(HTTPStatus.FORBIDDEN, "Invalid host")
        origins = headers.get_all("Origin")
        if path == "/host":
            if (conn.local_address[0] != LOOPBACK or conn.remote_address[0] != LOOPBACK or
                    len(origins) != 1 or origins[0] not in self.origins):
                return conn.respond(HTTPStatus.FORBIDDEN, "Local application only")
            return None
        if conn.local_address[0] != self.address or (origins and origins != [self.base]):
            return conn.respond(HTTPStatus.FORBIDDEN, "Same origin only")
        if path in ("/control", "/camera"):
            if origins != [self.base] or (path == "/camera" and not self.cameras):
                return conn.respond(HTTPStatus.FORBIDDEN, "Invalid origin")
            return None
        if path not in self.resources:
            return conn.respond(HTTPStatus.NOT_FOUND, "Not found")
        if path in PRIVATE:
            keys = headers.get_all("X-Phone-Session")
            if len(keys) != 1 or self.phone is None or not _same(keys[0], self.session):
                return conn.respond(HTTPStatus.FORBIDDEN, "Pair first")
        body, kind, zipped = self.resources[path]
        response = Headers({
            "Content-Type": kind, "Content-Length": str(len(body)), "Cache-Control": "no-store",
            "Connection": "close", "X-Content-Type-Options": "nosniff", "Referrer-Policy": "no-referrer",
            "Cross-Origin-Resource-Policy": "same-origin",
            "Content-Security-Policy": "default-src 'self'; style-src 'self' 'unsafe-inline'; "
                f"connect-src 'self' ws://{host}; img-src 'self' blob: data:; object-src 'none'; "
                "base-uri 'none'; frame-ancestors 'none'; form-action 'none'",
        })
        if zipped:
            response["Content-Encoding"] = "gzip"
        return Response(200, "OK", response, body)

    async def _connection(self, ws):
        from websockets.exceptions import ConnectionClosed
        try:
            ws.transport.get_extra_info("socket").setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            packet = _decode(await asyncio.wait_for(ws.recv(), 4))
            key = packet.get("key")
            if self.halt.is_set() or packet.get("type") != "auth":
                return await ws.close(4401, "Pair first")
            if ws.request.path == "/host":
                if self.host or not _same(key, self.host_key):
                    return await ws.close(4403, "Invalid host key")
                self.host = ws
                await ws.send('{"type":"ready"}')
                await self._desktop(ws)
            elif self.host is None:
                await ws.close(4410, "Desktop unavailable")
            elif ws.request.path == "/camera":
                if self.camera or self.phone is None or not _same(key, self.session):
                    return await ws.close(4403, "Not paired")
                self.camera = ws
                await ws.wait_closed()
            else:
                await self._join(ws, key)
        except (ConnectionClosed, TimeoutError, asyncio.TimeoutError):
            pass
        except (TypeError, ValueError, OverflowError, RecursionError):
            await ws.close(4400, "Invalid packet")
        finally:
            if self.host is ws:
                self.host = None
                self.halt.set()
            elif self.phone is ws:
                self.phone = None
                self.deadline = time.monotonic() + RESUME_SECONDS
                self.pending = None
                if self.camera:
                    camera, self.camera = self.camera, None
                    await camera.close()
                if not self.phone:
                    await self._tell_host("waiting")
            elif self.camera is ws:
                self.camera = None

    async def _tell_host(self, state):
        from websockets.exceptions import ConnectionClosed
        if self.host:
            try:
                await self.host.send(_json({"type": "peer", "state": state}))
            except ConnectionClosed:
                self.halt.set()

    async def _join(self, ws, key):
        if self.phone is not None:
            return await ws.close(4409, "Already connected")
        if time.monotonic() > self.deadline:
            return await ws.close(4408, "Invitation expired")
        if not self.session:
            if not (_same(key, self.invite) or (self.attempts < 5 and _same(key, self.pin))):
                self.attempts += 1
                return await ws.close(4403 if self.attempts >= 5 else 4401, "Invalid pairing")
            self.session = secrets.token_urlsafe(32)
            self.invite = self.pin = ""
        elif not _same(key, self.session):
            return await ws.close(4401, "Invalid session")
        self.phone = ws
        await ws.send(_json(dict(type="paired", session=self.session, cameras=self.cameras, now=_now())))
        await self._tell_host("connected")
        times = deque()
        last_id = -1
        async for raw in ws:
            if self.halt.is_set() or self.phone is not ws or self.host is None:
                break
            now = time.monotonic()
            while times and now - times[0] > 1:
                times.popleft()
            if len(times) >= 150 or len(raw) > 768:
                return await ws.close(4429, "Rate exceeded")
            times.append(now)
            msg = _decode(raw)
            if msg.get("type") == "ping" and _number(msg.get("sent"), 0, 1e14):
                await ws.send(_json(dict(type="pong", sent=msg["sent"], now=_now())))
                continue
            if msg.get("type") == "leave":
                self.halt.set()
                await self._tell_host("left")
                return
            try:
                if msg.get("type") != "command":
                    raise ValueError("仅支持调姿、示教和观测")
                edit = command(msg)
                if edit["id"] <= last_id:
                    raise ValueError("旧操作已忽略")
                last_id = edit["id"]
                if not _number(msg.get("at"), _now()-450, _now()+150):
                    raise ValueError("操作已过期，请重试")
                if edit["action"] in ("pick", "remove", "up", "down", "update", "rename", "speed", "record"):
                    selection = msg.get("selected")
                    if not _index(msg.get("revision"), 2**31) or type(selection) is not int or not -1 <= selection < 48:
                        raise ValueError("请等待手机重新同步点位")
                    edit.update(revision=msg["revision"], selected=msg["selected"])
                edit["sent"] = int(time.time()*1000)
            except ValueError as e:
                await ws.send(_json(dict(type="reject", id=msg.get("id", -1), message=str(e))))
                continue
            await self.host.send(_json(edit))

    async def _desktop(self, ws):
        from websockets.exceptions import ConnectionClosed
        async for raw in ws:
            if self.halt.is_set():
                break
            message = _decode(raw)
            if message.get("type") == "end":
                self.halt.set()
                break
            phone = self.phone
            if not phone or message.get("type") not in ("state", "reject", "notice"):
                continue
            message["now"] = _now()
            try:
                await phone.send(_json(message))
            except ConnectionClosed:
                continue
            if self.camera and message["type"] == "state":
                self._video_update(message.get("obs", {}).get("pair"))

    def _video_update(self, pair):
        """只镜像已经显示在配对窗口里的同一对 JPEG，不轮询、不续租观察会话。"""
        if not pair:
            self.pending = None
            return
        stamp = pair.get("mid")
        if stamp == self.video:
            return
        frames = self.studio.observation.mirror_pair(pair["id"], stamp)
        if not frames:
            return
        self.video = stamp
        self.pending = frames
        if not self.video_task or self.video_task.done():
            self.video_task = asyncio.create_task(self._video_send())

    async def _video_send(self):
        from websockets.exceptions import ConnectionClosed
        while self.pending and self.camera and not self.halt.is_set():
            (start, number, top, wrist), self.pending = self.pending, None
            if _now() - start >= 200:
                continue
            try:
                await self.camera.send(struct.pack("<dII", start, number, len(top)) + top + wrist)
            except ConnectionClosed:
                return
