"""只读双相机接入。实时流只访问本地录制台的两个 GET 端点。"""

from __future__ import annotations

import math
import socket
import threading
import time
from http.client import HTTPException, HTTPResponse
from io import BytesIO

import numpy as np
from PIL import Image

from tools.imitation.cameras import CameraFrame
from tools.imitation.config import CAMERA_NAMES, DEFAULT_DATASETS_DIR


_PORT = 8766
_DATASET = DEFAULT_DATASETS_DIR / "pick_cube_v2_dual"
_LABELS = {"cam_top": "俯视相机", "cam_wrist": "腕部相机"}
_MAX_JPEG = 2 * 1024 * 1024
MAX_AGE_S = 0.7
MAX_SKEW_S = 0.25


def _check_jpeg(data: bytes) -> None:
    if (not isinstance(data, bytes) or len(data) > _MAX_JPEG
            or not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9")):
        raise ValueError("JPEG 图像无效或不完整")
    try:
        with Image.open(BytesIO(data), formats=["JPEG"]) as image:
            if image.size != (640, 480):
                raise ValueError("图像尺寸不符，需要原始 640×480 画面")
            image.load()
    except (OSError, SyntaxError, Image.DecompressionBombError) as exc:
        raise ValueError("JPEG 图像无法解码") from exc


def validate_pair(top: CameraFrame | None, wrist: CameraFrame | None, *,
                  now: float | None = None) -> float:
    """检查原生帧或 MJPEG 帧，返回本机单调时钟的接收时间差，单位 ms。"""
    now = time.monotonic() if now is None else now
    if not math.isfinite(now):
        raise ValueError("当前时间无效")
    for name, frame in zip(CAMERA_NAMES, (top, wrist)):
        label = _LABELS[name]
        if not isinstance(frame, CameraFrame) or frame.name != name:
            raise ValueError(f"{label}缺帧或相机名称不符")
        if not math.isfinite(frame.mono_time) or frame.mono_time < 0:
            raise ValueError(f"{label}接收时间无效，不能使用离线回放")
        if frame.mono_time > now:
            raise ValueError(f"{label}接收时间在未来")
        if frame.mono_time < now - MAX_AGE_S:
            raise ValueError(f"{label}画面超过 700 毫秒，请检查连接")
        try:
            _check_jpeg(frame.jpeg)
        except ValueError as exc:
            raise ValueError(f"{label}的{exc}") from exc
    skew = abs(top.mono_time - wrist.mono_time)
    if skew > MAX_SKEW_S:
        raise ValueError(f"两路接收时间相差 {skew*1000:.0f} 毫秒，超过 250 毫秒")
    return skew * 1000.0


def _read_part(response: HTTPResponse, delimiter: bytes) -> bytes:
    """读取 record.py 写出的一个带 Content-Length 的 MJPEG 分段。"""
    if response.readline(256).rstrip(b"\r\n") != delimiter:
        raise ValueError("图像流已中断或分隔符错误")
    headers = {}
    for _ in range(16):
        line = response.readline(1024)
        if line == b"\r\n":
            break
        key, sep, value = line.partition(b":")
        if not sep or not line.endswith(b"\r\n"):
            raise ValueError("图像分段头无效")
        headers[key.strip().lower()] = value.strip().lower()
    else:
        raise ValueError("图像分段头过长")
    length = headers.get(b"content-length", b"")
    if (headers.get(b"content-type") != b"image/jpeg" or not length.isdigit()
            or not 0 < int(length) <= _MAX_JPEG):
        raise ValueError("图像类型或长度无效")
    jpeg = response.read(int(length))
    if len(jpeg) != int(length) or response.read(2) != b"\r\n":
        raise ValueError("图像流在接收中断开")
    return jpeg


class RecorderSource:
    """不启动硬件，不自动切换回放。每次建立连接均跳过可能已过时的首帧。"""

    def __init__(self):
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._stop.set()
        self._workers = []
        self._sockets = set()
        self._frames = {}
        self._errors = {}
        self._seq = dict.fromkeys(CAMERA_NAMES, 0)

    def start(self) -> None:
        with self._lock:
            if not self._stop.is_set():
                return
            self._stop = threading.Event()
            self._errors = dict.fromkeys(CAMERA_NAMES, "等待连续新帧")
            self._workers = [threading.Thread(target=self._run, args=(name, self._stop),
                                              name=f"dual-view-{name}", daemon=True)
                             for name in CAMERA_NAMES]
            for worker in self._workers:
                worker.start()

    def stop(self) -> None:
        with self._lock:
            self._stop.set()
            self._frames.clear()
            self._errors.clear()
            sockets, workers = list(self._sockets), self._workers
            self._workers = []
        for sock in sockets:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        deadline = time.monotonic() + 0.3
        for worker in workers:
            worker.join(max(0.0, deadline - time.monotonic()))

    def latest(self) -> tuple[CameraFrame | None, CameraFrame | None]:
        with self._lock:
            cutoff = time.monotonic() - MAX_AGE_S
            return tuple(f if f and f.mono_time >= cutoff else None
                         for f in (self._frames.get(name) for name in CAMERA_NAMES))

    @property
    def error(self) -> str:
        with self._lock:
            cutoff = time.monotonic() - MAX_AGE_S
            errors = dict(self._errors)
            for name, frame in self._frames.items():
                if frame.mono_time < cutoff:
                    errors[name] = "画面已过期"
            return "，".join(_LABELS[name] + msg for name, msg in errors.items())

    def _run(self, name: str, stop: threading.Event) -> None:
        while not stop.is_set():
            try:
                with socket.create_connection(("127.0.0.1", _PORT), timeout=MAX_AGE_S) as sock:
                    with self._lock:
                        if stop.is_set():
                            return
                        self._sockets.add(sock)
                    try:
                        self._stream(sock, name, stop)
                    finally:
                        with self._lock:
                            self._sockets.discard(sock)
                return
            except ValueError as exc:
                message = str(exc)
            except TimeoutError:
                message = "未收到连续新帧，请检查录制台画面"
            except (OSError, HTTPException):
                message = "未连接，请检查本机双相机录制台"
            with self._lock:
                if stop.is_set():
                    return
                self._frames.pop(name, None)
                self._errors[name] = message
            stop.wait(0.5)

    def _stream(self, sock: socket.socket, name: str, stop: threading.Event) -> None:
        # 直连回环地址，不使用系统代理，也不跟随重定向。
        sock.sendall((f"GET /mjpg/{name} HTTP/1.0\r\nHost: 127.0.0.1:{_PORT}\r\n\r\n").encode("ascii"))
        with HTTPResponse(sock) as response:
            response.begin()
            boundary = response.headers.get_boundary()
            if (response.status != 200 or not boundary or len(boundary) > 128
                    or response.headers.get_content_type() != "multipart/x-mixed-replace"):
                raise ValueError("未提供有效的 MJPEG 实时流")
            delimiter = b"--" + boundary.encode("ascii")
            previous = None
            last_change = time.monotonic()
            while not stop.is_set():
                jpeg = _read_part(response, delimiter)
                now, pc_time = time.monotonic(), time.time()
                if now - last_change > MAX_AGE_S:
                    raise ValueError("画面冻结，正在等待连续新帧")
                if jpeg == previous:
                    continue  # 同一 JPEG 不刷新最后接收时间。
                _check_jpeg(jpeg)
                first = previous is None
                previous, last_change = jpeg, now
                if first:
                    continue
                with self._lock:
                    if stop.is_set():
                        return
                    self._seq[name] += 1
                    self._frames[name] = CameraFrame(name, jpeg, pc_time, now, self._seq[name])
                    self._errors.pop(name, None)


def replay_pair(episode: int, index: int) -> tuple[CameraFrame, CameraFrame]:
    """显式读取历史记录。负的单调时间保留相对帧龄，并禁止进入实时快照。"""
    if not all(type(v) is int and 0 <= v < 10**9 for v in (episode, index)):
        raise ValueError("回放轨迹号和帧号必须为有效的非负整数")
    path = _DATASET / f"episode_{episode:04d}"
    frames = []
    try:
        with np.load(path / "data.npz", allow_pickle=False) as data:
            timestamp = float(data["timestamps"][index])
            for name in CAMERA_NAMES:
                age = float(data[f"{name}_age_ms"][index]) / 1000.0
                if not math.isfinite(timestamp) or not math.isfinite(age) or age < 0:
                    raise ValueError("回放时间无效")
                jpeg = (path / name / f"{index:06d}.jpg").read_bytes()
                _check_jpeg(jpeg)
                frames.append(CameraFrame(name, jpeg, timestamp - age, -1.0 - age, index))
    except (OSError, IndexError, KeyError, ValueError) as exc:
        raise ValueError(f"无法读取回放轨迹 {episode} 的第 {index} 帧，请核对编号和双路数据") from exc
    return frames[0], frames[1]
