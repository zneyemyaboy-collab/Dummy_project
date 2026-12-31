"""千跃观察通道。语音、图像问答子进程与硬件接入分离。"""
from __future__ import annotations

import base64
import json
import math
import os
import re
import subprocess
import threading
import time
import uuid
from pathlib import Path

from tools.imitation.cameras import CameraFrame, CamWristWifiClient
from tools.imitation.config import detect_hardware_ports
from workbench.dual_view import validate_pair


QWEN = Path.home() / "QwenDive"
PREVIEW_PERIOD = 1 / 30
_MOTION = re.compile(r"运动解锁|解锁|使能|执行|回零|复位|开爪|合爪|开合夹爪|启动伺服|"
                     r"(?:我需要|请|帮我|给我|去|把|让|替我|能不能|可以).*?(?:夹取|抓取|拿起|拾起|夹起|夹一下|捡起|挪到|转动)|"
                     r"^(?:请|请你|去|请帮我|帮我|我需要你去|给我)?(?:夹取|拿起|拾起|夹起|捡起|夹住(?!了|吗|没))|"
                     r"点击|双击|运行脚本|打开程序|(?:帮我|给我|请把|把|让).*(?:移动|搬|抓取|夹起|放到|挪|按下|打开|关闭|张开|松开|闭合|抓住|抬高|降低)|"
                     r"^(?:请你|请|去)?(?:抓取|抓住|放下|移动|转动|张开|松开|闭合|打开|关闭|启动|操作|切换|控制|搬运|抬高|降低)|"
                     r"\b(?:move[jl]?|execute|enable|unlock|click|run|start|reset)\b", re.I)
_OBSERVE = re.compile(r"分析|观察|看看|看一|看下|看见|识别|描述|判断|找出|检查|什么|哪里|哪[一边个里]|几[个块只]|多少|对齐|积木|色块|"
                      r"有没有|是否|能否|对准|遮挡|颜色|方块|桌面|画面|夹爪|相机|情况|图像|位置|状态|[？?]|吗|"
                      r"\b(?:describe|where|what|identify|analy[sz]e|how)\b", re.I)


def observation_question(text):
    clean = " ".join(str(text).split())
    if not clean or len(clean) > 320:
        raise ValueError("请用一句话描述你想观察的内容。")
    if _MOTION.search(clean) or not _OBSERVE.search(clean):
        raise ValueError("只接受画面问题。没有执行动作或发送图像。")
    return clean


def usb_pair_skew(pair, *, now=None, after=None):
    """取图标记到达时配对。深度分析和勾选等待下一帧时额外校验提问时刻。"""
    now = time.monotonic() if now is None else now
    top, wrist = pair
    if not top or not wrist:
        raise ValueError("等待 USB 双路新画面")
    if not 0 <= now - wrist.mono_time <= 7:
        raise ValueError("USB 画面传输超时")
    if after is not None and min(top.mono_time, wrist.mono_time) <= after:
        raise ValueError("等待提问后的下一次取图")
    return validate_pair(top, wrist, now=wrist.mono_time)


def request_for(pair, question, *, replay=False, usb_after=None, top_only=False):
    """每次只发送所选的实拍或回放。单俯视不携带之前的腕部图。"""
    question = observation_question(question)
    top, wrist = pair
    if top_only:
        if not top or top.name != "cam_top" or not 0 <= time.monotonic() - top.mono_time <= .7:
            raise ValueError("未收到有效俯视画面。")
        return dict(cmd="analyze", id=uuid.uuid4().hex, source="live", top_only=True,
                    question=question, top=base64.b64encode(top.jpeg).decode("ascii"))
    if replay:
        if (not top or not wrist or (top.name, wrist.name) != ("cam_top", "cam_wrist")
                or any(not math.isfinite(f.mono_time) or f.mono_time >= 0 or not f.jpeg for f in pair)):
            raise ValueError("未选择有效的回放帧。")
        skew = abs(top.mono_time - wrist.mono_time) * 1000
    elif usb_after is not None:
        skew = usb_pair_skew(pair, after=usb_after)
    else:
        skew = validate_pair(top, wrist)
    return dict(cmd="analyze", id=uuid.uuid4().hex, source="replay" if replay else "live",
                question=question, skew_ms=round(skew, 1),
                top=base64.b64encode(top.jpeg).decode("ascii"),
                wrist=base64.b64encode(wrist.jpeg).decode("ascii"))


class QwenDiveBridge:
    """本机匿名管道，不开网络接口。仅认可四种固定命令和文本结果。"""
    def __init__(self, notify):
        self.notify = notify
        self.process = None

    def _start(self):
        py = QWEN / ".venv/Scripts/python.exe"
        if not py.is_file() or not (QWEN / "lab/vision.py").is_file():
            raise RuntimeError("未找到本机千跃环境，请检查用户目录下的 QwenDive。")
        script = Path(__file__).with_name("qwendive_worker.py")
        env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME")}
        self.process = subprocess.Popen(
            [str(py), "-B", "-X", "utf8", "-u", str(script)], cwd=QWEN, env=env,
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            text=True, encoding="utf-8", creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        threading.Thread(target=self._read, args=(self.process,), daemon=True, name="qwendive-ipc").start()

    def _read(self, proc):
        try:
            for line in proc.stdout:
                if proc is not self.process:
                    return
                try:
                    event = json.loads(line)
                except ValueError:
                    continue
                if isinstance(event, dict) and event.get("event") in {
                        "mic", "question", "answer", "error", "cancel", "ready", "level"}:
                    self.notify(event)
        finally:
            proc.stdout.close()
            if proc is self.process:
                self.notify({"event": "exit"})

    def send(self, msg):
        if msg.get("cmd") not in ("analyze", "listen", "cancel", "quit"):
            raise ValueError("不支持该请求")
        if self.process is None or self.process.poll() is not None:
            if msg["cmd"] in ("cancel", "quit") or msg.get("enabled") is False:
                return
            self._start()
        try:
            self.process.stdin.write(json.dumps(msg, ensure_ascii=False) + "\n")
            self.process.stdin.flush()
        except (OSError, ValueError) as exc:
            raise RuntimeError("与千跃的连接已断开，请重新开启。") from exc

    def close(self):
        proc, self.process = self.process, None
        if proc is None:
            return
        try:
            proc.stdin.close()  # EOF 触发关闭麦克风并取消本轮推理
        except OSError:
            pass
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=2)


class WorkbenchCameras:
    """仅由人工连接按钮启用。共享工作台的两个相机句柄，不允许语音开关设备。"""
    def __init__(self, top_panel, link, *, usb=False, on_frame=None):
        self.panel = top_panel
        self.link = link
        self.usb = usb
        self._on_frame = on_frame
        self.owner = uuid.uuid4().hex
        self.top = self.wrist = None
        self._started = False
        self.keep_top = False
        self.released = False
        self._end = threading.Event()
        self._frames = [None, None]
        self._lock = threading.Lock()
        self.error = ""
        self.failed = False

    def start(self):
        self.worker = threading.Thread(target=self._connect, daemon=True, name="qwendive-cameras")
        self.worker.start()

    def _check(self):
        ports = detect_hardware_ports()
        if self.link.simulated or not ports.cam_wrist_repl or self.link.cli.port != ports.cam_wrist_repl:
            raise RuntimeError("当前串口未匹配腕部 K230，请核对设备页。")
        snap = self.link.snapshot()
        stationary = getattr(self.link, "stationary_camera_ready", False) is True
        if not snap.connected or not snap.rpc_ready or not (snap.feedback_fresh or stationary):
            raise RuntimeError("请等待工作台收到新的关节反馈。")
        if snap.motion_armed is not False or snap.channel_busy or snap.vision_state != "STOPPED":
            raise RuntimeError("请保持运动锁定，等待任务结束且腕部普通视觉为 STOPPED。")

    def _connect(self):
        try:
            self._check()
            self.error = "正在连接俯视相机…"
            self.top = self.panel.share_top(True)
            if self._end.is_set():
                return
            self.error = "正在连接腕部图像流…"
            if self.usb:
                self._usb_loop()
                return
            host, port = self.link.wrist_preview(self.owner, opening=True)
            self._started = True
            if self._end.is_set():
                return
            self.wrist = CamWristWifiClient(host, port, log=lambda _: None, session_token=self.owner)
            self.wrist.start(wait_ready_s=9)
            self.error = "等待连续新帧…"
            previous = [self.top.latest(), self.wrist.latest()]
            last_pair = time.monotonic()
            # 固定采样周期，避免每次处理开销累加。若处理落后，只读取最新帧。
            due = last_pair + PREVIEW_PERIOD
            while not self._end.wait(max(.001, due - time.monotonic())):
                now = time.monotonic()
                due += PREVIEW_PERIOD
                if due <= now:
                    due = now + PREVIEW_PERIOD
                if not self.link.snapshot().connected:
                    raise RuntimeError("腕部 USB 已断开，已停止双视角。")
                changed = False
                with self._lock:
                    for i, frame in enumerate((self.top.latest(), self.wrist.latest())):
                        prior = previous[i]
                        if frame is None or (prior and frame.seq == prior.seq):
                            continue
                        previous[i] = frame
                        if prior and frame.jpeg != prior.jpeg and (
                                not frame.board_ms or prior.board_ms != frame.board_ms):
                            self._frames[i] = frame
                            changed = True
                    pair = tuple(self._frames)
                if changed and self._on_frame:
                    self._on_frame()
                if all(pair) and min(f.mono_time for f in pair) > time.monotonic() - .7:
                    self.error = ""
                    last_pair = time.monotonic()
                elif time.monotonic() - last_pair > 4:
                    raise RuntimeError("图像流停滞，已停止双视角。请检查 USB 和 Wi-Fi。")
        except (RuntimeError, ValueError, TimeoutError, OSError) as exc:
            self.error = str(exc) if not isinstance(exc, OSError) else "相机通信失败，请检查连接。"
        except Exception:
            self.error = "相机初始化未完成，请检查工作台与网络。"
        finally:
            with self._lock:
                self._frames = [None, None]
            if self.wrist:
                try:
                    self.wrist.stop()
                except Exception:
                    self.error = "请检查腕部取图连接是否已断开。"
            if self._started:
                try:
                    if self.usb:
                        self.link.wrist_preview(self.owner, opening=False, usb=True)
                    else:
                        self.link.wrist_preview(self.owner, opening=False)
                    self.released = True
                except Exception:
                    self.error = "腕部连接已中断，未能确认板端相机已释放。"
            if self.top:
                try:
                    if self.keep_top:
                        self.panel.share_top(False, keep=True)
                    else:
                        self.panel.share_top(False)
                except Exception:
                    self.error = "未确认俯视相机释放，请检查标定页。"
            self.failed = True

    def _usb_loop(self):
        self.link.wrist_preview(self.owner, opening=True, usb=True)
        self._started = True
        self.error = "腕部已连接，正在传输第一对图像…"
        seq = 0
        last_valid = time.monotonic()
        while not self._end.wait(.65):
            if not self.link.snapshot().connected:
                raise RuntimeError("USB 已断开，请检查两台 K230。")
            marker = []

            def at_snapshot():
                marker.append((self.top.latest(), time.monotonic(), time.time()))

            jpeg = self.link.wrist_preview(self.owner, opening=False, usb=True, on_snapshot=at_snapshot)
            if len(marker) != 1:
                raise RuntimeError("缺少腕部取图标记，已暂停双视角。")
            top, taken, wall = marker[0]
            seq += 1
            wrist = CameraFrame("cam_wrist", jpeg, wall, taken, seq)
            usb_pair_skew((top, wrist))
            with self._lock:
                prev = self._frames
                if not prev[0] or (prev[0].seq != top.seq and prev[1].jpeg != jpeg and prev[0].jpeg != top.jpeg):
                    self._frames = [top, wrist]
                    last_valid = time.monotonic()
                    self.error = ""
            if time.monotonic() - last_valid > 8:
                raise RuntimeError("连续画面没有更新，已断开。")

    def latest(self):
        with self._lock:
            return tuple(self._frames) if not self._end.is_set() else (None, None)

    def stop(self, *, keep_top=False):
        self.keep_top = keep_top
        if keep_top:
            self.link.begin_manual_return(self.owner)
        self._end.set()
        self.worker.join(timeout=12)
        if self.worker.is_alive():
            raise RuntimeError("相机仍在释放，等待腕部串口归还。")
        if self._started and not self.released:
            raise RuntimeError(self.error or "腕部资源未确认释放。")
