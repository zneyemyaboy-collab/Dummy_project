"""双相机同步拉流模块：cam_top（USB OTG 硬件 JPEG）+ cam_wrist（Wi-Fi TCP 硬件 JPEG）。

设计要点：
1. cam_top：通过 COM15（USB OTG CDC 高速口）传输 K230 硬件 JPEG（media.vencoder 640×480），
   ACT 默认硬件编码全帧输出。双视角在启动时单独校时。
2. cam_wrist：在 tele_stream 接管 COM11 之前，先在 cam_wrist 后台线程启动硬件 JPEG + Wi-Fi TCP 服务
   双视角按发送时间配对。运行期间不抢占遥操作串口。
"""

from __future__ import annotations

import base64
import json
import re
import socket
import struct
import threading
import time
import uuid
from collections import deque
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable, Optional

import serial
from tools.imitation import pairing

from tools.imitation.config import (
    DEFAULT_IMG_HEIGHT,
    DEFAULT_IMG_WIDTH,
    DEFAULT_WRIST_IMG_HEIGHT,
    DEFAULT_WRIST_IMG_WIDTH,
    DEFAULT_WRIST_SKIP,
    DUAL_WRIST_SKIP,
    DEFAULT_WRIST_TCP_PORT,
    detect_hardware_ports,
    load_wifi_config,
)


@dataclass(frozen=True)
class CameraFrame:
    name: str
    jpeg: bytes
    pc_time: float          # time.time()
    mono_time: float        # time.monotonic()
    seq: int
    board_ms: int = 0
    # Windows 3.11 的 monotonic() 分辨率不足以测单帧 USB 耗时。
    # 保留原 mono_time 的时基，另记完整帧交给上位机时的高精度时间。
    received_ns: int = field(default_factory=time.perf_counter_ns, compare=False, repr=False)
    sent_ns: Optional[int] = field(default=None, compare=False, repr=False)


def _read_until(ser: serial.Serial, marker: bytes, timeout: float = 5.0) -> tuple[bytes, bool]:
    deadline = time.monotonic() + timeout
    buf = bytearray()
    while time.monotonic() < deadline:
        n = ser.in_waiting
        if n:
            buf.extend(ser.read(n))
            if marker in buf:
                return bytes(buf), True
        else:
            time.sleep(0.01)
    return bytes(buf), False


def _write_paced(ser: serial.Serial, data: bytes, chunk: int = 32, delay_s: float = 0.003) -> None:
    for i in range(0, len(data), chunk):
        ser.write(data[i:i + chunk])
        ser.flush()
        if i + chunk < len(data):
            time.sleep(delay_s)


def _recv_exact(sock: socket.socket, n: int) -> Optional[bytes]:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


# ==============================================================================
# 1. cam_top（全局相机 / Eye-to-Hand）：USB OTG COM15 硬件 JPEG 15 FPS
# ==============================================================================

CAM_TOP_BOARD_SCRIPT = r"""
import gc, sys, time, ubinascii
from media.sensor import Sensor, CAM_CHN_ID_0
from media.media import MediaManager

W, H, SKIP, QUALITY = __W__, __H__, __SKIP__, 65
_LP_TOP_CLOSED = False
legacy_jpeg = __MPP_JPEG__
s = None
enc = None
link = None
use_hw = False
_pl = None
try:
    import uselect as _sel
    _pl = _sel.poll()
    _pl.register(sys.stdin, _sel.POLLIN)
except Exception:
    _pl = None
try:
    from media.vencoder import Encoder, ChnAttrStr, StreamData
    from media.media import VIDEO_ENCODE_MOD_ID, VENC_DEV_ID, VENC_CHN_ID_0
    if hasattr(Encoder, 'PAYLOAD_TYPE_JPEG'):
        use_hw = True
    elif legacy_jpeg:
        import media.vencoder as ve
        use_hw = all(hasattr(ve, k) for k in (
            'K_PT_JPEG', 'K_VENC_RC_MODE_MJPEG_FIXQP', 'k_venc_chn_attr',
            'kd_mpi_venc_create_chn', 'ALIGN_UP', 'VENC_ALIGN_4K'))
except Exception:
    use_hw = False

try:
    s = Sensor()
    s.reset()
    s.set_framesize(width=W, height=H, chn=CAM_CHN_ID_0)
    if use_hw:
        import uctypes
        s.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)
        enc = Encoder()
        enc.SetOutBufs(VENC_CHN_ID_0, 8, W, H)
        bi = s.bind_info(chn=CAM_CHN_ID_0)
        src = bi['src'] if isinstance(bi, dict) else bi
        dst = (VIDEO_ENCODE_MOD_ID, VENC_DEV_ID, VENC_CHN_ID_0)
        try:
            link = MediaManager.link(src, dst)
        except Exception:
            from mpp import sys as msys
            from mpp.sys_struct import k_mpp_chn
            sc = k_mpp_chn(); sc.mod_id, sc.dev_id, sc.chn_id = src
            dc = k_mpp_chn(); dc.mod_id, dc.dev_id, dc.chn_id = dst
            msys.kd_mpi_sys_unbind(sc, dc)
            link = MediaManager.link(src, dst)
        MediaManager.init()
        if hasattr(Encoder, 'PAYLOAD_TYPE_JPEG'):
            chn_attr = ChnAttrStr(enc.PAYLOAD_TYPE_JPEG, enc.H264_PROFILE_MAIN, W, H)
            enc.Create(VENC_CHN_ID_0, chn_attr)
        else:
            # Older CanMV exposes JPEG FIXQP through MPP but not Encoder.Create.
            import media.vencoder as ve
            attr = ve.k_venc_chn_attr()
            video = attr.venc_attr
            video.type = ve.K_PT_JPEG
            video.pic_width, video.pic_height = W, H
            video.stream_buf_cnt = enc.outbuf_num
            video.stream_buf_size = ve.ALIGN_UP(W * H * 3 // 4, ve.VENC_ALIGN_4K)
            video.profile = enc.H264_PROFILE_MAIN
            rc = attr.rc_attr
            rc.rc_mode = ve.K_VENC_RC_MODE_MJPEG_FIXQP
            rc.mjpeg_fixqp.src_frame_rate = 30
            rc.mjpeg_fixqp.dst_frame_rate = 30
            rc.mjpeg_fixqp.q_factor = QUALITY
            if ve.kd_mpi_venc_create_chn(VENC_CHN_ID_0, attr) != 0:
                raise RuntimeError('jpeg channel failed')
        enc.Start(VENC_CHN_ID_0)
        s.run()
        sd = StreamData()
        def next_frame():
            if enc.GetStream(VENC_CHN_ID_0, sd, 1200) == -1:
                raise RuntimeError('top JPEG timeout')
        for _ in range(3):
            next_frame()
            enc.ReleaseStream(VENC_CHN_ID_0, sd)
        w = sys.stdout.buffer.write if hasattr(sys.stdout, 'buffer') else sys.stdout.write
        w(b'@@TOP_READY HW\n')
        idx = 0
        sent = 0
        while True:
            if _pl is not None and _pl.poll(0):
                ch = sys.stdin.read(1)
                if ch in ('Q', b'Q', '\x03', b'\x03'):
                    break
            next_frame()
            idx += 1
            if SKIP > 1 and (idx % SKIP) != 0:
                enc.ReleaseStream(VENC_CHN_ID_0, sd)
                continue
            if sd.pack_cnt == 1:
                raw = uctypes.bytes_at(sd.data[0], sd.data_size[0])
            else:
                raw = b''.join(uctypes.bytes_at(sd.data[p], sd.data_size[p]) for p in range(sd.pack_cnt))
            enc.ReleaseStream(VENC_CHN_ID_0, sd)
            b64 = ubinascii.b2a_base64(raw, False)
            raw = None
            ts = time.ticks_ms() & 0xFFFFFFFF
            w(b'@@FRM:' + str(len(b64)).encode() + b',' + str(ts).encode() + b'\n')
            w(b64)
            w(b'\n@@END\n')
            b64 = None
            sent += 1
            if (sent & 63) == 0:
                gc.collect()
    else:
        s.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)
        MediaManager.init()
        s.run()
        for _ in range(3):
            s.snapshot(chn=CAM_CHN_ID_0)
        w = sys.stdout.buffer.write if hasattr(sys.stdout, 'buffer') else sys.stdout.write
        w(b'@@TOP_READY SW\n')
        sent = 0
        while True:
            if _pl is not None and _pl.poll(0):
                ch = sys.stdin.read(1)
                if ch in ('Q', b'Q', '\x03', b'\x03'):
                    break
            img = s.snapshot(chn=CAM_CHN_ID_0)
            jpg = img.compress(quality=QUALITY)
            b64 = ubinascii.b2a_base64(memoryview(jpg), False)
            jpg = None
            img = None
            ts = time.ticks_ms() & 0xFFFFFFFF
            w(b'@@FRM:' + str(len(b64)).encode() + b',' + str(ts).encode() + b'\n')
            w(b64)
            w(b'\n@@END\n')
            b64 = None
            sent += 1
            if (sent & 63) == 0:
                gc.collect()
finally:
    _lp_release_ok = True
    try:
        if s is not None:
            s.stop()
    except Exception:
        _lp_release_ok = False
    try:
        if link is not None:
            # Release only the path created above before freeing the encoder.
            from mpp import sys as msys
            from mpp.sys_struct import k_mpp_chn
            sc = k_mpp_chn(); sc.mod_id, sc.dev_id, sc.chn_id = src
            dc = k_mpp_chn(); dc.mod_id, dc.dev_id, dc.chn_id = dst
            msys.kd_mpi_sys_unbind(sc, dc)
            del link
            gc.collect()
    except Exception:
        _lp_release_ok = False
    try:
        if enc is not None:
            enc.Stop(VENC_CHN_ID_0)
            enc.Destroy(VENC_CHN_ID_0)
    except Exception:
        _lp_release_ok = False
    s = enc = sd = _pl = next_frame = None
    gc.collect()
    try:
        MediaManager.deinit()
    except Exception:
        _lp_release_ok = False
    gc.collect()
    _LP_TOP_CLOSED = _lp_release_ok
"""


def _reset_cam_top_via_ctrl(ctrl_port: str, log: Callable[[str], None]) -> None:
    s = serial.Serial(port=None, baudrate=115200, timeout=0.2)
    s.dtr, s.rts, s.port = False, False, ctrl_port
    s.open()
    try:
        s.write(b"\x03\r\n")
        s.flush()
        out, ok = _read_until(s, b"msh />", timeout=3.0)
        if not ok:
            s.write(b"\x03\r\n")
            s.flush()
            _read_until(s, b"msh />", timeout=2.0)
        s.reset_input_buffer()
        s.write(b"/sdcard/micropython\r\n")
        s.flush()
        _read_until(s, b"[mpy] enter repl", timeout=6.0)
        time.sleep(0.2)
        s.read(s.in_waiting or 1024)
        log(f"[cam_top] 已通过 {ctrl_port} 重启 /sdcard/micropython 并进入 REPL")
    finally:
        s.close()


_USB_ROLE_MAP = {
    "top": ("top", "cam_top"),
    "cam_top": ("top", "cam_top"),
    "wrist": ("wrist", "cam_wrist"),
    "cam_wrist": ("wrist", "cam_wrist"),
}

_ACTIVE_USB_ROLE_PORTS: set[str] = set()
_ACTIVE_USB_ROLE_LOCK = threading.Lock()

_USB_STEP_INJECT_RULES: tuple[tuple[str, str], ...] = (
    ("s = Sensor()", "sensor_create"),
    ("s.reset()", "sensor_reset"),
    ("MediaManager.init()", "media_init"),
    ("enc.Start(VENC_CHN_ID_0)", "encoder_start"),
    ("s.run()", "sensor_run"),
    ("for _ in range(3):", "warmup"),
)
_USB_BOARD_STAGES = frozenset(stage for _, stage in _USB_STEP_INJECT_RULES)
_USB_STARTUP_STAGES = frozenset({
    "idle",
    "open",
    "identity",
    "preflight",
    "soft_refresh",
    "reverify",
    "sync",
    "raw_repl",
    "upload",
    "waiting_ready",
    "first_frame",
    "streaming",
}) | _USB_BOARD_STAGES
_USB_STEP_RE = re.compile(rb"(?:^|(?<=[\r\n]))(?:OK)?@@USB_STEP:([a-z_]+)\r?\n")


def _inject_usb_step_prints(lines: list[str]) -> list[str]:
    step_by_stmt = dict(_USB_STEP_INJECT_RULES)
    injected: list[str] = []
    for ln in lines:
        step = step_by_stmt.get(ln.strip())
        if step is not None:
            indent = ln[:len(ln) - len(ln.lstrip())]
            injected.append(f"{indent}print('@@USB_STEP:{step}')")
        injected.append(ln)
    return injected


def _build_cam_top_board_script(
    width: int,
    height: int,
    skip: int,
    legacy_jpeg: bool,
    *,
    trace_usb_steps: bool = False,
) -> bytes:
    script_text = (
        CAM_TOP_BOARD_SCRIPT
        .replace("__W__", str(width))
        .replace("__H__", str(height))
        .replace("__SKIP__", str(skip))
        .replace("__MPP_JPEG__", str(bool(legacy_jpeg)))
    )
    lines = [
        ln for ln in script_text.splitlines()
        if ln.strip() and not ln.lstrip().startswith("#")
    ]
    if trace_usb_steps:
        lines = _inject_usb_step_prints(lines)
    return ("\n".join(lines) + "\n").encode("utf-8")


def _parse_last_usb_step(buf: bytes | bytearray) -> Optional[str]:
    ready_pos = buf.find(b"@@TOP_READY")
    view = buf[:ready_pos] if ready_pos >= 0 else buf
    last_step: Optional[str] = None
    for match in _USB_STEP_RE.finditer(view):
        step = match.group(1).decode("ascii")
        if step in _USB_BOARD_STAGES:
            last_step = step
    return last_step

# 拆分为三条简短只读预检查询，避免 CanMV 友好 REPL 单行缓冲过长，且不污染板端 globals()。
_USB_ROLE_PREFLIGHT_CORE = (
    "import sys;M=sys.modules\n"
    "v=g.get('_LP_TOP_CLOSED')\n"
    "cl='N' if v is None else 'T' if v is True else 'F' if v is False else 'U'\n"
    "sp=getattr(M.get('standby_power'),'_profiles',None) is None\n"
    "cw=g.get('_CW_STATE') is None;hd=g.get('_HUD') is None\n"
    "dm=not(any(M.get(m) is not None for m in ('dummy_controller','tele_stream','dummy_arm','arm_controller'))"
    " or any(g.get(k) not in (None,False) for k in ('dummy_controller','tele_stream','_TELE_STATE','_DUMMY_CTRL','_DUMMY_RUNNING')))\n"
    "print('DUAL_'+'P1',cl,int(sp),int(cw),int(hd),int(dm))"
)

_USB_ROLE_PREFLIGHT_VISION = (
    "import sys;G=getattr;C=callable;N=None;vs=sys.modules.get('vision_service');S=[g.get('_VISION_SERVICE')]\n"
    "R=lambda o,ks:any(G(o,a,0) for a in ks) or (C(G(o,'is_running',0)) and o.is_running())\n"
    "vk=not any(g.get(k) for k in ('_VISION_TASK','_VISION_RUNNING','vision_task'))\n"
    "if vs is not N:\n"
    " if R(vs,('running','_running')):vk=0\n"
    " S+=[G(vs,a,N) for a in ('_service','_svc','_instance','service','_vision_service','_s','_inst')]\n"
    " gs=G(vs,'get_service',N)\n"
    " if C(gs):\n"
    "  try:\n"
    "   x=gs();S.append(x);st=x.status(False);d=isinstance(st,dict);K=('state','status');T='thread_running'\n"
    "   sk=[st[k] for k in K if k in st] if d else [G(st,k) for k in K if hasattr(st,k)]\n"
    "   if not sk or any(u!='STOPPED' for u in sk) or (st.get(T) if d else G(st,T,N)) is not False:vk=0\n"
    "  except Exception:vk=0\n"
    "for x in S:\n"
    " if x is not N and (R(x,('running','_running','active')) or G(x,'current_task',N) is not N or G(x,'task',N) is not N):vk=0\n"
    "print('DUAL_'+'P2',int(vk))"
)

_USB_ROLE_PREFLIGHT_FLAGS = (
    "import os,sys;M=sys.modules\n"
    "of=not(any(g.get(k) for k in ('_OFFLINE_ACTION','OFFLINE_ACTION','_OFFLINE_RUNNING','offline_action','offline_running','_OFFLINE_MODE','offline_mode','_OFFLINE_MOTION_TEST','offline_motion_test'))"
    " or any(getattr(M.get(m),a,0) for m in ('offline_action','action_player','offline_motion_test') for a in ('running','_running','active','enabled')))\n"
    "for n in ('offline_motion_test.enable','offline_motion_test.running','offline_action.flag','offline_action.lock','offline_action.running','offline.flag','offline_mode.flag','.offline_action'):\n"
    " for d in (('/sdcard/','/data/','/') if 'motion' in n else ('/sdcard/',)):\n"
    "  try:\n   os.stat(d+n);of=0\n  except OSError:\n   pass\n"
    "mk=0\n"
    "try:\n os.stat('/sdcard/dual_usb_wrist.marker');mk=1\nexcept OSError:\n pass\n"
    "print('DUAL_'+'P3',int(of),int(mk))"
)


class CamTopClient:
    """后台线程从 cam_top (USB OTG COM15) 持续拉取 640×480 硬件 JPEG 帧。"""

    def __init__(self, data_port: str, ctrl_port: Optional[str] = None, *,
                 width: int = DEFAULT_IMG_WIDTH, height: int = DEFAULT_IMG_HEIGHT,
                 skip: int = 2, stale_timeout_s: float = 3.5, preview_only: bool = False,
                 legacy_jpeg: bool = False, sync_clock: bool = False,
                 usb_role: Optional[str] = None,
                 log: Callable[[str], None] = print):
        if usb_role is None:
            self.usb_role: Optional[str] = None
            self._frame_name = "cam_top"
        else:
            if not isinstance(usb_role, str) or usb_role not in _USB_ROLE_MAP:
                raise ValueError(f"不支持的 usb_role：{usb_role!r}")
            self.usb_role, self._frame_name = _USB_ROLE_MAP[usb_role]
        self.data_port = data_port
        self.ctrl_port = ctrl_port
        self.preview_only = preview_only
        self.legacy_jpeg = legacy_jpeg
        self.sync_clock = sync_clock
        self.clock = None
        self._history = deque(maxlen=pairing.WINDOW)
        self.invalid_packets = self.coalesced = 0
        self.encoder = "unknown"
        self.startup_stage = "idle"
        self.width = width
        self.height = height
        self.skip = max(1, int(skip))
        self.stale_timeout_s = max(0.2, float(stale_timeout_s))
        self.log = log

        self._lock = threading.Lock()
        self._frame: Optional[CameraFrame] = None
        self._fps = 0.0
        self._error: Optional[str] = None
        self._reconnects = 0
        self._ready = threading.Event()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    @property
    def fps(self) -> float:
        return self._fps

    @property
    def error(self) -> Optional[str]:
        return self._error

    @property
    def reconnects(self) -> int:
        return self._reconnects

    def latest(self) -> Optional[CameraFrame]:
        with self._lock:
            return self._frame

    def history(self):
        with self._lock:
            return tuple(self._history)

    def _set_startup_stage(self, stage: str) -> None:
        if self.usb_role is not None and stage in _USB_STARTUP_STAGES:
            self.startup_stage = stage

    def start(self, wait_ready_s: float = 16.0) -> None:
        if self.usb_role is not None and self._thread is not None and self._thread.is_alive():
            raise RuntimeError(f"{self._frame_name} ({self.data_port}) 已在运行，禁止重复启动")
        self._stop.clear()
        self._ready.clear()
        self._error = None
        if self.usb_role is not None:
            self.startup_stage = "idle"
        self._thread = threading.Thread(target=self._run, daemon=True, name=self._frame_name)
        self._thread.start()
        if not self._ready.wait(timeout=wait_ready_s) or self._error:
            if self.usb_role is not None:
                self.stop()
            else:
                self._stop.set()
            raise RuntimeError(f"{self._frame_name} ({self.data_port}) 启动超时：{self._error or '未收到首帧'}")

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5.0)
            if not self._thread.is_alive():
                self._thread = None

    def _eval_usb_preflight_part(self, ser, script: str, tag: str, pattern: bytes) -> re.Match:
        if ser.in_waiting:
            raise RuntimeError("USB 串口仍有活动")
        query = f"exec({script!r},{{'g':globals()}})\r\n".encode("ascii")
        _write_paced(ser, query, chunk=64, delay_s=0.002)
        ser.flush()
        reply, ok = _read_until(ser, b">>> ", 2.0)
        if not ok:
            raise RuntimeError(f"{self._frame_name} 预检({tag})超时，REPL 未返回提示符")
        match = re.search(pattern, reply)
        if not match:
            raise RuntimeError(f"{self._frame_name} 预检({tag})输出无效：{reply[-160:]!r}")
        return match

    def _run_usb_role_preflight(self, ser) -> dict[str, object]:
        m1 = self._eval_usb_preflight_part(
            ser,
            _USB_ROLE_PREFLIGHT_CORE,
            "core",
            rb"(?:^|[\r\n])DUAL_P1 ([NTFU]) ([01]) ([01]) ([01]) ([01])\r?\n",
        )
        m2 = self._eval_usb_preflight_part(
            ser,
            _USB_ROLE_PREFLIGHT_VISION,
            "vision",
            rb"(?:^|[\r\n])DUAL_P2 ([01])\r?\n",
        )
        m3 = self._eval_usb_preflight_part(
            ser,
            _USB_ROLE_PREFLIGHT_FLAGS,
            "flags",
            rb"(?:^|[\r\n])DUAL_P3 ([01]) ([01])\r?\n",
        )
        cl = m1.group(1).decode("ascii")
        ok_sp, ok_cw, ok_hd, ok_dm = (int(g) == 1 for g in m1.groups()[1:])
        ok_vs = int(m2.group(1)) == 1
        ok_of, mk = (int(g) == 1 for g in m3.groups())

        if cl == "F":
            raise RuntimeError(f"{self._frame_name} 上次采集未正常释放 (_LP_TOP_CLOSED=False)")
        if cl not in ("N", "T"):
            raise RuntimeError(f"{self._frame_name} 上次采集释放状态不确定 (_LP_TOP_CLOSED 非 None/True)")
        if not ok_sp:
            raise RuntimeError(f"{self._frame_name} 存在未恢复的 standby_power._profiles")
        if not ok_cw:
            raise RuntimeError(f"{self._frame_name} 存在活动 _CW_STATE")
        if not ok_hd:
            raise RuntimeError(f"{self._frame_name} 存在活动 _HUD")
        if not ok_vs:
            raise RuntimeError(f"{self._frame_name} 正在运行视觉任务或 vision_service 未明确 STOPPED")
        if not ok_of:
            raise RuntimeError(f"{self._frame_name} 存在离线动作标志")
        if not ok_dm:
            raise RuntimeError(f"{self._frame_name} 检测到控制固件或活动 dummy_controller")
        if self.usb_role == "wrist":
            if not mk:
                raise RuntimeError(f"{self._frame_name} 缺少专用相机镜像标记 /sdcard/dual_usb_wrist.marker")
        elif self.usb_role == "top":
            if mk:
                raise RuntimeError(f"{self._frame_name} 检测到腕部镜像标记 /sdcard/dual_usb_wrist.marker")
        else:
            raise RuntimeError(f"未知的 usb_role：{self.usb_role!r}")

        return {
            "cl": cl,
            "ok_sp": ok_sp,
            "ok_cw": ok_cw,
            "ok_hd": ok_hd,
            "ok_vs": ok_vs,
            "ok_of": ok_of,
            "mk": mk,
            "ok_dm": ok_dm,
        }

    def _prepare_usb_role(self, ser) -> None:
        """双 USB 专用只读相机预检；仅允许旧俯视板在严格条件满足时预览前软刷新一次。"""
        self._set_startup_stage("preflight")
        state = self._run_usb_role_preflight(ser)
        if self.usb_role != "top":
            # 腕部绝对禁止软重启。
            return
        if state["cl"] == "N":
            # 冷启动（_LP_TOP_CLOSED is None）跳过软刷新。
            return
        # 仅当 usb_role=="top" 且已通过 verify_open_port 与全部预检，_LP_TOP_CLOSED 严格为 True，
        # 无降频快照/控制固件/腕部标记/离线动作标志/活动任务，且友好 REPL 空闲时，允许发一次 b"\x04"。
        if not (
            state["cl"] == "T"
            and state["ok_sp"]
            and state["ok_cw"]
            and state["ok_hd"]
            and state["ok_vs"]
            and state["ok_of"]
            and (not state["mk"])
            and state["ok_dm"]
        ):
            raise RuntimeError(f"{self._frame_name} 不满足俯视解释器软刷新条件")
        if ser.in_waiting:
            raise RuntimeError(f"{self._frame_name} 软刷新前串口仍有活动，未发送软重启")

        self._set_startup_stage("soft_refresh")
        ser.write(b"\x04")
        ser.flush()
        _, ok = _read_until(ser, b">>> ", 5.0)
        if not ok:
            raise RuntimeError(f"{self._frame_name} 俯视板解释器软刷新后未重新就绪")
        time.sleep(0.05)
        if ser.in_waiting:
            raise RuntimeError(f"{self._frame_name} 俯视板软刷新后端口仍有活动，未继续启动")

        self._set_startup_stage("reverify")
        from tools.imitation.usb_roles import verify_open_port
        if verify_open_port(ser, self.usb_role) is False:
            raise RuntimeError(f"{self._frame_name} 软刷新后 USB 身份校验失败")

        post = self._run_usb_role_preflight(ser)
        if post["cl"] != "N":
            raise RuntimeError(f"{self._frame_name} 软刷新后解释器状态未重置，拒绝重复软刷新")
        self.log("[cam_top] 上轮图传已释放，俯视解释器已软刷新并重新通过校验")

    def _prepare_preview(self, ser):
        """仅处理已由本工作台退出的俯视脚本，不触碰腕部或未恢复的频率快照。"""
        if self.usb_role is not None:
            self._prepare_usb_role(ser)
            return
        if not self.legacy_jpeg or not (self.preview_only or self.sync_clock):
            return
        ports = detect_hardware_ports()
        if not self.ctrl_port or (self.data_port, self.ctrl_port) != (ports.cam_top_otg, ports.cam_top_ctrl):
            raise RuntimeError("俯视板身份发生变化")
        query = (b"import sys; print('LP_READY',globals().get('_LP_TOP_CLOSED'),"
                 b"getattr(sys.modules.get('standby_power'),'_profiles',None) is None)\r\n")
        ser.write(query)
        reply, ok = _read_until(ser, b">>> ", 1.5)
        if not ok or not re.search(rb"LP_READY (None|True) True\r?\n", reply):
            raise RuntimeError("俯视相机未确认唤醒和释放")
        # 已实测：旧版 OV5647 在同一解释器中第二次初始化可能不再出图。
        # 只有确认前次摄像结束且没有待恢复的档位时，才刷新俯视解释器。
        if b"LP_READY True True" in reply:
            ser.write(b"\x04")
            _, ok = _read_until(ser, b">>> ", 5.)
            if not ok:
                raise RuntimeError("俯视板解释器未重新就绪")
            self.log("[cam_top] 上轮图传已释放，俯视解释器已刷新")

    def _open_repl(self) -> serial.Serial:
        if self.usb_role is not None:
            self._set_startup_stage("open")
            from tools.imitation.usb_roles import verify_open_port
            port = serial.Serial(port=None, baudrate=115200, timeout=0.05, write_timeout=0.8)
            port.dtr = True  # CanMV CDC v1.8 gates its REPL on DTR.
            port.rts = False
            port.port = self.data_port
            port.open()
            try:
                time.sleep(0.15)
                if port.in_waiting:
                    raise RuntimeError(f"{self._frame_name} 端口已有数据，未打断现有任务")
                port.write(b"\r\n")
                port.flush()
                if not _read_until(port, b">>> ", 1.2)[1]:
                    raise RuntimeError(f"{self._frame_name} 解释器未空闲，未重置")
                self._set_startup_stage("identity")
                if verify_open_port(port, self.usb_role) is False:
                    raise RuntimeError(f"{self._frame_name} USB 身份校验失败")
                return port
            except BaseException:
                port.close()
                raise
        if self.sync_clock:
            ports = detect_hardware_ports()
            if (self.data_port, self.ctrl_port) != (ports.cam_top_otg, ports.cam_top_ctrl):
                raise RuntimeError("俯视相机 USB 身份未通过复核")
            port = serial.Serial(port=None, baudrate=115200, timeout=.05, write_timeout=.8)
            port.dtr = port.rts = False
            port.port = self.data_port
            port.open()
            try:
                time.sleep(.15)
                if port.in_waiting:
                    raise RuntimeError("俯视端口已有数据，未打断现有任务")
                port.write(b"\r\n")
                if not _read_until(port, b">>> ", 1.2)[1]:
                    raise RuntimeError("俯视解释器未空闲，未重置")
                return port
            except BaseException:
                port.close()
                raise
        for attempt in range(2):
            ser = serial.Serial(self.data_port, 115200, timeout=0.05, write_timeout=0.8)
            try:
                # CanMV v1.2.2 USB OTG REPL: 先发 \r\n（避免误触发 [mpy] exit）；若上次推流仍在进行，发 Q 优雅退回 REPL
                ser.write(b"\r\n")
                ser.flush()
                _, ok = _read_until(ser, b">>> ", timeout=0.5)
                if not ok:
                    ser.write(b"Q\n")
                    ser.flush()
                    _read_until(ser, b"\x04>", timeout=0.6)
                    ser.write(b"\x02\r\n")
                    ser.flush()
                    _, ok = _read_until(ser, b">>> ", timeout=0.6)
                if ok:
                    time.sleep(0.05)
                    if ser.in_waiting:
                        ser.read(ser.in_waiting)
                    return ser
            except Exception as exc:
                self.log(f"[cam_top] 第 {attempt + 1} 次连 {self.data_port} 未就绪：{exc}")
            ser.close()
            if self.ctrl_port and (not self.preview_only or attempt == 0):
                _reset_cam_top_via_ctrl(self.ctrl_port, self.log)
        raise RuntimeError(f"无法进入 cam_top REPL ({self.data_port})")

    def _run(self) -> None:
        acquired_usb_port = False
        if self.usb_role is not None:
            self.startup_stage = "idle"
            with _ACTIVE_USB_ROLE_LOCK:
                if self.data_port in _ACTIVE_USB_ROLE_PORTS:
                    self._error = repr(RuntimeError(f"{self._frame_name} ({self.data_port}) 端口已被占用"))
                    self._ready.set()
                    return
                _ACTIVE_USB_ROLE_PORTS.add(self.data_port)
                acquired_usb_port = True
        try:
            self._run_loop()
        finally:
            if acquired_usb_port:
                with _ACTIVE_USB_ROLE_LOCK:
                    _ACTIVE_USB_ROLE_PORTS.discard(self.data_port)

    def _run_loop(self) -> None:
        seq = 0
        need_reset = False
        script_bytes = _build_cam_top_board_script(
            self.width,
            self.height,
            self.skip,
            self.legacy_jpeg,
            trace_usb_steps=(self.usb_role is not None),
        )
        while not self._stop.is_set():
            ser = None
            out2 = b""
            in_raw_repl = False
            script_launched = False
            script_ended = False
            try:
                if need_reset and self.ctrl_port and self.usb_role is None:
                    try:
                        _reset_cam_top_via_ctrl(self.ctrl_port, self.log)
                    except Exception as rst_exc:
                        self.log(f"[cam_top] 控制口重启失败：{rst_exc}")
                ser = self._open_repl()
                self._prepare_preview(ser)
                with self._lock:
                    self._history.clear()
                    self._frame = None
                if self.sync_clock:
                    self._set_startup_stage("sync")
                    self.clock = pairing.sync_idle(ser)
                out2, ok2 = b"", False
                for up_try in range(2):
                    self._set_startup_stage("raw_repl")
                    if ser.in_waiting:
                        ser.read(ser.in_waiting)
                    ser.write(b"\x01")
                    ser.flush()
                    out, ok = _read_until(ser, b"raw REPL; CTRL-B to exit\r\n>", timeout=2.5)
                    if not ok:
                        raise RuntimeError(f"{self._frame_name} Raw REPL 失败：{out[-120:]!r}")
                    in_raw_repl = True
                    if ser.in_waiting:
                        ser.read(ser.in_waiting)

                    self._set_startup_stage("upload")
                    # USB OTG 同样按 128B/2ms 分块写入（总耗时 <50ms），彻底杜绝 CanMV v1.2.2 Raw REPL RX 溢出错位
                    _write_paced(ser, script_bytes, chunk=128, delay_s=0.002)
                    ser.write(b"\x04")
                    ser.flush()
                    script_launched = True
                    script_ended = False

                    self._set_startup_stage("waiting_ready")
                    # 边等 @@TOP_READY 边监测 \x04> 异常退出，报错 0.1s 内立判而不再死等 9 秒
                    deadline = time.monotonic() + 8.0
                    buf_r = bytearray()
                    ok2 = False
                    while time.monotonic() < deadline and not self._stop.is_set():
                        n = ser.in_waiting
                        if n:
                            buf_r.extend(ser.read(n))
                            if self.usb_role is not None:
                                step = _parse_last_usb_step(buf_r)
                                if step is not None:
                                    self._set_startup_stage(step)
                            if b"@@TOP_READY" in buf_r:
                                ok2 = True
                                break
                            if b"\x04>" in buf_r:
                                script_ended = True
                                break
                        else:
                            time.sleep(0.01)
                    out2 = bytes(buf_r)
                    if ok2:
                        break
                    if up_try == 0 and (b"SyntaxError" in out2 or b"IndentationError" in out2):
                        ser.write(b"\x02\r\n")
                        ser.flush()
                        _read_until(ser, b">>> ", timeout=1.0)
                        in_raw_repl = False
                        script_launched = False
                        continue
                    break
                if not ok2:
                    raise RuntimeError(f"{self._frame_name} 相机启动失败：{out2[-180:]!r}")

                self._set_startup_stage("first_frame")
                self.encoder = ("hardware" if b"@@TOP_READY HW" in out2 else
                                "software" if b"@@TOP_READY SW" in out2 else "unknown")
                # CDC 有时将就绪标记和第一帧合并返回。
                buf = bytearray(out2.partition(b"@@TOP_READY")[2])
                fps_t = time.monotonic()
                last_frame_m = fps_t
                fps_cnt = 0
                self._error = None
                if need_reset:
                    self._reconnects += 1
                    self.log(f"[cam_top] 自动恢复成功（累计重连 {self._reconnects} 次）")
                need_reset = False

                while not self._stop.is_set():
                    chunk = ser.read(ser.in_waiting or 1)
                    if chunk:
                        buf.extend(chunk)
                    latest_item = None
                    while True:
                        idx = buf.find(b"@@FRM:")
                        if idx < 0:
                            if len(buf) > 16:
                                del buf[:-16]
                            break
                        if idx > 0:
                            del buf[:idx]
                        nl = buf.find(b"\n")
                        if nl < 0:
                            break
                        hdr = bytes(buf[6:nl]).strip().split(b",")
                        try:
                            b64_len = int(hdr[0])
                            b_ms = int(hdr[1]) if len(hdr) > 1 else 0
                        except ValueError:
                            del buf[:nl + 1]
                            continue
                        end_pos = buf.find(b"@@END", nl + 1)
                        if end_pos < 0:
                            break
                        payload = bytes(buf[nl + 1:end_pos]).strip()
                        del buf[:end_pos + 5]
                        if len(payload) != b64_len:
                            continue
                        try:
                            latest_item = (base64.b64decode(payload), b_ms)
                        except Exception:
                            continue

                    now_m = time.monotonic()
                    if latest_item is not None:
                        jpg, b_ms = latest_item
                        stamp = time.perf_counter_ns()
                        if self.sync_clock:
                            jpg, extra = pairing.latest_jpeg(jpg)
                            self.coalesced += extra
                            if jpg is None:
                                self.invalid_packets += 1
                                if now_m-last_frame_m >= self.stale_timeout_s:
                                    raise TimeoutError(
                                        f"{self._frame_name} JPEG 连续无效"
                                        if self.usb_role is not None else "俯视 JPEG 连续无效"
                                    )
                                continue
                        sent = self.clock.sent_ns(b_ms, stamp) if self.clock else None
                        seq += 1
                        fps_cnt += 1
                        last_frame_m = now_m
                        if now_m - fps_t >= 0.5:
                            self._fps = fps_cnt / (now_m - fps_t)
                            fps_t = now_m
                            fps_cnt = 0
                        with self._lock:
                            self._frame = CameraFrame(self._frame_name, jpg, time.time(), now_m, seq, b_ms, stamp, sent)
                            self._history.append(self._frame)
                        if not self._ready.is_set():
                            self._set_startup_stage("streaming")
                            self._ready.set()
                            self.log(f"[{self._frame_name}] 就绪 ({self.data_port}, {self.width}×{self.height}, {self.encoder} JPEG, 首帧 {len(jpg)}B)")
                    elif now_m - last_frame_m >= self.stale_timeout_s:
                        raise TimeoutError(f"超过 {self.stale_timeout_s:.1f}s 未收到新帧")
            except Exception as exc:
                self._fps = 0.0
                self._error = repr(exc)
                if self.preview_only or self.usb_role is not None:
                    # 本机双视角在首次直连失败或 USB 掉线时终止，不循环重置控制板。
                    self._ready.set()
                    return
                if not self._stop.is_set():
                    self.log(f"[cam_top] 异常（将自动重连）：{exc}")
                    need_reset = True
            finally:
                if ser is not None:
                    if self.usb_role is not None:
                        if script_launched and not script_ended:
                            try:
                                ser.write(b"Q\n")
                                ser.flush()
                                tail, ended = _read_until(ser, b"\x04>", timeout=0.6)
                                if not ended and b">>> " not in tail:
                                    if b"@@TOP_READY" not in out2 or tail.count(b"@@FRM:") >= 2:
                                        ser.write(b"\x03")
                                        ser.flush()
                                        _read_until(ser, b"\x04>", timeout=2.5)
                                    else:
                                        tail2, ended2 = _read_until(ser, b"\x04>", timeout=2.0)
                                        if not ended2 and b">>> " not in tail2:
                                            ser.write(b"\x03")
                                            ser.flush()
                                            _read_until(ser, b"\x04>", timeout=2.0)
                                ser.write(b"\x02\r\n")
                                ser.flush()
                                _read_until(ser, b">>> ", timeout=1.0)
                            except Exception:
                                pass
                        elif in_raw_repl:
                            try:
                                ser.write(b"\x02\r\n")
                                ser.flush()
                                _read_until(ser, b">>> ", timeout=1.0)
                            except Exception:
                                pass
                    elif self._stop.is_set() and not need_reset and b"@@TOP_READY" in out2:
                        # 优雅发送 Q 让板端脚本安全释放编码器并退回 >>>，保留 /sdcard/micropython 常驻，下次秒启
                        try:
                            ser.write(b"Q\n")
                            ser.flush()
                            tail, ended = _read_until(ser, b"\x04>", timeout=0.6)
                            # 部分俯视板的 USB CDC 在拍摄中不转交 Q。只有本线程已
                            # 启动图传并在 Q 之后仍持续收帧，才中断本轮俯视脚本。
                            # 板端 finally 负责 Sensor.stop、解绑、清理编码器和媒体池。
                            if (not ended and b">>> " not in tail and b"@@TOP_READY" in out2
                                    and tail.count(b"@@FRM:") >= 2):
                                ser.write(b"\x03")
                                _read_until(ser, b"\x04>", timeout=2.5)
                            ser.write(b"\x02\r\n")
                            ser.flush()
                            _read_until(ser, b">>> ", timeout=0.7)
                        except Exception:
                            pass
                    try:
                        ser.close()
                    except Exception:
                        pass
            if self.usb_role is not None:
                return
            if need_reset and not self._stop.is_set() and self.usb_role is None:
                self._stop.wait(0.4)


# ==============================================================================
# 2. cam_wrist（腕部相机 / Eye-in-Hand）：后台 Wi-Fi TCP 硬件 JPEG 15 FPS
# ==============================================================================

CAM_WRIST_START_SCRIPT = r"""
import gc, time, network, socket, _thread, uctypes
from media.sensor import Sensor, CAM_CHN_ID_0
from media.media import MediaManager, VIDEO_ENCODE_MOD_ID, VENC_DEV_ID, VENC_CHN_ID_0
from media.vencoder import Encoder, ChnAttrStr, StreamData

def _cw_stop():
    st = globals().get('_CW_STATE')
    if st is None:
        return 'not_running'
    st['stop'] = True
    try:
        if st.get('conn'): st['conn'].close()
    except Exception: pass
    # Wait for background worker to exit BEFORE tearing down Sensor/Encoder/MediaManager
    t0 = time.ticks_ms()
    while st.get('alive') and time.ticks_diff(time.ticks_ms(), t0) < 2000:
        time.sleep_ms(30)
    try:
        if st.get('srv'): st['srv'].close()
    except Exception: pass
    try:
        if st.get('sensor'): st['sensor'].stop()
    except Exception: pass
    try:
        if st.get('link') is not None:
            st['link'] = None
            gc.collect()
    except Exception: pass
    try:
        if st.get('enc'):
            st['enc'].Stop(VENC_CHN_ID_0)
            st['enc'].Destroy(VENC_CHN_ID_0)
    except Exception: pass
    try:
        MediaManager.deinit()
    except Exception: pass
    globals()['_CW_STATE'] = None
    gc.collect()
    return 'stopped'

def _cw_start(ssid, pwd, port=__PORT__, w=__W__, h=__H__, skip=__SKIP__):
    cur = globals().get('_CW_STATE')
    prev_ssid = cur.get('ssid') if cur is not None else None
    if (cur is not None and cur.get('alive') and not cur.get('stop')
            and cur.get('ip') and cur.get('ip') != '0.0.0.0' and cur.get('port') == port
            and cur.get('w') == w and cur.get('h') == h and cur.get('skip') == skip
            and cur.get('ssid') == ssid and cur.get('ver') == 9):
        return (cur['ip'], cur['port'])
    _cw_stop()
    try:
        import vision_service
        vision_service.get_service().stop()
    except Exception:
        pass
    sta = network.WLAN(network.STA_IF)
    sta.active(True)
    need_switch = (prev_ssid is not None and prev_ssid != ssid)
    if not need_switch and sta.isconnected():
        try:
            ce = sta.config('essid')
            if isinstance(ce, bytes):
                ce = ce.decode('utf-8')
            if ce and ce != ssid:
                need_switch = True
        except Exception:
            pass
    if need_switch:
        try:
            sta.disconnect()
            time.sleep_ms(300)
        except Exception:
            pass
    ip = '0.0.0.0'
    if not need_switch and sta.isconnected():
        ip = sta.ifconfig()[0]
    if not ip or ip == '0.0.0.0':
        time.sleep_ms(200)
    for retry in range(3):
        if sta.isconnected():
            ip = sta.ifconfig()[0]
            if ip and ip != '0.0.0.0':
                break
        if retry == 2:
            try:
                sta.active(False)
                time.sleep_ms(500)
                sta.active(True)
                time.sleep_ms(400)
            except Exception:
                pass
        else:
            try:
                sta.disconnect()
                time.sleep_ms(300)
            except Exception:
                pass
        try:
            sta.connect(ssid, pwd)
        except Exception:
            pass
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < 7500:
            if sta.isconnected():
                ip = sta.ifconfig()[0]
                if ip and ip != '0.0.0.0':
                    break
            time.sleep_ms(200)
        if sta.isconnected() and ip and ip != '0.0.0.0':
            break
    if not sta.isconnected() or not ip or ip == '0.0.0.0':
        raise RuntimeError('Wi-Fi connect failed: ' + repr(sta.ifconfig()))

    s = Sensor()
    s.reset()
    s.set_framesize(width=w, height=h, chn=CAM_CHN_ID_0)
    s.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)
    enc = Encoder()
    enc.SetOutBufs(VENC_CHN_ID_0, 8, w, h)
    bi = s.bind_info(chn=CAM_CHN_ID_0)
    src = bi['src'] if isinstance(bi, dict) else bi
    dst = (VIDEO_ENCODE_MOD_ID, VENC_DEV_ID, VENC_CHN_ID_0)
    try:
        link = MediaManager.link(src, dst)
    except Exception:
        from mpp import sys as msys
        from mpp.sys_struct import k_mpp_chn
        sc = k_mpp_chn(); sc.mod_id, sc.dev_id, sc.chn_id = src
        dc = k_mpp_chn(); dc.mod_id, dc.dev_id, dc.chn_id = dst
        msys.kd_mpi_sys_unbind(sc, dc)
        link = MediaManager.link(src, dst)
    MediaManager.init()
    chn_attr = ChnAttrStr(enc.PAYLOAD_TYPE_JPEG, enc.H264_PROFILE_MAIN, w, h)
    enc.Create(VENC_CHN_ID_0, chn_attr)
    enc.Start(VENC_CHN_ID_0)
    s.run()
    sd0 = StreamData()
    for _ in range(3):
        enc.GetStream(VENC_CHN_ID_0, sd0)
        enc.ReleaseStream(VENC_CHN_ID_0, sd0)

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('0.0.0.0', port))
    srv.listen(1)
    srv.setblocking(False)

    st = {
        'stop': False, 'alive': True, 'ip': ip, 'port': port, 'w': w, 'h': h, 'skip': skip, 'ssid': ssid, 'ver': 9,
        'sensor': s, 'enc': enc, 'link': link, 'srv': srv, 'conn': None, 'sent': 0, 'drops': 0,
    }
    globals()['_CW_STATE'] = st

    def _worker():
        # Proven non-blocking TCP + zero-alloc buffer + GIL yield for tele_stream
        sd = StreamData()
        pkt = bytearray(131072)
        mv = memoryview(pkt)
        pkt[0:4] = b'JPEG'
        ba_at = getattr(uctypes, 'bytearray_at', uctypes.bytes_at)
        idx = 0
        try:
            while not st['stop']:
                try:
                    conn, _addr = srv.accept()
                except OSError:
                    if st['stop']:
                        break
                    try:
                        enc.GetStream(VENC_CHN_ID_0, sd)
                        enc.ReleaseStream(VENC_CHN_ID_0, sd)
                    except Exception:
                        pass
                    time.sleep_ms(15)
                    continue
                st['conn'] = conn
                conn.setblocking(False)
                try:
                    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                except Exception:
                    pass
                w_poll = None
                try:
                    try:
                        import uselect as _sel
                    except ImportError:
                        import select as _sel
                    if hasattr(_sel, 'poll') and hasattr(_sel, 'POLLOUT'):
                        w_poll = _sel.poll()
                        w_poll.register(conn, _sel.POLLOUT)
                except Exception:
                    w_poll = None
                try:
                    while not st['stop']:
                        enc.GetStream(VENC_CHN_ID_0, sd)
                        idx += 1
                        if skip > 1 and (idx % skip) != 0:
                            enc.ReleaseStream(VENC_CHN_ID_0, sd)
                            time.sleep_ms(3)
                            continue
                        total = 0
                        for p in range(sd.pack_cnt):
                            total += sd.data_size[p]
                        if total <= 0 or total + 12 > len(pkt):
                            enc.ReleaseStream(VENC_CHN_ID_0, sd)
                            st['drops'] += 1
                            time.sleep_ms(3)
                            continue
                        if w_poll is not None:
                            try:
                                if not w_poll.poll(0):
                                    enc.ReleaseStream(VENC_CHN_ID_0, sd)
                                    st['drops'] += 1
                                    time.sleep_ms(4)
                                    continue
                            except Exception:
                                w_poll = None
                        pos = 12
                        for p in range(sd.pack_cnt):
                            sz = sd.data_size[p]
                            mv[pos:pos + sz] = ba_at(sd.data[p], sz)
                            pos += sz
                        enc.ReleaseStream(VENC_CHN_ID_0, sd)
                        ts = time.ticks_ms() & 0xFFFFFFFF
                        pkt[4:8] = total.to_bytes(4, 'big')
                        pkt[8:12] = ts.to_bytes(4, 'big')
                        sent = 0
                        end_len = 12 + total
                        t_s0 = time.ticks_ms()
                        send_ok = True
                        skip_frame = False
                        while sent < end_len and not st['stop']:
                            if w_poll is not None:
                                try:
                                    if not w_poll.poll(0):
                                        el = time.ticks_diff(time.ticks_ms(), t_s0)
                                        if sent == 0 and el > 15:
                                            skip_frame = True
                                            break
                                        if el > 250:
                                            send_ok = False
                                            break
                                        time.sleep_ms(2)
                                        continue
                                except Exception:
                                    w_poll = None
                            chunk_end = sent + 4096
                            if chunk_end > end_len:
                                chunk_end = end_len
                            try:
                                n = conn.send(mv[sent:chunk_end])
                                if n is None or n <= 0:
                                    el = time.ticks_diff(time.ticks_ms(), t_s0)
                                    if sent == 0 and el > 15:
                                        skip_frame = True
                                        break
                                    if el > 250:
                                        send_ok = False
                                        break
                                    time.sleep_ms(2)
                                else:
                                    sent += n
                                    if sent < end_len:
                                        time.sleep_ms(1)
                            except OSError as oe:
                                code = oe.args[0] if oe.args else -1
                                if code in (11, 115, 35):
                                    el = time.ticks_diff(time.ticks_ms(), t_s0)
                                    if sent == 0 and el > 15:
                                        skip_frame = True
                                        break
                                    if el > 250:
                                        send_ok = False
                                        break
                                    time.sleep_ms(2)
                                else:
                                    send_ok = False
                                    break
                        if skip_frame:
                            st['drops'] += 1
                            time.sleep_ms(4)
                            continue
                        if not send_ok:
                            st['drops'] += 1
                            break
                        st['sent'] += 1
                        time.sleep_ms(4)
                except Exception:
                    pass
                finally:
                    try:
                        conn.close()
                    except Exception:
                        pass
                    st['conn'] = None
        finally:
            st['alive'] = False

    _thread.start_new_thread(_worker, ())
    return (ip, port)

print('__CW_OK__=' + repr(_cw_start(__SSID__, __PWD__)))
"""


def start_cam_wrist_wifi_server(
    repl_port: str,
    ssid: str,
    password: str,
    *,
    tcp_port: int = DEFAULT_WRIST_TCP_PORT,
    width: int = DEFAULT_WRIST_IMG_WIDTH,
    height: int = DEFAULT_WRIST_IMG_HEIGHT,
    skip: int = DEFAULT_WRIST_SKIP,
    log: Callable[[str], None] = print,
) -> tuple[str, int]:
    """通过 COM11 在 cam_wrist 后台线程拉起 Wi-Fi 硬件 JPEG 服务，完成后立即释放 COM11。"""
    ser = serial.Serial(port=None, baudrate=115200, timeout=0.2, write_timeout=5.0)
    ser.dtr, ser.rts, ser.port = False, False, repl_port
    last_open_err: Optional[Exception] = None
    for open_try in range(3):
        try:
            ser.open()
            last_open_err = None
            break
        except Exception as exc:
            last_open_err = exc
            time.sleep(0.5)
    if last_open_err is not None:
        raise last_open_err
    try:
        # 中文 SSID/密码统一转成纯 ASCII 的 UTF-8 bytes 解码表达式，避免 115200 Raw REPL 分块切裂多字节 UTF-8
        ssid_expr = f"{ssid.encode('utf-8')!r}.decode('utf-8')"
        pwd_expr = f"{password.encode('utf-8')!r}.decode('utf-8')"
        script = (
            CAM_WRIST_START_SCRIPT
            .replace("__PORT__", str(tcp_port))
            .replace("__W__", str(width))
            .replace("__H__", str(height))
            .replace("__SKIP__", str(skip))
            .replace("__SSID__", ssid_expr)
            .replace("__PWD__", pwd_expr)
        )
        # 剥离注释与空行缩减 UART 载荷，避免 115200 baud Raw REPL 丢字节
        compact_lines = [
            ln for ln in script.splitlines()
            if ln.strip() and not ln.lstrip().startswith("#")
        ]
        payload = ("\n".join(compact_lines) + "\n").encode("ascii")

        text = ""
        probe_cmd = (
            f"_s=globals().get('_CW_STATE');"
            f"print('__CW_OK__='+repr((_s['ip'],_s['port'])) "
            f"if (_s and _s.get('alive') and not _s.get('stop') and _s.get('ver')==9 "
            f"and _s.get('ssid')=={ssid_expr} "
            f"and _s.get('port')=={int(tcp_port)} and _s.get('w')=={int(width)} "
            f"and _s.get('h')=={int(height)} and _s.get('skip')=={int(skip)} "
            f"and _s.get('ip') and _s.get('ip')!='0.0.0.0') else '__CW_COLD__')\r\n"
        ).encode("ascii")
        for attempt in range(2):
            ser.write(b"\x03\x03\x02\r\n")
            ser.flush()
            _, ok = _read_until(ser, b">>> ", timeout=2.5)
            if not ok:
                raise RuntimeError(f"无法进入 cam_wrist REPL ({repl_port})")
            time.sleep(0.08)
            while ser.in_waiting:
                ser.read(ser.in_waiting)
                time.sleep(0.02)
            if attempt == 0:
                # 极速热复用探测（~0.25s）：限流写入防 115200 串口丢字节，若板端 ver=9 服务与 SSID 匹配则直接复用
                _write_paced(ser, probe_cmd, chunk=48, delay_s=0.005)
                p_resp, _ = _read_until(ser, b">>> ", timeout=1.5)
                p_text = p_resp.decode("utf-8", "replace")
                mp = re.search(r"__CW_OK__=\('([^']+)',\s*(\d+)\)", p_text)
                if mp:
                    ip, port = mp.group(1), int(mp.group(2))
                    fps_est = max(1, 30 // max(1, int(skip)))
                    log(f"[cam_wrist] 热复用 Wi-Fi 硬件 JPEG 服务：{ip}:{port} ({width}×{height} ~{fps_est}FPS 非阻塞 TCP 零分配模式，已释放 {repl_port})")
                    return ip, port
                # 冷启动或版本切换：先停掉旧推流让 UART RX 100% 安静后再传脚本
                ser.write(b"globals().get('_cw_stop', lambda: None)()\r\n")
                ser.flush()
                _read_until(ser, b">>> ", timeout=3.0)
            if ser.in_waiting:
                ser.read(ser.in_waiting)
            ser.write(b"\x01")
            ser.flush()
            _, ok_raw = _read_until(ser, b"raw REPL; CTRL-B to exit\r\n>", timeout=2.5)
            if not ok_raw:
                raise RuntimeError(f"无法进入 cam_wrist Raw REPL ({repl_port})")

            # 48B / 5ms 限流写入（~6 KB/s < 115200 baud ~11.5 KB/s），兼顾极速冷启与零丢字节
            _write_paced(ser, payload, chunk=48, delay_s=0.005)
            ser.write(b"\x04")
            ser.flush()
            resp, ok_exec = _read_until(ser, b"\x04>", timeout=34.0)
            text = resp.decode("utf-8", "replace")
            ser.write(b"\x02\r\n")
            ser.flush()
            _read_until(ser, b">>> ", timeout=1.5)
            if not ok_exec:
                raise RuntimeError(f"cam_wrist Wi-Fi 服务启动超时：{text[-300:]}")
            m = re.search(r"__CW_OK__=\('([^']+)',\s*(\d+)\)", text)
            if m:
                ip, port = m.group(1), int(m.group(2))
                fps_est = max(1, 30 // max(1, int(skip)))
                log(f"[cam_wrist] Wi-Fi 硬件 JPEG 服务已就绪：{ip}:{port} ({width}×{height} ~{fps_est}FPS 非阻塞 TCP 零分配模式，已释放 {repl_port} 给遥操作)")
                return ip, port
            if "SyntaxError" in text and attempt == 0:
                log("[cam_wrist] 串口上传出现偶发丢字节，正在自动重试一次...")
                continue
            break
        raise RuntimeError(f"cam_wrist Wi-Fi 服务启动失败：{text[-400:]}")
    finally:
        ser.close()


def stop_cam_wrist_wifi_server(repl_port: str, log: Callable[[str], None] = print) -> None:
    """释放 cam_wrist 后台 Wi-Fi 硬件 JPEG 服务（需在 tele_stream 结束、COM11 空闲后调用）。"""
    try:
        ser = serial.Serial(port=None, baudrate=115200, timeout=0.2, write_timeout=3.0)
        ser.dtr, ser.rts, ser.port = False, False, repl_port
        ser.open()
        try:
            ser.write(b"\x03\x02\r\n")
            ser.flush()
            _, ok = _read_until(ser, b">>> ", timeout=3.0)
            if ok:
                ser.write(b"globals().get('_cw_stop', lambda: None)()\r\n")
                ser.flush()
                _read_until(ser, b">>> ", timeout=3.0)
                log(f"[cam_wrist] 已停止板端 Wi-Fi 推流并释放编码器")
        finally:
            ser.close()
    except Exception as exc:
        log(f"[cam_wrist] 停止板端推流提示：{exc}")


class CamWristWifiClient:
    """后台线程通过 Wi-Fi TCP 从 cam_wrist 接收 640×480 硬件 JPEG 帧（自动断线重连）。"""

    def __init__(self, host: str, port: int = DEFAULT_WRIST_TCP_PORT, *,
                 log: Callable[[str], None] = print, session_token: Optional[str] = None,
                 clock: Optional[pairing.Clock] = None):
        self.host = host
        self.port = int(port)
        self._session_token = session_token
        self.clock = clock
        self.invalid_packets = self.coalesced = self.expired = 0
        self._sock = None
        self.log = log

        self._lock = threading.Lock()
        self._frame: Optional[CameraFrame] = None
        self._fps = 0.0
        self._error: Optional[str] = None
        self._reconnects = 0
        self._ready = threading.Event()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    @property
    def fps(self) -> float:
        return self._fps

    @property
    def error(self) -> Optional[str]:
        return self._error

    @property
    def reconnects(self) -> int:
        return self._reconnects

    def latest(self) -> Optional[CameraFrame]:
        with self._lock:
            return self._frame

    def start(self, wait_ready_s: float = 8.0) -> None:
        self._stop.clear()
        self._ready.clear()
        self._error = None
        self._thread = threading.Thread(target=self._run, daemon=True, name="cam_wrist_wifi")
        self._thread.start()
        if not self._ready.wait(timeout=wait_ready_s):
            self.stop()
            raise RuntimeError(f"cam_wrist Wi-Fi ({self.host}:{self.port}) 未收到首帧：{self._error or '超时'}")

    def stop(self) -> None:
        self._stop.set()
        sock = self._sock
        if sock:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        if self._thread is not None:
            self._thread.join(timeout=2.5)
            if not self._thread.is_alive():
                self._thread = None

    def _run(self) -> None:
        seq = 0
        was_connected = False
        while not self._stop.is_set():
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self._sock = sock
            sock.settimeout(2.0)
            try:
                sock.connect((self.host, self.port))
                sock.settimeout(.55 if self.clock else 2.)
                if self._session_token is not None:
                    sock.sendall(self._session_token.encode("ascii"))
                try:
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                except Exception:
                    pass
                fps_t = time.monotonic()
                fps_cnt = 0
                reconnecting = was_connected
                while not self._stop.is_set():
                    hdr = _recv_exact(sock, 12)
                    if hdr is None:
                        break
                    if hdr[:4] != b"JPEG":
                        break
                    length, b_ms = struct.unpack(">II", hdr[4:12])
                    if length <= 0 or length > 500_000:
                        break
                    jpg = _recv_exact(sock, length)
                    if jpg is None:
                        break
                    stamp = time.perf_counter_ns()
                    jpg, extra = pairing.latest_jpeg(jpg)
                    self.coalesced += extra
                    if jpg is None:
                        self.invalid_packets += 1
                        continue
                    sent = self.clock.sent_ns(b_ms, stamp) if self.clock else None
                    if self.clock and (sent is None or stamp-sent > pairing.MAX_CAMERA_AGE_MS*1e6):
                        self.expired += 1
                        continue
                    if reconnecting:
                        self._reconnects += 1
                        reconnecting = False
                        self.log(f"[cam_wrist] 收到新帧，已重连 {self._reconnects} 次")
                    self._error = None
                    seq += 1
                    fps_cnt += 1
                    now_m = time.monotonic()
                    if now_m - fps_t >= 0.5:
                        self._fps = fps_cnt / (now_m - fps_t)
                        fps_t = now_m
                        fps_cnt = 0
                    with self._lock:
                        self._frame = CameraFrame("cam_wrist", jpg, time.time(), now_m, seq, b_ms, stamp, sent)
                    was_connected = True
                    if not self._ready.is_set():
                        self._ready.set()
                        self.log(f"[cam_wrist] Wi-Fi 收流就绪 ({self.host}:{self.port}, 首帧 {len(jpg)}B)")
            except Exception as exc:
                self._fps = 0.0
                self._error = repr(exc)
            finally:
                self._sock = None
                self._fps = 0.
                if self.clock:
                    with self._lock:
                        self._frame = None
                try:
                    sock.close()
                except Exception:
                    pass
            self._stop.wait(0.08 if was_connected else 0.25)


_UDP_MAGIC = b"JUDP"
_UDP_HDR_FMT = ">4sIIII"
_UDP_HDR_SIZE = 20
_UDP_CHUNK_BYTES = 1400
_UDP_MAX_FRAME_BYTES = 131060
_UDP_MAX_INFLIGHT = 4
_UDP_FRAME_TTL_S = 0.2
_UDP_HEARTBEAT_INTERVAL_S = 0.5


def _udp_seq_diff(a: int, b: int) -> int:
    diff = (a - b) & 0xFFFFFFFF
    return diff - 0x100000000 if diff >= 0x80000000 else diff


def _udp_seq_gap(prev_id: int, curr_id: int) -> int:
    diff = (curr_id - prev_id) & 0xFFFFFFFF
    if diff == 0 or diff >= 0x80000000:
        return 0
    if curr_id < prev_id:
        diff -= 1  # 跨 0xFFFFFFFF 回绕时跳过 0
    return max(0, diff - 1)


class CamWristUdpClient(CamWristWifiClient):
    """后台线程通过 Wi-Fi UDP 从 cam_wrist 接收分片硬件 JPEG 帧（仅限 owner 认证会话）。"""

    _RCVBUF_BYTES = 512 * 1024

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.udp_incomplete = 0
        self.udp_missing = 0
        self.udp_reordered = 0
        self.udp_rcvbuf = 0
        self.udp_datagrams = 0
        self.udp_bytes = 0
        self.udp_partial_bytes = 0
        self.udp_one_short = 0

    def _heartbeat_loop(self, sock: socket.socket, token: bytes, stop_evt: threading.Event) -> None:
        while not stop_evt.is_set() and not self._stop.is_set():
            try:
                sock.send(token)
            except OSError:
                break
            if stop_evt.wait(_UDP_HEARTBEAT_INTERVAL_S):
                break

    def _record_incomplete(self, entry: dict) -> None:
        self.udp_incomplete += 1
        self.udp_partial_bytes += entry["received"]
        total_chunks = (entry["total"] + _UDP_CHUNK_BYTES - 1) // _UDP_CHUNK_BYTES
        if total_chunks - len(entry["offsets"]) == 1:
            self.udp_one_short += 1

    def _prune_inflight(self, inflight: dict[int, dict], now_m: float) -> None:
        expired_ids = [k for k, v in inflight.items() if now_m - v["created"] > _UDP_FRAME_TTL_S]
        for fid in expired_ids:
            self._record_incomplete(inflight.pop(fid))

    def _clear_if_stale(self, now_m: float, last_frame_m: float, stale_s: float) -> None:
        if now_m - last_frame_m > stale_s:
            self._fps = 0.0
            with self._lock:
                self._frame = None

    def _reassemble(
        self,
        pkt: bytes,
        now_m: float,
        inflight: dict[int, dict],
        last_completed_id: Optional[int],
    ) -> tuple[Optional[tuple[int, int, bytes]], Optional[int]]:
        self.udp_datagrams += 1
        self.udp_bytes += len(pkt)
        self._prune_inflight(inflight, now_m)
        if len(pkt) <= _UDP_HDR_SIZE:
            self.invalid_packets += 1
            return None, last_completed_id
        magic, frame_id, b_ms, total_len, offset = struct.unpack(_UDP_HDR_FMT, pkt[:_UDP_HDR_SIZE])
        if magic != _UDP_MAGIC or frame_id == 0 or total_len <= 0 or total_len > _UDP_MAX_FRAME_BYTES:
            self.invalid_packets += 1
            return None, last_completed_id
        if offset >= total_len or (offset % _UDP_CHUNK_BYTES) != 0:
            self.invalid_packets += 1
            return None, last_completed_id
        payload = pkt[_UDP_HDR_SIZE:]
        plen = len(payload)
        expected_plen = min(_UDP_CHUNK_BYTES, total_len - offset)
        if plen != expected_plen:
            self.invalid_packets += 1
            return None, last_completed_id
        if last_completed_id is not None and _udp_seq_diff(frame_id, last_completed_id) <= 0:
            return None, last_completed_id
        entry = inflight.get(frame_id)
        if entry is None:
            if len(inflight) >= _UDP_MAX_INFLIGHT:
                oldest = min(inflight, key=lambda k: inflight[k]["created"])
                self._record_incomplete(inflight.pop(oldest))
            entry = {
                "buf": bytearray(total_len),
                "total": total_len,
                "b_ms": b_ms,
                "received": 0,
                "offsets": set(),
                "max_offset": -1,
                "created": now_m,
            }
            inflight[frame_id] = entry
        else:
            if entry["total"] != total_len or entry["b_ms"] != b_ms:
                self.invalid_packets += 1
                return None, last_completed_id
            if offset in entry["offsets"]:
                return None, last_completed_id
        if offset < entry["max_offset"]:
            self.udp_reordered += 1
        else:
            entry["max_offset"] = offset
        entry["buf"][offset:offset + plen] = payload
        entry["offsets"].add(offset)
        entry["received"] += plen
        if entry["received"] == entry["total"]:
            del inflight[frame_id]
            for old_id in [k for k in inflight if _udp_seq_diff(k, frame_id) <= 0]:
                self._record_incomplete(inflight.pop(old_id))
            if last_completed_id is not None:
                self.udp_missing += _udp_seq_gap(last_completed_id, frame_id)
            return (frame_id, b_ms, bytes(entry["buf"])), frame_id
        return None, last_completed_id

    def _run(self) -> None:
        if not self._session_token:
            self._error = "ValueError('UDP 模式需要 session_token')"
            return
        token = self._session_token.encode("ascii")
        seq = 0
        inflight: dict[int, dict] = {}
        last_completed_id: Optional[int] = None
        stale_s = 0.55 if self.clock else 2.0
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock = sock
        hb_stop = threading.Event()
        hb_thread: Optional[threading.Thread] = None
        try:
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, self._RCVBUF_BYTES)
            except Exception:
                pass
            try:
                rcvbuf = sock.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)
                if isinstance(rcvbuf, int) and not isinstance(rcvbuf, bool):
                    self.udp_rcvbuf = rcvbuf
            except Exception:
                pass
            sock.connect((self.host, self.port))
            sock.settimeout(0.15)
            hb_thread = threading.Thread(
                target=self._heartbeat_loop,
                args=(sock, token, hb_stop),
                daemon=True,
                name="cam_wrist_udp_hb",
            )
            hb_thread.start()
            fps_t = time.monotonic()
            last_frame_m = fps_t
            fps_cnt = 0
            while not self._stop.is_set():
                try:
                    pkt = sock.recv(2048)
                except socket.timeout:
                    now_m = time.monotonic()
                    self._prune_inflight(inflight, now_m)
                    self._clear_if_stale(now_m, last_frame_m, stale_s)
                    continue
                except OSError as exc:
                    if not self._stop.is_set():
                        self._error = repr(exc)
                    break
                now_m = time.monotonic()
                completed, last_completed_id = self._reassemble(pkt, now_m, inflight, last_completed_id)
                if completed is None:
                    self._clear_if_stale(now_m, last_frame_m, stale_s)
                    continue
                _, b_ms, jpg = completed
                stamp = time.perf_counter_ns()
                jpg, extra = pairing.latest_jpeg(jpg)
                self.coalesced += extra
                if jpg is None:
                    self.invalid_packets += 1
                    self._clear_if_stale(now_m, last_frame_m, stale_s)
                    continue
                sent = self.clock.sent_ns(b_ms, stamp) if self.clock else None
                if self.clock and (sent is None or stamp - sent > pairing.MAX_CAMERA_AGE_MS * 1e6):
                    self.expired += 1
                    self._clear_if_stale(now_m, last_frame_m, stale_s)
                    continue
                self._error = None
                seq += 1
                fps_cnt += 1
                last_frame_m = now_m
                if now_m - fps_t >= 0.5:
                    self._fps = fps_cnt / (now_m - fps_t)
                    fps_t = now_m
                    fps_cnt = 0
                with self._lock:
                    self._frame = CameraFrame("cam_wrist", jpg, time.time(), now_m, seq, b_ms, stamp, sent)
                if not self._ready.is_set():
                    self._ready.set()
                    self.log(f"[cam_wrist] Wi-Fi UDP 收流就绪 ({self.host}:{self.port}, 首帧 {len(jpg)}B)")
        except Exception as exc:
            self._fps = 0.0
            self._error = repr(exc)
        finally:
            hb_stop.set()
            self._sock = None
            self._fps = 0.0
            if self.clock:
                with self._lock:
                    self._frame = None
            try:
                sock.close()
            except Exception:
                pass
            if hb_thread is not None:
                hb_thread.join(timeout=1.0)


# ==============================================================================
# 3. 双相机统一管理器
# ==============================================================================

class DualCameraHub:
    """俯视 USB 与腕部 Wi-Fi 默认全帧。运行中不借用遥操作串口。"""

    def __init__(self, *, top_data_port: Optional[str] = None, top_ctrl_port: Optional[str] = None,
                 wrist_repl_port: Optional[str] = None, wrist_ip: Optional[str] = None,
                 wrist_tcp_port: int = DEFAULT_WRIST_TCP_PORT,
                 wifi_ssid: Optional[str] = None, wifi_password: Optional[str] = None,
                 enable_top: bool = True, enable_wrist: bool = True,
                 skip: int = 1, wrist_skip: int = DUAL_WRIST_SKIP,
                 wrist_udp: bool = False, wrist_quality: Optional[int] = None,
                 log: Callable[[str], None] = print):
        if wrist_udp and wrist_ip:
            raise ValueError("wrist_udp 模式不支持外部传入 wrist_ip，仅允许串口校时与 owner 认证启动")
        if wrist_quality is not None:
            if type(wrist_quality) is not int or wrist_quality not in (25, 30, 35, 40, 45):
                raise ValueError("wrist_quality 应为 25、30、35、40 或 45")
            if not wrist_udp:
                raise ValueError("wrist_quality 仅支持 wrist_udp=True 模式")
        need_scan = (
            (enable_top and (not top_data_port or not top_ctrl_port))
            or (enable_wrist and not wrist_ip and not wrist_repl_port)
        )
        ports = detect_hardware_ports() if need_scan else None
        wifi = load_wifi_config()

        self.top_data_port = top_data_port or (ports.cam_top_otg if ports else None)
        self.top_ctrl_port = top_ctrl_port or (ports.cam_top_ctrl if ports else None)
        self.wrist_repl_port = wrist_repl_port or (ports.cam_wrist_repl if ports else None)
        self.wrist_ip = wrist_ip
        self.wrist_tcp_port = int(wifi.get("wrist_tcp_port", wrist_tcp_port))
        self.wifi_ssid = wifi_ssid or wifi.get("ssid")
        self.wifi_password = wifi_password or wifi.get("password")
        self.enable_top = enable_top
        self.enable_wrist = enable_wrist
        self.skip = skip
        self.wrist_skip = wrist_skip
        self.wrist_udp = bool(wrist_udp)
        self.wrist_quality = wrist_quality
        self.log = log

        self.top_client: Optional[CamTopClient] = None
        self.wrist_client: Optional[CamWristWifiClient] = None
        self._started_wrist_board = False
        self._owner = None
        self._paired = bool(enable_top and enable_wrist)
        self._clocked = self._paired and not wrist_ip

    def _wrist_serial(self):
        if self.wrist_repl_port != detect_hardware_ports().cam_wrist_repl:
            raise RuntimeError("腕部板身份不匹配")
        port = serial.Serial(port=None, baudrate=115200, timeout=.08, write_timeout=1.5)
        port.dtr = port.rts = False
        port.port = self.wrist_repl_port
        port.open()
        try:
            time.sleep(.18)
            if port.in_waiting:
                raise RuntimeError("腕部串口有活动，未中断其他任务")
            return port
        except BaseException:
            port.close()
            raise

    def _start_wrist(self, info: dict) -> None:
        clock = None
        if self.wrist_udp and self.wrist_ip:
            raise ValueError("wrist_udp 模式不支持外部传入 wrist_ip，仅允许串口校时与 owner 认证启动")
        if not self.wrist_ip:
            if not self.wrist_repl_port:
                raise RuntimeError("未检测到 cam_wrist REPL 串口（CH342 SER=5C38089142）")
            if not self.wifi_ssid or not self.wifi_password:
                raise RuntimeError("缺少 Wi-Fi 配置：请先运行 config 初始化 local_wifi.json 或传入 --wifi-ssid/--wifi-pass")
            from workbench import wrist_stream
            owner = uuid.uuid4().hex
            with self._wrist_serial() as ser:
                clock = pairing.sync_idle(ser)
                if self.wrist_udp:
                    ip, port = wrist_stream.start(ser, owner, skip=self.wrist_skip, config={
                        "ssid": self.wifi_ssid, "password": self.wifi_password,
                        "wrist_tcp_port": self.wrist_tcp_port,
                    }, udp=True, quality=self.wrist_quality)
                else:
                    ip, port = wrist_stream.start(ser, owner, skip=self.wrist_skip, config={
                        "ssid": self.wifi_ssid, "password": self.wifi_password,
                        "wrist_tcp_port": self.wrist_tcp_port,
                    })
            self._owner = owner
            self.wrist_ip = ip
            self.wrist_tcp_port = port
            self._started_wrist_board = True
        client_cls = CamWristUdpClient if self.wrist_udp else CamWristWifiClient
        self.wrist_client = client_cls(self.wrist_ip, self.wrist_tcp_port, log=self.log,
                                       session_token=self._owner, clock=clock)
        self.wrist_client.start()
        info["cam_wrist"] = f"{self.wrist_ip}:{self.wrist_tcp_port}"

    def _start_top(self, info: dict) -> None:
        if not self.top_data_port:
            raise RuntimeError("未检测到 cam_top USB OTG 串口（VID:1209 PID:ABD1）")
        self.top_client = CamTopClient(
            self.top_data_port, self.top_ctrl_port, skip=self.skip, log=self.log,
            legacy_jpeg=True, sync_clock=True, preview_only=True,
        )
        self.top_client.start()
        info["cam_top"] = self.top_data_port

    def start(self) -> dict:
        info: dict = {}
        if self.enable_wrist and self.enable_top:
            # 双相机走完全独立的硬件通道（COM11/Wi-Fi vs COM15/USB OTG），并行启动耗时取最大值而非之和
            errors: list[Exception] = []
            lock = threading.Lock()

            def _run_task(fn):
                try:
                    local: dict = {}
                    fn(local)
                    with lock:
                        info.update(local)
                except Exception as exc:
                    with lock:
                        errors.append(exc)

            t_w = threading.Thread(target=_run_task, args=(self._start_wrist,), daemon=True, name="init_wrist")
            t_t = threading.Thread(target=_run_task, args=(self._start_top,), daemon=True, name="init_top")
            t_w.start()
            t_t.start()
            t_w.join()
            t_t.join()
            if errors:
                self.stop(stop_wrist_board=False)
                raise errors[0]
            return info
        try:
            if self.enable_wrist:
                self._start_wrist(info)
            if self.enable_top:
                self._start_top(info)
        except BaseException:
            self.stop()
            raise
        return info

    def snapshot_pair(self) -> tuple[Optional[CameraFrame], Optional[CameraFrame]]:
        top, wrist = self.top_client, self.wrist_client
        if self._paired:
            if top is None or wrist is None:
                return None, None
            return pairing.pair_latest(top.history(), wrist.latest(), clocked=self._clocked)
        return top.latest() if top else None, wrist.latest() if wrist else None

    def fresh_pair(self, previous=None, timeout_ms=20):
        """采集端只取新帧。previous 为上次成功的两路序号，超时不重复填图。"""
        deadline = time.perf_counter() + max(0., min(50., float(timeout_ms))) / 1000
        while True:
            top, wrist = self.snapshot_pair()
            if not self._paired:
                return top, wrist
            if top and wrist and (previous is None or (top.seq > previous[0] and wrist.seq > previous[1])):
                return top, wrist
            left = deadline-time.perf_counter()
            if left <= 0:
                return None, None
            time.sleep(min(.001, left))

    def status(self) -> dict:
        now_m = time.monotonic()
        top, wrist = self.snapshot_pair()
        return {
            "pair": {"basis": "board_send" if self._clocked else "host_receive",
                     "skew_ms": pairing.pair_skew_ms(top, wrist),
                     "wrist_expired": self.wrist_client.expired if self.wrist_client else 0,
                     "wrist_coalesced": self.wrist_client.coalesced if self.wrist_client else 0},
            "cam_top": {
                "enabled": self.enable_top,
                "fps": round(self.top_client.fps, 1) if self.top_client else 0.0,
                "seq": top.seq if top else 0,
                "age_ms": round(pairing.age_ms(top), 1) if top else -1.0,
                "bytes": len(top.jpeg) if top else 0,
                "reconnects": self.top_client.reconnects if self.top_client else 0,
                "error": self.top_client.error if self.top_client else None,
            },
            "cam_wrist": {
                "enabled": self.enable_wrist,
                "fps": round(self.wrist_client.fps, 1) if self.wrist_client else 0.0,
                "seq": wrist.seq if wrist else 0,
                "age_ms": round(pairing.age_ms(wrist), 1) if wrist else -1.0,
                "bytes": len(wrist.jpeg) if wrist else 0,
                "ip": self.wrist_ip,
                "reconnects": self.wrist_client.reconnects if self.wrist_client else 0,
                "error": self.wrist_client.error if self.wrist_client else None,
            },
        }

    def stop(self, *, stop_wrist_board: bool = False) -> None:
        if self.top_client is not None:
            self.top_client.stop()
            self.top_client = None
        if self.wrist_client is not None:
            self.wrist_client.stop()
            self.wrist_client = None
        if self._owner and self._started_wrist_board:
            # 只释放本会话。串口已交给别的任务时，不发中断，板端会在断流后自动清理。
            from workbench import wrist_stream
            try:
                with self._wrist_serial() as ser:
                    wrist_stream.stop(ser, self._owner)
            except (OSError, RuntimeError) as exc:
                self.log(f"[cam_wrist] 未确认释放，等待本会话自动退出：{exc}")
            finally:
                self._started_wrist_board = False
                self._owner = self.wrist_ip = None
