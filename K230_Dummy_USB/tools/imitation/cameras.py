"""双相机同步拉流模块：cam_top（USB OTG 硬件 JPEG）+ cam_wrist（Wi-Fi TCP 硬件 JPEG）。

设计要点：
1. cam_top：通过 COM15（USB OTG CDC 高速口）传输 K230 硬件 JPEG（media.vencoder 640×480），
   隔帧输出稳定 15 FPS，若 COM15 未响应自动通过 COM10 重启 /sdcard/micropython。
2. cam_wrist：在 tele_stream 接管 COM11 之前，先在 cam_wrist 后台线程启动硬件 JPEG + Wi-Fi TCP 服务
   （实测 640×480 @ 15 FPS 仅 2.5 Mbps、主线程最大抖动 26 ms、0 丢帧）；启动后释放 COM11 给 tele_stream，
   图像流与遥操作串口控制流彻底解耦。
"""

from __future__ import annotations

import base64
import json
import re
import socket
import struct
import threading
import time
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable, Optional

import serial

from tools.imitation.config import (
    DEFAULT_IMG_HEIGHT,
    DEFAULT_IMG_WIDTH,
    DEFAULT_WRIST_IMG_HEIGHT,
    DEFAULT_WRIST_IMG_WIDTH,
    DEFAULT_WRIST_SKIP,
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
        chn_attr = ChnAttrStr(enc.PAYLOAD_TYPE_JPEG, enc.H264_PROFILE_MAIN, W, H)
        enc.Create(VENC_CHN_ID_0, chn_attr)
        enc.Start(VENC_CHN_ID_0)
        s.run()
        sd = StreamData()
        for _ in range(3):
            enc.GetStream(VENC_CHN_ID_0, sd)
            enc.ReleaseStream(VENC_CHN_ID_0, sd)
        w = sys.stdout.buffer.write if hasattr(sys.stdout, 'buffer') else sys.stdout.write
        w(b'@@TOP_READY\n')
        idx = 0
        sent = 0
        while True:
            if _pl is not None and _pl.poll(0):
                ch = sys.stdin.read(1)
                if ch in ('Q', b'Q', '\x03', b'\x03'):
                    break
            enc.GetStream(VENC_CHN_ID_0, sd)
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
        w(b'@@TOP_READY\n')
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
    try:
        if s is not None:
            s.stop()
    except Exception:
        pass
    try:
        if link is not None:
            del link
            gc.collect()
    except Exception:
        pass
    try:
        if enc is not None:
            enc.Stop(VENC_CHN_ID_0)
            enc.Destroy(VENC_CHN_ID_0)
    except Exception:
        pass
    try:
        MediaManager.deinit()
    except Exception:
        pass
    gc.collect()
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


class CamTopClient:
    """后台线程从 cam_top (USB OTG COM15) 持续拉取 640×480 硬件 JPEG 帧。"""

    def __init__(self, data_port: str, ctrl_port: Optional[str] = None, *,
                 width: int = DEFAULT_IMG_WIDTH, height: int = DEFAULT_IMG_HEIGHT,
                 skip: int = 2, stale_timeout_s: float = 3.5,
                 log: Callable[[str], None] = print):
        self.data_port = data_port
        self.ctrl_port = ctrl_port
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

    def start(self, wait_ready_s: float = 16.0) -> None:
        self._stop.clear()
        self._ready.clear()
        self._error = None
        self._thread = threading.Thread(target=self._run, daemon=True, name="cam_top")
        self._thread.start()
        if not self._ready.wait(timeout=wait_ready_s):
            raise RuntimeError(f"cam_top ({self.data_port}) 启动超时：{self._error or '未收到首帧'}")

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _open_repl(self) -> serial.Serial:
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
            if self.ctrl_port:
                _reset_cam_top_via_ctrl(self.ctrl_port, self.log)
        raise RuntimeError(f"无法进入 cam_top REPL ({self.data_port})")

    def _run(self) -> None:
        seq = 0
        need_reset = False
        script_text = (
            CAM_TOP_BOARD_SCRIPT
            .replace("__W__", str(self.width))
            .replace("__H__", str(self.height))
            .replace("__SKIP__", str(self.skip))
        )
        script_bytes = ("\n".join(
            ln for ln in script_text.splitlines()
            if ln.strip() and not ln.lstrip().startswith("#")
        ) + "\n").encode("utf-8")
        while not self._stop.is_set():
            ser = None
            try:
                if need_reset and self.ctrl_port:
                    try:
                        _reset_cam_top_via_ctrl(self.ctrl_port, self.log)
                    except Exception as rst_exc:
                        self.log(f"[cam_top] 控制口重启失败：{rst_exc}")
                ser = self._open_repl()
                out2, ok2 = b"", False
                for up_try in range(2):
                    if ser.in_waiting:
                        ser.read(ser.in_waiting)
                    ser.write(b"\x01")
                    ser.flush()
                    out, ok = _read_until(ser, b"raw REPL; CTRL-B to exit\r\n>", timeout=2.5)
                    if not ok:
                        raise RuntimeError(f"cam_top Raw REPL 失败：{out[-120:]!r}")
                    if ser.in_waiting:
                        ser.read(ser.in_waiting)

                    # USB OTG 同样按 128B/2ms 分块写入（总耗时 <50ms），彻底杜绝 CanMV v1.2.2 Raw REPL RX 溢出错位
                    _write_paced(ser, script_bytes, chunk=128, delay_s=0.002)
                    ser.write(b"\x04")
                    ser.flush()

                    # 边等 @@TOP_READY 边监测 \x04> 异常退出，报错 0.1s 内立判而不再死等 9 秒
                    deadline = time.monotonic() + 8.0
                    buf_r = bytearray()
                    ok2 = False
                    while time.monotonic() < deadline and not self._stop.is_set():
                        n = ser.in_waiting
                        if n:
                            buf_r.extend(ser.read(n))
                            if b"@@TOP_READY" in buf_r:
                                ok2 = True
                                break
                            if b"\x04>" in buf_r:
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
                        continue
                    break
                if not ok2:
                    raise RuntimeError(f"cam_top 相机启动失败：{out2[-180:]!r}")

                buf = bytearray()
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
                        seq += 1
                        fps_cnt += 1
                        last_frame_m = now_m
                        if now_m - fps_t >= 0.5:
                            self._fps = fps_cnt / (now_m - fps_t)
                            fps_t = now_m
                            fps_cnt = 0
                        with self._lock:
                            self._frame = CameraFrame("cam_top", jpg, time.time(), now_m, seq, b_ms)
                        if not self._ready.is_set():
                            self._ready.set()
                            self.log(f"[cam_top] 就绪 ({self.data_port}, {self.width}×{self.height}, 首帧 {len(jpg)}B)")
                    elif now_m - last_frame_m >= self.stale_timeout_s:
                        raise TimeoutError(f"超过 {self.stale_timeout_s:.1f}s 未收到新帧")
            except Exception as exc:
                self._fps = 0.0
                self._error = repr(exc)
                if not self._stop.is_set():
                    self.log(f"[cam_top] 异常（将自动重连）：{exc}")
                    need_reset = True
            finally:
                if ser is not None:
                    if self._stop.is_set() and not need_reset:
                        # 优雅发送 Q 让板端脚本安全释放编码器并退回 >>>，保留 /sdcard/micropython 常驻，下次秒启
                        try:
                            ser.write(b"Q\n")
                            ser.flush()
                            _read_until(ser, b"\x04>", timeout=0.6)
                            ser.write(b"\x02\r\n")
                            ser.flush()
                            _read_until(ser, b">>> ", timeout=0.3)
                        except Exception:
                            pass
                    try:
                        ser.close()
                    except Exception:
                        pass
            if need_reset and not self._stop.is_set():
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
    if (cur is not None and cur.get('alive') and not cur.get('stop')
            and cur.get('ip') and cur.get('ip') != '0.0.0.0' and cur.get('port') == port
            and cur.get('w') == w and cur.get('h') == h and cur.get('skip') == skip and cur.get('ver') == 7):
        return (cur['ip'], cur['port'])
    _cw_stop()
    try:
        import vision_service
        vision_service.get_service().stop()
    except Exception:
        pass
    sta = network.WLAN(network.STA_IF)
    sta.active(True)
    ip = '0.0.0.0'
    if sta.isconnected():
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
        'stop': False, 'alive': True, 'ip': ip, 'port': port, 'w': w, 'h': h, 'skip': skip, 'ver': 7,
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
                        while sent < end_len and not st['stop']:
                            try:
                                n = conn.send(mv[sent:end_len])
                                if n is None or n <= 0:
                                    if time.ticks_diff(time.ticks_ms(), t_s0) > 30:
                                        send_ok = False
                                        break
                                    time.sleep_ms(2)
                                else:
                                    sent += n
                            except OSError as oe:
                                code = oe.args[0] if oe.args else -1
                                if code in (11, 115, 35):
                                    if time.ticks_diff(time.ticks_ms(), t_s0) > 30:
                                        send_ok = False
                                        break
                                    time.sleep_ms(2)
                                else:
                                    send_ok = False
                                    break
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
        script = (
            CAM_WRIST_START_SCRIPT
            .replace("__PORT__", str(tcp_port))
            .replace("__W__", str(width))
            .replace("__H__", str(height))
            .replace("__SKIP__", str(skip))
            .replace("__SSID__", repr(ssid))
            .replace("__PWD__", repr(password))
        )
        # 剥离注释与空行缩减 UART 载荷，避免 115200 baud Raw REPL 丢字节
        compact_lines = [
            ln for ln in script.splitlines()
            if ln.strip() and not ln.lstrip().startswith("#")
        ]
        payload = ("\n".join(compact_lines) + "\n").encode("utf-8")

        text = ""
        probe_cmd = (
            f"_s=globals().get('_CW_STATE');"
            f"print('__CW_OK__='+repr((_s['ip'],_s['port'])) "
            f"if (_s and _s.get('alive') and not _s.get('stop') and _s.get('ver')==7 "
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
            if ser.in_waiting:
                ser.read(ser.in_waiting)
            if attempt == 0:
                # 极速热复用探测（~0.15s）：若板端 ver=7 非阻塞 TCP 服务已在运行，直接复用并立即释放 COM11
                ser.write(probe_cmd)
                ser.flush()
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
                 log: Callable[[str], None] = print):
        self.host = host
        self.port = int(port)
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
            raise RuntimeError(f"cam_wrist Wi-Fi ({self.host}:{self.port}) 未收到首帧：{self._error or '超时'}")

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _run(self) -> None:
        seq = 0
        was_connected = False
        while not self._stop.is_set():
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(2.0)
            try:
                sock.connect((self.host, self.port))
                try:
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                except Exception:
                    pass
                fps_t = time.monotonic()
                fps_cnt = 0
                if was_connected:
                    self._reconnects += 1
                    self.log(f"[cam_wrist] Wi-Fi 自动重连成功（累计重连 {self._reconnects} 次）")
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
                    seq += 1
                    fps_cnt += 1
                    now_m = time.monotonic()
                    if now_m - fps_t >= 0.5:
                        self._fps = fps_cnt / (now_m - fps_t)
                        fps_t = now_m
                        fps_cnt = 0
                    with self._lock:
                        self._frame = CameraFrame("cam_wrist", jpg, time.time(), now_m, seq, b_ms)
                    was_connected = True
                    if not self._ready.is_set():
                        self._ready.set()
                        self.log(f"[cam_wrist] Wi-Fi 收流就绪 ({self.host}:{self.port}, 首帧 {len(jpg)}B)")
            except Exception as exc:
                self._fps = 0.0
                self._error = repr(exc)
                if not self._stop.is_set():
                    self._stop.wait(0.3)
            finally:
                try:
                    sock.close()
                except Exception:
                    pass


# ==============================================================================
# 3. 双相机统一管理器
# ==============================================================================

class DualCameraHub:
    """同时管理 cam_top (USB) + cam_wrist (Wi-Fi) 同步 15 FPS 采流。"""

    def __init__(self, *, top_data_port: Optional[str] = None, top_ctrl_port: Optional[str] = None,
                 wrist_repl_port: Optional[str] = None, wrist_ip: Optional[str] = None,
                 wrist_tcp_port: int = DEFAULT_WRIST_TCP_PORT,
                 wifi_ssid: Optional[str] = None, wifi_password: Optional[str] = None,
                 enable_top: bool = True, enable_wrist: bool = True,
                 skip: int = 2, wrist_skip: int = DEFAULT_WRIST_SKIP, log: Callable[[str], None] = print):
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
        self.log = log

        self.top_client: Optional[CamTopClient] = None
        self.wrist_client: Optional[CamWristWifiClient] = None
        self._started_wrist_board = False

    def _start_wrist(self, info: dict) -> None:
        if not self.wrist_ip:
            if not self.wrist_repl_port:
                raise RuntimeError("未检测到 cam_wrist REPL 串口（CH342 SER=5C38089142）")
            if not self.wifi_ssid or not self.wifi_password:
                raise RuntimeError("缺少 Wi-Fi 配置：请先运行 config 初始化 local_wifi.json 或传入 --wifi-ssid/--wifi-pass")
            ip, port = start_cam_wrist_wifi_server(
                self.wrist_repl_port, self.wifi_ssid, self.wifi_password,
                tcp_port=self.wrist_tcp_port, skip=self.wrist_skip, log=self.log,
            )
            self.wrist_ip = ip
            self.wrist_tcp_port = port
            self._started_wrist_board = True
        self.wrist_client = CamWristWifiClient(self.wrist_ip, self.wrist_tcp_port, log=self.log)
        self.wrist_client.start()
        info["cam_wrist"] = f"{self.wrist_ip}:{self.wrist_tcp_port}"

    def _start_top(self, info: dict) -> None:
        if not self.top_data_port:
            raise RuntimeError("未检测到 cam_top USB OTG 串口（VID:1209 PID:ABD1）")
        self.top_client = CamTopClient(
            self.top_data_port, self.top_ctrl_port, skip=self.skip, log=self.log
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
        if self.enable_wrist:
            self._start_wrist(info)
        if self.enable_top:
            self._start_top(info)
        return info

    def snapshot_pair(self) -> tuple[Optional[CameraFrame], Optional[CameraFrame]]:
        top = self.top_client.latest() if self.top_client else None
        wrist = self.wrist_client.latest() if self.wrist_client else None
        return top, wrist

    def status(self) -> dict:
        now_m = time.monotonic()
        top, wrist = self.snapshot_pair()
        return {
            "cam_top": {
                "enabled": self.enable_top,
                "fps": round(self.top_client.fps, 1) if self.top_client else 0.0,
                "seq": top.seq if top else 0,
                "age_ms": round((now_m - top.mono_time) * 1000.0, 1) if top else -1.0,
                "bytes": len(top.jpeg) if top else 0,
                "reconnects": self.top_client.reconnects if self.top_client else 0,
                "error": self.top_client.error if self.top_client else None,
            },
            "cam_wrist": {
                "enabled": self.enable_wrist,
                "fps": round(self.wrist_client.fps, 1) if self.wrist_client else 0.0,
                "seq": wrist.seq if wrist else 0,
                "age_ms": round((now_m - wrist.mono_time) * 1000.0, 1) if wrist else -1.0,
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
        if stop_wrist_board and self._started_wrist_board and self.wrist_repl_port:
            stop_cam_wrist_wifi_server(self.wrist_repl_port, log=self.log)
            self._started_wrist_board = False
