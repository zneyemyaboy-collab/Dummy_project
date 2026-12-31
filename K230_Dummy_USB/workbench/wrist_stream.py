"""借用工作台的串口，在腕部 K230 内存中临时开一个取图服务。

调用方持有串口独占权，且整个预览期间排除其它视觉任务。客户端连接后先发
owner 的 32 个 ASCII 字节，随后按原 JPEG 协议读取。仅用于可信局域网。
"""

from __future__ import annotations

from contextlib import contextmanager
import ipaddress
import re
import socket
from textwrap import dedent, indent
import time

from tools.imitation.cameras import CAM_WRIST_START_SCRIPT
from tools.imitation.config import (
    DEFAULT_WRIST_IMG_HEIGHT, DEFAULT_WRIST_IMG_WIDTH,
    DEFAULT_WRIST_TCP_PORT, load_wifi_config,
)
from tools.nn.fast_upload import RawRepl

# 工作台观察时运动锁定，不与 ACT 遥操作争用处理器。保持原尺寸，隔帧发送。
PREVIEW_WRIST_SKIP = 2

UDP_MAGIC = b"JUDP"
UDP_HDR_SIZE = 20
UDP_CHUNK_BYTES = 1400
UDP_MAX_FRAME_BYTES = 131060
VALID_WRIST_QUALITIES = (25, 30, 35, 40, 45)


# 在串口交接后复查板端资源。只查看状态，不调用普通视觉的启动、停止或交接。
_CHECK = r'''
def _wb_check(owner):
    import sys, vision_service
    import dummy_controller
    if getattr(sys.modules.get('standby_power'), '_profiles', None) is not None:
        return 'ASLEEP'
    if dummy_controller.get_controller().authorization_status(False).get('motion_armed') is not False:
        return 'ARMED'
    status = vision_service.get_service().status(False)
    if status.get('state') != 'STOPPED' or status.get('thread_running') is not False:
        return 'BUSY'
    hud = globals().get('_HUD')
    if hud is not None:
        # Release a display-only result card, never a live or lent sensor.
        release = globals().get('_hud_release')
        if (not isinstance(hud, dict) or 's' not in hud or hud['s'] is not None
                or hud.get('lent') is not False or release is None):
            return 'BUSY'
        if not release():
            return 'BUSY'
    if globals().get('_vs_lcd_on'):
        return 'BUSY'
    vm = sys.modules.get('vision_main')
    if vm and hasattr(vm, 'camera_lent') and vm.camera_lent():
        return 'BUSY'
    for name in ('calibration_capture', 'nn_dataset_capture'):
        session = getattr(sys.modules.get(name), '_session', None)
        if session is not None and getattr(session, 'state', None) != 'STOPPED':
            return 'BUSY'
    st = globals().get('_CW_STATE')
    if st is None:
        return 'FREE'
    if (st.get('wb_owner') == owner and st.get('ver') == 9
            and st.get('alive') and not st.get('stop')):
        return 'READY %s %d' % (st['ip'], st['port'])
    return 'BUSY'
'''

_WIFI = r'''
def _wb_network(name, key):
    import network, time
    sta = network.WLAN(network.STA_IF)
    if not sta.isconnected():
        sta.active(True)
        sta.connect(name, key)
        began = time.ticks_ms()
        while not sta.isconnected() and time.ticks_diff(time.ticks_ms(), began) < 10000:
            time.sleep_ms(100)
    if not sta.isconnected():
        return 'NETWORK'
    try:
        current = sta.config('essid')
    except Exception:
        current = None
    # Some CanMV builds return True for config('essid') in STA mode.
    # Ask for the associated AP instead; never accept a boolean as proof.
    if not isinstance(current, (str, bytes)) or not current:
        try:
            ap = sta.status('ap')
            if isinstance(ap, dict):
                current = ap.get('ssid')
            elif isinstance(ap, (str, bytes)):
                current = ap
            else:
                current = getattr(ap, 'ssid', None)
        except Exception:
            return 'NETWORK'
    if isinstance(current, bytes):
        if current != name.encode('utf-8'):
            return 'NETWORK'
    elif not isinstance(current, str) or current != name:
        return 'NETWORK'
    ip, mask = sta.ifconfig()[:2]
    return 'LAN %s %s' % (ip, mask)
'''


def _part(begin, end, spaces):
    """仅复用原脚本中的编码器配置和单客户端发帧循环，拒绝意外的模板变动。"""
    source = CAM_WRIST_START_SCRIPT
    if source.count(begin) != 1 or source.count(end) != 1 or source.index(end) <= source.index(begin):
        raise RuntimeError("腕部图像模板不匹配")
    return indent(dedent(source[source.index(begin):source.index(end)]).rstrip(), " " * spaces)


_SERVER = r'''
def _wb_open(owner, ip, peer, port, w, h, skip):
    import gc, time, network, socket, _thread, uctypes
    from media.sensor import Sensor, CAM_CHN_ID_0
    from media.media import MediaManager, VIDEO_ENCODE_MOD_ID, VENC_DEV_ID, VENC_CHN_ID_0
    from media.vencoder import Encoder, ChnAttrStr, StreamData
    status = _wb_check(owner)
    if status != 'FREE':
        return status
    if network.WLAN(network.STA_IF).ifconfig()[0] != ip:
        return 'NETWORK'
    st = {'wb_owner': owner, 'ver': 9, 'stop': False, 'alive': False,
          'ip': ip, 'port': port, 'w': w, 'h': h, 'skip': skip,
          'conn': None, 'sent': 0, 'drops': 0}

    def cleanup():
        st['stop'] = True
        ok = True
        for key, method in (('conn', 'close'), ('srv', 'close'), ('sensor', 'stop')):
            try:
                if st.get(key) is not None:
                    getattr(st[key], method)()
            except Exception:
                ok = False
        # The firmware can retain the hardware binding after MediaManager.deinit().
        # Only detach the exact endpoints successfully linked by this session.
        if st.get('link') is not None and globals().get('_CW_STATE') is st:
            try:
                from mpp import sys as msys
                from mpp.sys_struct import k_mpp_chn
                sc, dc = k_mpp_chn(), k_mpp_chn()
                sc.mod_id, sc.dev_id, sc.chn_id = src
                dc.mod_id, dc.dev_id, dc.chn_id = dst
                msys.kd_mpi_sys_unbind(sc, dc)
            except (ImportError, AttributeError):
                pass
            except Exception:
                ok = False
        st['link'] = None
        gc.collect()
        if st.get('started'):
            try:
                st['enc'].Stop(VENC_CHN_ID_0)
            except Exception:
                ok = False
        if st.get('created'):
            try:
                st['enc'].Destroy(VENC_CHN_ID_0)
            except Exception:
                ok = False
        if st.get('media'):
            try:
                MediaManager.deinit()
            except Exception:
                ok = False
        st['alive'] = False
        if ok and globals().get('_CW_STATE') is st:
            globals()['_CW_STATE'] = None

    def authorized(conn):
        buf = b''
        began = time.ticks_ms()
        while not st['stop'] and time.ticks_diff(time.ticks_ms(), began) < 1200:
            try:
                part = conn.recv(32 - len(buf))
            except OSError as exc:
                if not exc.args or exc.args[0] not in (11, 35, 115):
                    return False
                part = None
            if part is None:
                time.sleep_ms(10)
            elif not part:
                return False
            else:
                buf += part
                if len(buf) == 32:
                    return buf == owner
        return False

    def next_jpeg(enc, sd):
        # Never wait forever on the board that also controls the gripper.
        if enc.GetStream(VENC_CHN_ID_0, sd, 1000) == -1:
            raise RuntimeError('wrist JPEG timeout')

__WORK__

    globals()['_CW_STATE'] = st
    try:
__SOCK__
        s = st['sensor'] = Sensor()
        s.reset()
        s.set_framesize(width=w, height=h, chn=CAM_CHN_ID_0)
        s.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)
        enc = st['enc'] = Encoder()
__FORMAT__
        st['link'] = MediaManager.link(src, dst)
        MediaManager.init()
        st['media'] = True
        attr = ChnAttrStr(enc.PAYLOAD_TYPE_JPEG, enc.H264_PROFILE_MAIN, w, h)
        enc.Create(VENC_CHN_ID_0, attr)
        st['created'] = True
        enc.Start(VENC_CHN_ID_0)
        st['started'] = True
        s.run()
        sd = StreamData()
        for _ in range(3):
            next_jpeg(enc, sd)
            enc.ReleaseStream(VENC_CHN_ID_0, sd)
        st['alive'] = True
        _thread.start_new_thread(worker, ())
    except Exception:
        cleanup()
        return 'FAILED'
    return 'READY %s %d' % (ip, port)
'''


_TCP_WORK = r'''    def stream(conn):
        enc = st['enc']
        last_send = time.ticks_ms()
__BUFFERS__
__SEND__

    def worker():
        last = time.ticks_ms()
        limit = 20000
        try:
            sd = StreamData()
            while not st['stop'] and time.ticks_diff(time.ticks_ms(), last) < limit:
                try:
                    conn, addr = st['srv'].accept()
                except OSError:
                    next_jpeg(st['enc'], sd)
                    st['enc'].ReleaseStream(VENC_CHN_ID_0, sd)
                    time.sleep_ms(15)
                    continue
                st['conn'] = conn
                allowed = False
                try:
                    conn.setblocking(False)
                    allowed = addr[0] == peer and authorized(conn)
                    if allowed:
                        stream(conn)
                except OSError:
                    pass
                finally:
                    conn.close()
                    st['conn'] = None
                if allowed:
                    last, limit = time.ticks_ms(), 8000
        except Exception:
            pass
        finally:
            cleanup()'''

_TCP_SOCK = r'''        srv = st['srv'] = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        except (AttributeError, OSError):
            pass
        srv.bind((ip, port))
        srv.listen(1)
        srv.setblocking(False)'''

_UDP_WORK = r'''    def worker():
        srv = st['srv']
        enc = st['enc']
        sd = StreamData()
        buf = bytearray(131072)
        mv = memoryview(buf)
        pkt = bytearray(__UDP_PKT_SIZE__)
        pmv = memoryview(pkt)
        pkt[0:4] = __UDP_MAGIC__
        ba_at = getattr(uctypes, 'bytearray_at', uctypes.bytes_at)
        target = None
        connected = False
        last_hb = 0
        last_active = time.ticks_ms()
        limit = 20000
        idx = 0
        frame_id = 0
        try:
            while not st['stop'] and time.ticks_diff(time.ticks_ms(), last_active) < limit:
                for _ in range(2):
                    try:
                        res = srv.recvfrom(64)
                    except OSError:
                        break
                    if not res:
                        break
                    data, addr = res
                    if not data or not addr:
                        continue
                    if addr[0] != peer or len(data) != 32 or data != owner:
                        continue
                    if target is None:
                        target = (addr[0], addr[1])
                    elif addr[0] != target[0] or addr[1] != target[1]:
                        continue
                    now = time.ticks_ms()
                    last_hb = now
                    last_active = now
                    limit = 8000
                    connected = True
                if connected and time.ticks_diff(time.ticks_ms(), last_hb) > 2000:
                    connected = False
                got = False
                try:
                    next_jpeg(enc, sd)
                    got = True
                    if not connected or target is None:
                        enc.ReleaseStream(VENC_CHN_ID_0, sd)
                        got = False
                        time.sleep_ms(15)
                        continue
                    idx += 1
                    if skip > 1 and (idx % skip) != 0:
                        enc.ReleaseStream(VENC_CHN_ID_0, sd)
                        got = False
                        time.sleep_ms(3)
                        continue
                    total = 0
                    for p in range(sd.pack_cnt):
                        total += sd.data_size[p]
                    if total <= 0 or total > __UDP_MAX_FRAME__:
                        enc.ReleaseStream(VENC_CHN_ID_0, sd)
                        got = False
                        st['drops'] += 1
                        time.sleep_ms(3)
                        continue
                    pos = 0
                    for p in range(sd.pack_cnt):
                        sz = sd.data_size[p]
                        mv[pos:pos + sz] = ba_at(sd.data[p], sz)
                        pos += sz
                    enc.ReleaseStream(VENC_CHN_ID_0, sd)
                    got = False
                finally:
                    if got:
                        enc.ReleaseStream(VENC_CHN_ID_0, sd)
                first = 0
                try:
                    if total >= 4 and buf[0] == 0xFF and buf[1] == 0xD8 and buf[total - 2] == 0xFF and buf[total - 1] == 0xD9:
                        sep = buf.rfind(b'\xff\xd9\xff\xd8\xff', 0, total)
                        if sep >= 0 and sep + 2 < total:
                            first = sep + 2
                            total -= first
                except Exception:
                    first = 0
                frame_id = (frame_id + 1) & 0xFFFFFFFF
                if frame_id == 0:
                    frame_id = 1
                frame_t0 = time.ticks_ms()
                ts = frame_t0 & 0xFFFFFFFF
                pkt[4:8] = frame_id.to_bytes(4, 'big')
                pkt[8:12] = ts.to_bytes(4, 'big')
                pkt[12:16] = total.to_bytes(4, 'big')
                off = 0
                send_ok = True
                while off < total and not st['stop']:
                    if time.ticks_diff(time.ticks_ms(), last_hb) > 2000:
                        connected = False
                        send_ok = False
                        break
                    end = off + __UDP_CHUNK__
                    if end > total:
                        end = total
                    sz = end - off
                    pkt_len = 20 + sz
                    pkt[16:20] = off.to_bytes(4, 'big')
                    pmv[20:pkt_len] = mv[first + off:first + end]
                    chunk_ok = False
                    for attempt in range(3):
                        try:
                            n = srv.sendto(pmv[:pkt_len], target)
                        except OSError as exc:
                            if not exc.args or exc.args[0] not in (11, 35, 105, 115):
                                break
                            n = None
                        if n == pkt_len:
                            chunk_ok = True
                            break
                        if n is not None and n != 0:
                            break
                        if attempt >= 2:
                            break
                        if st['stop'] or time.ticks_diff(time.ticks_ms(), frame_t0) > 24:
                            break
                        time.sleep_ms(1)
                        if st['stop'] or time.ticks_diff(time.ticks_ms(), frame_t0) > 24:
                            break
                    if not chunk_ok:
                        send_ok = False
                        break
                    off = end
                if send_ok and off == total:
                    st['sent'] += 1
                else:
                    st['drops'] += 1
                time.sleep_ms(4)
        except Exception:
            pass
        finally:
            cleanup()'''

_UDP_SOCK = r'''        srv = st['srv'] = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        except (AttributeError, OSError):
            pass
        srv.bind((ip, port))
        srv.setblocking(False)'''


def _validate_quality(quality, udp: bool) -> int | None:
    if quality is None:
        return None
    if type(quality) is not int or quality not in VALID_WRIST_QUALITIES:
        raise ValueError("腕部 JPEG 质量应为 25、30、35、40 或 45")
    if not udp:
        raise ValueError("TCP 模式不支持设置腕部 JPEG 质量")
    return quality


def _server_script(udp=False, quality=None):
    udp_flag = bool(udp)
    validated_quality = _validate_quality(quality, udp_flag)
    fmt = _part("    enc.SetOutBufs(", "    try:\n        link = MediaManager.link", 8)
    if udp_flag:
        work = (_UDP_WORK
                .replace("__UDP_PKT_SIZE__", str(UDP_HDR_SIZE + UDP_CHUNK_BYTES))
                .replace("__UDP_MAGIC__", repr(UDP_MAGIC))
                .replace("__UDP_MAX_FRAME__", str(UDP_MAX_FRAME_BYTES))
                .replace("__UDP_CHUNK__", str(UDP_CHUNK_BYTES)))
        script = (_SERVER.replace("__WORK__", work).replace("__SOCK__", _UDP_SOCK)
                  .replace("__FORMAT__", fmt))
        if validated_quality is not None:
            anchor = "        enc.Create(VENC_CHN_ID_0, attr)"
            if script.count(anchor) != 1:
                raise RuntimeError("腕部编码器创建模板不匹配")
            script = script.replace(
                anchor,
                f"        attr.mjpeg_quality_factor = {validated_quality}\n{anchor}",
            )
        return script
    buffers = _part("        sd = StreamData()\n        pkt =", "        try:\n            while not st['stop']:", 8)
    send = _part("                try:\n                    conn.setsockopt(",
                 "                except Exception:\n                    pass\n                finally:\n", 8)
    if send.count("enc.GetStream(VENC_CHN_ID_0, sd)") != 1:
        raise RuntimeError("腕部编码器取帧模板不匹配")
    send = send.replace("enc.GetStream(VENC_CHN_ID_0, sd)", "next_jpeg(enc, sd)")
    # 原循环可在对端不再读取时无限跳帧。连续 5 秒未发完一帧就释放该连接。
    send = send.replace("while not st['stop']:", "while not st['stop'] and time.ticks_diff(time.ticks_ms(), last_send) < 5000:")
    send = send.replace("st['sent'] += 1", "st['sent'] += 1\n                last_send = time.ticks_ms()")
    work = (_TCP_WORK.replace("__BUFFERS__", buffers)
            .replace("__SEND__", send + "\n        except OSError:\n            pass"))
    return (_SERVER.replace("__WORK__", work).replace("__SOCK__", _TCP_SOCK)
            .replace("__FORMAT__", fmt))


_STOP = r'''
def _wb_close(owner):
    import time
    st = globals().get('_CW_STATE')
    if st is None:
        return 'CLOSED'
    if st.get('wb_owner') != owner or st.get('ver') != 9:
        return 'BUSY'
    st['stop'] = True
    began = time.ticks_ms()
    while st.get('alive') and time.ticks_diff(time.ticks_ms(), began) < 3000:
        time.sleep_ms(25)
    return 'CLOSED' if globals().get('_CW_STATE') is None else 'FAILED'
'''


def _write(port, data):
    if port.write(data) != len(data):
        raise OSError("腕部串口写入不完整")


@contextmanager
def _borrowed(port, owner):
    if not isinstance(owner, str) or not re.fullmatch(r"[0-9a-f]{32}", owner):
        raise ValueError("腕部预览会话标识无效")
    repl = RawRepl(port)
    try:
        try:
            # RawRepl.enter 会发送中断，借出的空闲串口只发一次 Ctrl-A。
            _write(port, b"\x01")
            repl._read_until(b"raw REPL; CTRL-B to exit\r\n>", 3)
            yield repl
        finally:
            _write(port, b"\x02")
            repl._read_until(b">>> ", 2)
    except _Refusal:
        raise
    except Exception:
        # RawRepl 超时和板端异常可能夹带源码，不允许把这些内容传到上层日志。
        raise RuntimeError("腕部相机通信异常，请检查连接及板端状态") from None


class _Refusal(RuntimeError):
    pass


def _call(repl, source, expression):
    payload = (source + "\nprint('\\n__WB_CAM__=' + " + expression + ")\n").encode("ascii")
    for index in range(0, len(payload), 48):
        _write(repl.port, payload[index:index + 48])
        time.sleep(0.005)
    _write(repl.port, b"\x04")
    repl._read_until(b"OK", 4)
    reply = repl._result(18)
    matches = re.findall(r"^__WB_CAM__=([^\r\n]+)", reply, re.M)
    if len(matches) != 1:
        raise _Refusal("腕部相机未返回有效状态")
    if matches[0] == "BUSY":
        raise _Refusal("腕部相机已被视觉或另一会话占用")
    if matches[0] == "ASLEEP":
        raise _Refusal("腕部 K230 处于低功耗，请先手动恢复工作档")
    if matches[0] == "ARMED":
        raise _Refusal("腕部控制板未确认运动已锁定，未启动图像流")
    if matches[0] == "NETWORK":
        raise _Refusal("腕部相机未接入已配置的局域网")
    return matches[0]


def _route(ip, mask, port):
    network = ipaddress.IPv4Network((ip, mask), strict=False)
    if not any(network.subnet_of(ipaddress.IPv4Network(block)) for block in
               ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")):
        raise _Refusal("腕部相机地址不在本地私网")
    # UDP connect 只作路由选择，不发送报文，不改 PC 网络配置。
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.connect((ip, port))
        peer = probe.getsockname()[0]
    if ipaddress.IPv4Address(peer) not in network or peer == ip:
        raise _Refusal("电脑与腕部相机不在同一局域网")
    return peer


def _wifi_arg(value):
    # 每字节转义，防止串口意外回显可读文本。只在已确认的 raw 会话中传送。
    escaped = "".join(r"\x%02x" % byte for byte in value.encode("utf-8"))
    return f"b'{escaped}'.decode('utf-8')"


def _ready(reply):
    match = re.fullmatch(r"READY ([0-9.]+) ([0-9]{1,5})", reply)
    if not match or not 1 <= int(match[2]) <= 65535:
        raise _Refusal("腕部相机没有启动，请检查资源占用")
    return str(ipaddress.IPv4Address(match[1])), int(match[2])


def start(port, owner: str, *, skip=None, config=None, udp: bool = False, quality: int | None = None) -> tuple[str, int]:
    """同一会话可复用，其余占用一律拒绝。无冷启动重试。"""
    skip = PREVIEW_WRIST_SKIP if skip is None else skip
    if type(skip) is not int or skip not in (1, 2, 3):
        raise ValueError("腕部跳帧值应为 1、2 或 3")
    udp_flag = bool(udp)
    validated_quality = _validate_quality(quality, udp_flag)
    with _borrowed(port, owner) as repl:
        reply = _call(repl, _CHECK, f"_wb_check(b'{owner}')")
        if reply != "FREE":
            return _ready(reply)
        cfg = load_wifi_config() if config is None else config
        ssid, password = cfg.get("ssid"), cfg.get("password")
        tcp_port = cfg.get("wrist_tcp_port", DEFAULT_WRIST_TCP_PORT)
        if (not all(isinstance(v, str) and v for v in (ssid, password))
                or type(tcp_port) is not int or not 1 <= tcp_port <= 65535):
            raise _Refusal("请检查腕部相机的本地 Wi-Fi 配置")
        reply = _call(repl, _WIFI, f"_wb_network({_wifi_arg(ssid)}, {_wifi_arg(password)})")
        if not re.fullmatch(r"LAN [0-9.]+ [0-9.]+", reply):
            raise _Refusal("腕部相机网络地址无效")
        _, ip, mask = reply.split()
        peer = _route(ip, mask, tcp_port)
        call = (f"_wb_open(b'{owner}', {ip!r}, {peer!r}, {tcp_port}, "
                f"{DEFAULT_WRIST_IMG_WIDTH}, {DEFAULT_WRIST_IMG_HEIGHT}, {skip})")
        result = _ready(_call(repl, _CHECK + _server_script(udp=udp_flag, quality=validated_quality), call))
        if result != (ip, tcp_port):
            raise _Refusal("腕部相机地址已改变")
        return result


def stop(port, owner: str) -> None:
    """仅请求本会话的板端线程退出，资源由线程自己清理。"""
    with _borrowed(port, owner) as repl:
        if _call(repl, _STOP, f"_wb_close(b'{owner}')") != "CLOSED":
            raise _Refusal("腕部相机资源尚未确认释放")
