"""通过工作台已借出的腕部 K230 串口获取单张照片，仅在 RAM 中处理。"""

from __future__ import annotations

import base64
import hashlib
import re
import time

from .wrist_stream import _CHECK, _Refusal, _borrowed, _call, _write


# 保留原预检（运动已锁定、普通视觉已停止、无其它相机占用），只换所有权判定。
_HEAD, _SPLIT, _ = _CHECK.partition("    if (st.get('wb_owner')")
if not _SPLIT:
    raise RuntimeError("腕部相机预检模板不匹配")
_USB = _HEAD.replace("def _wb_check(", "def _wu_check(") + r'''
    if st.get('usb_owner') == owner and st.get('alive') and not st.get('stop'):
        return 'OWNED'
    return 'BUSY'

def _wu_release(st):
    import gc
    from media.media import MediaManager
    if globals().get('_CW_STATE') is not st or st.get('stop'):
        return 'FAILED'
    st['stop'] = True
    st['alive'] = False
    ok = True
    try:
        if st.get('sensor') is not None:
            st['sensor'].stop()
    except Exception:
        ok = False
    try:
        if st.get('media'):
            MediaManager.deinit()
    except Exception:
        ok = False
    gc.collect()
    if ok and globals().get('_CW_STATE') is st:
        globals()['_CW_STATE'] = None
        return 'CLOSED'
    return 'FAILED'

def _wu_open(owner):
    import time, _thread
    status = _wu_check(owner)
    if status != 'FREE':
        return status
    from media.sensor import Sensor, CAM_CHN_ID_0
    from media.media import MediaManager
    lock = _thread.allocate_lock()
    st = {'usb_owner':owner, 'alive':False, 'stop':False, 'lock':lock}

    def watch():
        while True:
            time.sleep_ms(500)
            lock.acquire()
            try:
                if (globals().get('_CW_STATE') is not st or st.get('usb_owner') != owner
                        or st['stop']):
                    return
                if time.ticks_diff(time.ticks_ms(), st['last']) >= 30000:
                    _wu_release(st)
                    return
            finally:
                lock.release()

    globals()['_CW_STATE'] = st
    try:
        s = st['sensor'] = Sensor()
        s.reset()
        s.set_framesize(width=640, height=480, chn=CAM_CHN_ID_0)
        s.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)
        MediaManager.init()
        st['media'] = True
        s.run()
        for _ in range(6):
            s.snapshot(chn=CAM_CHN_ID_0, timeout=1500)
        st['last'] = time.ticks_ms()
        st['alive'] = True
        _thread.start_new_thread(watch, ())
        return 'OWNED'
    except Exception:
        _wu_release(st)
        return 'FAILED'

def _wu_fetch(owner):
    import time, ubinascii, hashlib, gc
    from media.sensor import CAM_CHN_ID_0
    st = globals().get('_CW_STATE')
    if not st or st.get('usb_owner') != owner:
        return 'BUSY'
    lock = st['lock']
    lock.acquire()
    try:
        status = _wu_check(owner)
        if status != 'OWNED' or globals().get('_CW_STATE') is not st:
            return status
        sensor = st['sensor']
        for _ in range(2):
            sensor.snapshot(chn=CAM_CHN_ID_0, timeout=1500)
        img = sensor.snapshot(chn=CAM_CHN_ID_0, timeout=1500)
        print('\n@WU:SNAP')
        jpg = img.compress(quality=40)
        view = memoryview(jpg)
        if len(view) > 65536:
            return 'LARGE'
        digest = hashlib.sha256()
        digest.update(view)
        for pos in range(0, len(view), 576):
            b64 = ubinascii.b2a_base64(view[pos:pos+576], False)
            print('@WU:%d:%s' % (pos, b64.decode()))
        return 'DONE %d %s' % (len(view), ubinascii.hexlify(digest.digest()).decode())
    finally:
        st['last'] = time.ticks_ms()
        lock.release()
        gc.collect()
'''

_CLOSE = r'''
def _wu_close(owner):
    st = globals().get('_CW_STATE')
    if st is None:
        return 'CLOSED'
    if st.get('usb_owner') != owner:
        return 'BUSY'
    lock = st['lock']
    lock.acquire()
    try:
        if globals().get('_CW_STATE') is None:
            return 'CLOSED'
        return _wu_release(st)
    finally:
        lock.release()
'''


def start(port, owner: str) -> None:
    with _borrowed(port, owner) as repl:
        if _call(repl, _USB, f"_wu_open(b'{owner}')") != "OWNED":
            raise _Refusal("腕部 USB 相机启动失败")


def _receive(repl, on_snapshot):
    """标记一到就取顶部相机帧，不能等到整张照片传完才配对。"""
    buf = repl.buffer
    deadline = time.monotonic() + 13
    called = failed = False
    while True:
        if not called and re.search(rb"@WU:SNAP\r?\n", buf):
            called = True
            try:
                on_snapshot()
            except Exception:
                failed = True  # 先读完本次响应，避免剩余图像进入工作台 RPC
        if b"\x04>" in buf:
            break
        if len(buf) > 100000 or time.monotonic() >= deadline:
            raise _Refusal("腕部 USB 照片接收超时或超长")
        buf.extend(repl.port.read(min(repl.port.in_waiting or 1, 1024 if called else 64)))
    if failed:
        raise _Refusal("腕部拍摄时未能取得俯视帧")
    payload, sep, rest = bytes(buf).partition(b"\x04")
    if not sep or not rest.startswith(b"\x04>"):
        raise _Refusal("腕部相机拍摄失败")
    status = re.findall(rb"^@WU:END:([^\r\n]+)", payload, re.M)
    if status == [b"ARMED"]:
        raise _Refusal("腕部控制板未确认运动已锁定")
    if status == [b"LARGE"]:
        raise _Refusal("腕部 JPEG 超过 64 KiB")
    if not called or len(status) != 1:
        raise _Refusal("腕部相机会话已失效或被占用")
    end = re.fullmatch(rb"DONE (\d+) ([0-9a-f]{64})", status[0])
    jpeg = bytearray()
    for offset, chunk in re.findall(rb"^@WU:(\d+):([A-Za-z0-9+/=]+)\r?$", payload, re.M):
        if int(offset) != len(jpeg) or len(chunk) > 768:
            raise _Refusal("腕部图像数据段不连续")
        jpeg.extend(base64.b64decode(chunk, validate=True))
    if (not end or len(jpeg) > 65536 or len(jpeg) != int(end[1])
            or not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9")
            or hashlib.sha256(jpeg).hexdigest().encode() != end[2]):
        raise _Refusal("腕部 JPEG 数据校验失败")
    return bytes(jpeg)


def fetch(port, owner: str, on_snapshot) -> bytes:
    """借用一次串口取一张原图。回调时刻是主机收到拍摄标记的时刻。"""
    with _borrowed(port, owner) as repl:
        code = f"print('@WU:END:' + _wu_fetch(b'{owner}'))\n".encode("ascii")
        for i in range(0, len(code), 48):
            _write(port, code[i:i+48])
            time.sleep(0.005)
        _write(port, b"\x04")
        repl._read_until(b"OK", 3)
        return _receive(repl, on_snapshot)


def stop(port, owner: str) -> None:
    with _borrowed(port, owner) as repl:
        if _call(repl, _CLOSE, f"_wu_close(b'{owner}')") != "CLOSED":
            raise _Refusal("腕部 USB 相机资源尚未确认释放")
