"""Direct REF Fibre for the inspected 353-endpoint firmware.

The trajectory and read-only sessions cannot enable motors. A separate one-shot
session permits just the reviewed boolean and its trigger. No automatic retries. The simulator uses the same packet path.
"""
from contextlib import contextmanager
from dataclasses import dataclass
import hashlib
import struct
import time

from .checks import Frame, six, in_range, delta_deg, STALE_MS

SERIAL = 0x315934803433
CRC = 0x4C7E
SIZE = 23574
SHA256 = "1375ecf6760d1b7dbfe346d44575fadd16464add0cf0b88c8ad12fe8d0bc1c1d"
WATCHDOG_MS = 250
VMAX = 5.
AMAX = 20.
READS = {1: 8, 343: 30, 351: 1, 349: 4, 350: 4}
# Query 340 is the readback of begin, not a free-standing command.
STREAM = {337: (4, 0), 338: (4, 0), 339: (4, 0), 336: (0, 0),
          340: (0, 1), 341: (0, 0), 342: (32, 30)}
SETTINGS = {337: struct.pack("<I", WATCHDOG_MS), 338: struct.pack("<f", VMAX),
            339: struct.pack("<f", AMAX)}


class RefError(RuntimeError):
    pass


def pack_position(seq, q):
    # No extrapolated velocity while waiting for ROS. Current field joint offsets are zero.
    if not in_range(q):
        raise ValueError("指令越过固件限位")
    data = bytearray(struct.pack("<H", seq))
    for angle in six(q):
        data.extend(round(angle * 10000).to_bytes(3, "little", signed=True))
    data.extend(bytes(12))
    return bytes(data)


def decode(data):
    if len(data) != 30:
        raise RefError("状态长度异常")
    tick, seq, flags = struct.unpack_from("<IHH", data)
    q = tuple(int.from_bytes(data[i:i+3], "little", signed=True)/10000
              for i in range(8,26,3))
    return Frame(tick, seq, flags, data[28], data[29], data[26], q)


def validate_request(endpoint, payload, size, writable):
    if endpoint == 0:
        if len(payload) == 4 and 0 < size <= 30:
            offset, = struct.unpack("<I", payload)
            if offset + size <= SIZE or (offset == SIZE and size == 1):
                return
    elif endpoint in READS and not payload and size == READS[endpoint]:
        return
    elif writable and STREAM.get(endpoint) == (len(payload), size):
        if endpoint in SETTINGS and payload != SETTINGS[endpoint]:
            raise RefError("未允许的流式参数")
        if endpoint == 342:
            q = [int.from_bytes(payload[i:i+3],"little",signed=True)/10000 for i in range(2,20,3)]
            if not in_range(q) or any(payload[20:]):
                raise RefError("位置或速度前馈无效")
        return
    raise RefError("端点或参数不在允许范围")


class EnableGate:
    """Single parameter + trigger, single direction. No trajectory endpoint."""
    def __init__(self, requested):
        if type(requested) is not bool:
            raise ValueError("需要明确使能或失能")
        self.packets = [(304,bytes([requested]),0),(303,b"",0)]

    def check(self, ep, payload, size):
        if not self.packets or self.packets[0]!=(ep,payload,size):
            raise RefError("使能请求方向、顺序或次数不符")
        self.packets.pop(0)


class StandbyGate:
    """Power standby session: RGB read (352), at most one RGB off (306+305) before 351,
    and at most one sleep and/or one wake (351)."""
    def __init__(self):
        self.slept = False
        self.woke = False
        self.rgb_stage = 0  # 0: unused, 1: 306 sent (must send 305 next), 2: 305 sent

    def check(self, ep, payload, size):
        if ep == 306:
            if self.slept or self.woke or self.rgb_stage != 0:
                raise RefError("RGB 关闭顺序、次数或时机不符")
            if payload != b"\x00" or size != 0:
                raise RefError("RGB 参数仅允许关闭")
            self.rgb_stage = 1
            return
        if ep == 305:
            if self.slept or self.woke or self.rgb_stage != 1:
                raise RefError("RGB 触发顺序、次数或时机不符")
            if payload or size != 0:
                raise RefError("RGB 触发参数无效")
            self.rgb_stage = 2
            return
        if self.rgb_stage == 1:
            raise RefError("RGB 参数后必须紧接触发命令")
        if ep == 352:
            if payload or size != 4:
                raise RefError("RGB 状态读取参数无效")
            return
        if ep == 351 and len(payload) == 1 and size == 1 and payload in (b"\x00", b"\x01"):
            if payload == b"\x01":
                if self.slept or self.woke:
                    raise RefError("休眠切换次数或顺序不符")
                self.slept = True
            else:
                if self.woke:
                    raise RefError("唤醒切换次数不符")
                self.woke = True
            return
        raise RefError("休眠会话端点或参数不在允许范围")


@contextmanager
def usb_device(*, writable=False, transition=None, standby=False):
    if type(standby) is not bool:
        raise ValueError("standby 需要明确布尔值")
    if (writable and transition is not None) or (standby and (writable or transition is not None)):
        raise RefError("使能、轨迹与休眠会话不能混合授权")
    gate = EnableGate(transition) if transition is not None else None
    standby_gate = StandbyGate() if standby else None
    import usb.core
    import usb.util
    args = dict(find_all=True, idVendor=0x1209, idProduct=0x0D32)
    try:
        found = list(usb.core.find(**args))
    except usb.core.NoBackendError:
        import libusb_package
        found = list(usb.core.find(backend=libusb_package.get_libusb1_backend(), **args))
    if len(found) != 1:
        raise RefError("没有唯一的 REF 1209:0D32")
    dev = found[0]
    claimed = False
    try:
        if dev.serial_number != f"{SERIAL:012X}":
            raise RefError("USB 序列号与本臂不符")
        it = dev.get_active_configuration()[(2,0)]
        eps = {e.bEndpointAddress:e for e in it}
        if ((it.bInterfaceClass,it.bInterfaceSubClass)!=(0,1) or
                set(eps)!={3,131} or any(usb.util.endpoint_type(e.bmAttributes)!=2
                    or e.wMaxPacketSize!=64 for e in eps.values())):
            raise RefError("REF 接口 2 或 Bulk 端点不匹配")
        usb.util.claim_interface(dev,2)
        claimed = True

        def transaction(packet):
            seq, field, size = struct.unpack_from("<HHH",packet)
            endpoint = field & 0x7fff
            if (not field & 0x8000 or not 0 < seq < 32768 or
                    packet[-2:]!=struct.pack("<H", CRC if endpoint else 1)):
                raise RefError("请求头无效")
            if gate and endpoint in (303,304):
                gate.check(endpoint,packet[6:-2],size)
            elif standby_gate and (endpoint in (305, 306, 352) or (endpoint == 351 and packet[6:-2])):
                standby_gate.check(endpoint,packet[6:-2],size)
            else:
                if standby_gate and standby_gate.rgb_stage == 1:
                    raise RefError("RGB 参数后必须紧接触发命令")
                validate_request(endpoint, packet[6:-2], size, writable)
            timeout = 150 if endpoint == 0 else 60
            if eps[3].write(packet,timeout=timeout) != len(packet):
                raise RefError("USB 短写")
            return bytes(eps[131].read(64,timeout=timeout))

        unit = Device(transaction, writable=writable, transition=transition, standby=standby)
        unit.verify()
        yield unit
    finally:
        try:
            if claimed:
                usb.util.release_interface(dev,2)
        finally:
            usb.util.dispose_resources(dev)


@dataclass
class Device:
    exchange: object
    writable: bool = False
    clock: object = time.perf_counter
    sleep: object = time.sleep
    transition: object = None
    standby: bool = False

    def __post_init__(self):
        if type(self.standby) is not bool:
            raise ValueError("standby 需要明确布尔值")
        if (self.transition is not None and self.writable) or (
            self.standby and (self.writable or self.transition is not None)
        ):
            raise RefError("不能混合授权")
        self._gate = EnableGate(self.transition) if self.transition is not None else None
        self._standby_gate = StandbyGate() if self.standby else None
        self._seq = 0
        self.verified = False
        self.attempted = self.engaged = self.broken = False
        self.rtt_ms = 0.
        self.stop_confirmed = False
        self.frames = 0
        self.sent = 0

    def _rpc(self, ep, payload=b"", size=0):
        if self.broken and ep != 341:
            raise RefError("链路异常，禁止继续或自动重试")
        if ep and not self.verified:
            raise RefError("未核验目录")
        if self._gate and ep in (303,304):
            self._gate.check(ep,payload,size)
        elif self._standby_gate and (ep in (305, 306, 352) or (ep == 351 and payload)):
            self._standby_gate.check(ep,payload,size)
        else:
            if self._standby_gate and self._standby_gate.rgb_stage == 1:
                raise RefError("RGB 参数后必须紧接触发命令")
            validate_request(ep, payload, size, self.writable)
        # Keep marker bit set without ever using the same sequence twice in a row.
        self._seq = (self._seq+1) & 0x7fff
        seq = self._seq | 0x80
        packet = (struct.pack("<HHH",seq,ep | 0x8000,size) + payload +
                  struct.pack("<H",CRC if ep else 1))
        t0 = self.clock()
        try:
            reply = self.exchange(packet)
            self.rtt_ms = (self.clock()-t0)*1000
            n = 0 if ep == 0 and payload == struct.pack("<I", SIZE) else size
            if len(reply)!=n+2 or reply[:2]!=struct.pack("<H",seq|0x8000):
                raise RefError(f"端点 {ep} 应答序号或长度不符")
            if ep and self.rtt_ms >= 100:
                raise RefError(f"端点 {ep} 读写超时")
            return reply[2:]
        except BaseException:
            self.broken = True
            raise

    def verify(self):
        if self.engaged or self.attempted:
            raise RefError("会话已使用")
        self.verified = False
        raw = b"".join(self._rpc(0, struct.pack("<I", offset),min(30,SIZE-offset))
                       for offset in range(0,SIZE,30))
        self._rpc(0,struct.pack("<I",SIZE),1)
        if hashlib.sha256(raw).hexdigest() != SHA256:
            raise RefError("协议目录与已刷入版本不符")
        self.verified = True
        if int.from_bytes(self._rpc(1,size=8),"little")!=SERIAL:
            self.verified = False
            raise RefError("Fibre 序列号不符")

    def power(self):
        return self._rpc(351,size=1)[0]

    def _check_disabled_idle(self):
        if self.power() != 0:
            raise RefError("电源状态非空闲")
        s1 = self.snapshot()
        self.sleep(.01)
        s2 = self.snapshot()
        for s in (s1, s2):
            if s.fault or s.state or (s.flags & 0x81ff):
                raise RefError(f"休眠前状态非空闲 state={s.state} fault={s.fault} flags={s.flags:#x}")
        elapsed = (s2.tick - s1.tick) & 0xffffffff
        if not 0 < elapsed < 1000000:
            raise RefError("主控时钟停滞、回退或快照间隔过长")
        if delta_deg(s1.q, s2.q) > 0.1:
            raise RefError("休眠前姿态仍在变化")
        return s2

    def idle_check(self):
        if not self.standby or not self.verified or self.broken:
            raise RefError("仅限已核验且正常的休眠会话")
        if self.power() != 0:
            raise RefError("电源状态非空闲")
        rgb = self._rpc(352, size=4)
        if rgb[2] not in (0, 1) or rgb[3] != 0:
            raise RefError(f"RGB 状态异常 rgb={list(rgb)}")
        self._last_rgb = rgb
        s1 = self.snapshot()
        self.sleep(.01)
        s2 = self.snapshot()
        for s in (s1, s2):
            if s.fault or s.state or (s.flags & 0x81ff):
                raise RefError(f"休眠前状态非空闲 state={s.state} fault={s.fault} flags={s.flags:#x}")
        elapsed = (s2.tick - s1.tick) & 0xffffffff
        if not 0 < elapsed < 1000000:
            raise RefError("主控时钟停滞、回退或快照间隔过长")
        if delta_deg(s1.q, s2.q) > 0.1:
            raise RefError("休眠前姿态仍在变化")
        return s2

    def set_standby(self, asleep: bool):
        if not self.standby or not self.verified or self.broken:
            raise RefError("仅限已核验且正常的休眠会话")
        if type(asleep) is not bool:
            raise ValueError("asleep 必须为严格 bool")
        target = 1 if asleep else 0
        current = self.power()
        if current == target:
            return int(current)
        if asleep:
            self.idle_check()
            if self._last_rgb[2] == 1:
                self._check_disabled_idle()
                self._rpc(306, b"\x00", size=0)
                self._rpc(305, b"", size=0)
                rgb_after = self._rpc(352, size=4)
                if rgb_after[2] != 0 or rgb_after[3] != 0:
                    raise RefError(f"关闭 RGB 后复核失败 rgb={list(rgb_after)}")
                self._check_disabled_idle()
        elif current != 1:
            raise RefError(f"唤醒前当前非休眠状态 power={current}")
        status = self._rpc(351, bytes([target]), size=1)[0]
        if status == 2:
            deadline = self.clock() + 1.5
            while status == 2:
                if self.clock() >= deadline:
                    raise RefError("电源切换等待超时")
                self.sleep(.05)
                status = self.power()
        if status != target:
            raise RefError(f"固件拒绝电源切换 status={status}")
        confirm = self.power()
        if confirm != target:
            raise RefError(f"电源切换二次回读不一致 confirm={confirm}")
        return int(confirm)

    def counters(self):
        return tuple(int.from_bytes(self._rpc(ep,size=4),"little") for ep in (349,350))

    def _state(self, ep, payload=b""):
        s = decode(self._rpc(ep,payload,30))
        self.frames += 1
        return s

    def snapshot(self):
        return self._state(343)

    def fresh(self, frame):
        if frame.age_ms+self.rtt_ms >= STALE_MS:
            raise RefError("反馈年龄加 USB 读取时间超限")

    def begin(self, precheck):
        if not self.writable or self.attempted:
            raise RefError("只读或本次会话已经使用")
        self.attempted = True
        for ep, data in SETTINGS.items():
            self._rpc(ep,data)
        precheck()
        self.engaged = True  # Trigger ACK can be lost after the device starts.
        self._rpc(336)
        if self._rpc(340,size=1)!=b"\x01":
            self.engaged = False
            raise RefError("主控拒绝进入流式模式")
        s = self.snapshot()
        self.fresh(s)
        s.validate(running=True,motion=True)
        return s

    def step(self, previous, target):
        if not self.engaged or self.broken:
            raise RefError("流式会话未建立")
        data = pack_position((previous.seq+1)&65535,target)
        self.sent += 1
        frame = self._state(342,data)
        self.fresh(frame)
        frame.validate(previous,running=True,motion=True)
        return frame

    def end(self):
        if not self.engaged:
            return
        self.engaged = False
        self._rpc(341)
        if self.broken:
            raise RefError("链路已出错，停止后不能确认状态")
        deadline = self.clock()+1.
        while self.clock() < deadline:
            self.sleep(.01)
            s = self.snapshot()
            self.fresh(s)
            if s.state == 0:
                s.validate(motion=True)
                self.stop_confirmed = True
                return s
            if s.state!=2 or s.fault or s.flags & 0x17c:
                raise RefError(f"减速时状态异常 state={s.state} fault={s.fault}")
        raise RefError("未确认停止，需现场检查")
