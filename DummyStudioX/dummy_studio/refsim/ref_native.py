"""仅用于内存传输的 REF 端点格式校验和设备会话。"""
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


@dataclass
class Device:
    exchange: object
    writable: bool = False
    clock: object = time.perf_counter
    sleep: object = time.sleep
    transition: object = None
    standby: bool = False

    def __post_init__(self):
        if self.standby or self.transition is not None:
            raise RefError("模拟设备没有电源和物理使能端点")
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
        validate_request(ep,payload,size,self.writable)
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
