"""Dummy REF / stream_power_rgb. PC native USB diagnostic; never controls motion.
Default invocation does not even import PyUSB. Use on the unpowered-drive test
bench only. ROS output uses a diagnostic topic, not the live robot's JointState.
"""
from __future__ import annotations
from contextlib import contextmanager
from dataclasses import dataclass
import argparse
import sys
import hashlib
import json
import math
import struct
import time

DESC_BYTES = 23574
DESC_CRC = 0x4C7E
DESC_SHA = '1375ecf6760d1b7dbfe346d44575fadd16464add0cf0b88c8ad12fe8d0bc1c1d'
VID, PID = 0x1209, 0x0D32
NAMES = ['j1','j2','j3','j4','j5','j6']
LIMITS = ((-170,170),(-75,90),(35,180),(-180,180),(-120,120),(-720,720))

@dataclass(frozen=True)
class Reading:
    tick: int
    flags: int
    deg: tuple
    age: int
    state: int
    fault: int

def decode(payload):
    if len(payload) != 30:
        raise ValueError('状态帧长度错误')
    t, _, f = struct.unpack_from('<IHH',payload)
    q = tuple(int.from_bytes(payload[i:i+3],'little',signed=True)/10000
              for i in range(8,26,3))
    return Reading(t, f, q, payload[26],payload[28],payload[29])

def reason(s, previous_tick, rtt_ms=0.0):
    # Conservative screening for the diagnostic topic only. This is never
    # sufficient to authorize an actuator or to establish an absolute zero.
    if s.age >= 25 or s.flags & 32:
        return '关节回包过期'
    if not 0 <= rtt_ms < 25 or s.age+rtt_ms >= 25:
        return '读回时延过大'
    if s.state or s.fault or (s.flags & 0x1ff):
        return '主控不在无故障、未使能、空闲状态'
    if any(not l <= v <= h for v,(l,h) in zip(s.deg,LIMITS)):
        return '关节角超出原限位'
    if previous_tick is None or not 0 < ((s.tick-previous_tick)&0xffffffff) < 500000:
        return '主控时钟待确认'
    return ''

class Observer:
    """No generic write/RPC API. USB OUT carries only two read requests."""
    def __init__(self, exchange):
        self.exchange = exchange
        self.seq = 0
        self.verified = False

    def _read(self, offset=None, size=30):
        self.seq = (self.seq+1)&0x7fff
        seq = self.seq | 0x80
        if offset is None:
            if not self.verified or size!=30:
                raise ValueError('必须先完整核对当前固件')
            packet=struct.pack('<HHHH',seq,0x8000|343,30,DESC_CRC)
        else:
            if not 0<=offset<=DESC_BYTES or not 1<=size<=30:
                raise ValueError('目录请求超出范围')
            packet=struct.pack('<HHHIH',seq,0x8000,size,offset,1)
        data=self.exchange(packet)
        if len(data)<2 or data[:2]!=struct.pack('<H',0x8000|seq):
            raise ValueError('设备应答序号不符')
        return data[2:]

    def verify(self):
        self.verified=False
        raw=bytearray()
        while len(raw)<DESC_BYTES:
            count=min(30,DESC_BYTES-len(raw))
            part=self._read(len(raw),count)
            if len(part)!=count:
                raise ValueError('设备接口目录短读')
            raw.extend(part)
        if self._read(DESC_BYTES,1) or hashlib.sha256(raw).hexdigest()!=DESC_SHA:
            raise ValueError('与 stream_power_rgb 353 端点目录不匹配，拒绝继续')
        self.verified=True
    def snapshot(self):
        if not self.verified:
            raise ValueError('尚未验证设备')
        try:
            return decode(self._read())
        except Exception:
            self.verified=False
            raise

@contextmanager
def open_ref():
    import usb.core
    import usb.util
    try:
        devices=list(usb.core.find(find_all=True,idVendor=VID,idProduct=PID))
    except usb.core.NoBackendError:
        import libusb_package
        backend=libusb_package.get_libusb1_backend()
        if backend is None:
            raise RuntimeError('找不到 libusb 后端')
        devices=list(usb.core.find(find_all=True,idVendor=VID,idProduct=PID,backend=backend))
    if len(devices)!=1:
        raise RuntimeError('需要唯一的 Dummy REF 1209:0D32，未选择其他 USB 设备')
    dev=devices[0]
    claimed=False
    try:
        # Never reset, set configuration, detach a driver or touch the CDC port.
        it=dev.get_active_configuration()[(2,0)]
        if (it.bInterfaceClass,it.bInterfaceSubClass)!=(0,1):
            raise ValueError('USB 接口 2 与预期不符')
        eps={x.bEndpointAddress:x for x in it}
        if set(eps)!={0x03,0x83} or any(x.wMaxPacketSize!=64 or
                usb.util.endpoint_type(x.bmAttributes)!=usb.util.ENDPOINT_TYPE_BULK for x in eps.values()):
            raise ValueError('接口 2 的 Bulk 端点不匹配')
        usb.util.claim_interface(dev,2)
        claimed=True
        def exchange(p):
            if len(p) not in (8,12):raise ValueError('请求大小错误')
            ep=struct.unpack_from('<H',p,2)[0]
            valid=(len(p)==12 and ep==0x8000 and p[-2:]==b'\x01\x00'
                   and 1<=struct.unpack_from('<H',p,4)[0]<=30
                   and struct.unpack_from('<I',p,6)[0]<=DESC_BYTES) or (
                   len(p)==8 and p[2:]==struct.pack('<HHH',0x8000|343,30,DESC_CRC))
            if not valid:
                raise ValueError('只允许读取目录和主控快照')
            if eps[3].write(p,timeout=200)!=len(p):
                raise RuntimeError('状态请求写入长度错误')
            return bytes(eps[0x83].read(64,timeout=200))
        yield Observer(exchange)
    finally:
        try:
            if claimed:usb.util.release_interface(dev,2)
        finally:
            usb.util.dispose_resources(dev)

def monitor(reader,count,ros=False):
    reader.verify()
    print('stream_power_rgb 目录校验通过，仅观察，不控制机械臂',file=sys.stderr)
    node=None
    if ros:
        import rclpy
        from sensor_msgs.msg import JointState
        rclpy.init(args=[])
        node=rclpy.create_node('dummy_ref_observer')
        pub=node.create_publisher(JointState,'/dummy_direct/raw_joint_states',1)
    prev=None
    valid=0
    try:
        for _ in range(count):
            if node is not None and not rclpy.ok():break
            start=time.perf_counter()
            s=reader.snapshot()
            elapsed=(time.perf_counter()-start)*1000
            why=reason(s,prev,elapsed)
            prev=s.tick
            if not why:
                valid+=1
                if node is not None:
                    msg=JointState()
                    msg.header.stamp=node.get_clock().now().to_msg()
                    msg.name=NAMES.copy()
                    msg.position=[math.radians(v) for v in s.deg]
                    pub.publish(msg)
            print(json.dumps({'host_ns':time.time_ns(),'tick_us':s.tick,'oldest_ms':s.age,'rtt_ms':round(elapsed,2),
                 'enabled':bool(s.flags&1),'flags':s.flags,'state':s.state,'fault':s.fault,
                 'raw_deg':s.deg,'blocked':why,'ros_sent':node is not None and not why},ensure_ascii=False),flush=True)
            if s.flags & 3 or s.state or s.fault:
                raise RuntimeError('主控已使能、流式活动或故障，结束只读采样')
            time.sleep(.05)
    finally:
        if node is not None:
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()
    return valid

def main():
    ap=argparse.ArgumentParser(description='REF 原生 USB 只读检查。无参数只显示帮助。')
    ap.add_argument('--read-usb',action='store_true',help='显式打开 REF 的 USB 接口 2；不得与其他控制程序共用')
    ap.add_argument('--ros',action='store_true',help='把合格原始快照发布到独立诊断话题')
    ap.add_argument('--count',default=40,type=int,choices=range(2,1201),metavar='2..1200')
    args=ap.parse_args()
    if not args.read_usb:
        ap.print_help()
        return 0
    with open_ref() as reader:
        valid=monitor(reader,args.count,args.ros)
        print('符合诊断条件的样本数',valid,'。此结果不构成运动授权。',file=sys.stderr)
        return 0 if valid==args.count-1 else 2

if __name__=='__main__':
    raise SystemExit(main())
