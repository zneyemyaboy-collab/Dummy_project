"""Windows/Linux 固件台架。仅装入随包分发的模型，通信在当前进程的内存内完成。"""
from __future__ import annotations
import ctypes as ct
from functools import lru_cache
import hashlib
import os
from pathlib import Path
import struct

from .ref_native import Device, CRC, SERIAL, SHA256
from .checks import six, in_range

HERE=Path(__file__).resolve().parent
LIB=HERE/("dsx_ref.dll" if os.name=="nt" else "dsx_ref.so")

@lru_cache(maxsize=1)
def library():
    if not LIB.is_file() or not (LIB.with_name(LIB.name+".sha256")).is_file():
        raise RuntimeError("当前平台缺少 REF 虚拟台架库，仍可进行静态检查")
    if hashlib.sha256(LIB.read_bytes()).hexdigest()!=LIB.with_name(LIB.name+".sha256").read_text("ascii").strip():
        raise RuntimeError("REF 模拟库校验失败")
    lib=ct.CDLL(str(LIB))
    p,u,f,i=ct.c_void_p,ct.c_uint32,ct.c_float,ct.c_int
    for name,rest,args in [
        ("create",p,[p]),("destroy",None,[p]),("advance",None,[p,u,u,i]),
        ("begin",i,[p,u,u,f,f]),("submit",i,[p,u,p]),("stop",None,[p]),
        ("count",u,[p,i]),("snapshot",i,[p,u,p])]:
        fn=getattr(lib,"ref_"+name)
        fn.argtypes=args
        fn.restype=rest
    return lib

class Model:
    """虚拟时钟以秒为单位，控制器每 5 ms 更新一次。"""
    def __init__(self,q):
        q=six(q)
        if not in_range(q):raise ValueError("模型起始姿态越限")
        self.raw=(HERE/"offline_descriptor.json").read_bytes()
        if hashlib.sha256(self.raw).hexdigest()!=SHA256:
            raise RuntimeError("虚拟设备目录与 REF 版本不一致")
        self.lib=library()
        self.ptr=self.lib.ref_create((ct.c_float*6)(*q))
        if not self.ptr:raise RuntimeError("模型初始化失败")
        self.clock=0.
        self.calls=[]
        self.settings={}
        self.age_us=3000
        self.freeze=False
        self.begin_ok=False
        self.intercept=None

    def close(self):
        if self.ptr:
            self.lib.ref_destroy(self.ptr)
            self.ptr=None

    def now(self):
        return self.clock

    def sleep(self,delay):
        if not 0<=delay<=3:raise ValueError("模拟时钟步长异常")
        self.clock+=delay

    def device(self):
        d=Device(self.exchange,writable=True,clock=self.now,sleep=self.sleep)
        d.verify()
        return d

    def exchange(self,packet):
        if self.ptr is None:raise RuntimeError("虚拟台架已释放")
        token,field,size=struct.unpack_from("<HHH",packet)
        ep=field&0x7fff
        if not field&0x8000 or struct.unpack("<H",packet[-2:])[0]!=(CRC if ep else 1):
            raise ValueError("仿真帧校验错误")
        self.calls.append(ep)
        body=packet[6:-2]
        self.clock+=.0003
        t=round(self.now()*1e6)
        self.lib.ref_advance(self.ptr,t,self.age_us,int(self.freeze))
        result=b""
        if ep==0:
            start,=struct.unpack("<I",body)
            result=self.raw[start:start+size]
        elif ep==1:
            result=struct.pack("<Q",SERIAL)
        elif ep==351 and not body:
            result=bytes(1)
        elif ep in (349,350):
            result=struct.pack("<I",self.lib.ref_count(self.ptr,ep))
        elif ep in (337,338,339):
            self.settings[ep]=struct.unpack("<I" if ep==337 else "<f",body)[0]
        elif ep==336:
            self.begin_ok=self.lib.ref_begin(self.ptr,t,*(self.settings[v] for v in (337,338,339)))
        elif ep==340:
            result=bytes([self.begin_ok])
        elif ep==341:
            self.lib.ref_stop(self.ptr)
        elif ep in (342,343):
            if ep==342:
                if len(body)!=32:raise ValueError("模拟关节帧长度无效")
                self.lib.ref_submit(self.ptr,t,body)
            buf=ct.create_string_buffer(30)
            if self.lib.ref_snapshot(self.ptr,t,buf)!=30:raise ValueError("模拟固件回包长度无效")
            result=buf.raw
        else:raise ValueError("虚拟设备拒绝未知端点")
        ack=struct.pack("<H",token|0x8000)+result
        return self.intercept(ep,ack) if self.intercept else ack
