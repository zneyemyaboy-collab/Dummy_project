"""纯离线 Fibre 设备，用源码中相同的 Controller 响应 200 Hz 伺服节拍。"""
import ctypes as ct
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"ros2_ws/src/dummy_driver"))
from dummy_driver.checks import REST
from dummy_driver.ref_native import Device, CRC, SERIAL

HERE = Path(__file__).resolve().parent
FW = ROOT/"K230_Dummy_USB/firmware/dummy-ref-core-fw/Robot/instances"
DESC = ROOT/"K230_Dummy_USB/build/can_idle_fix_20261228/offline_descriptor.json"
CACHE = ROOT/"K230_Dummy_USB/build/ref_ros2_twin"
if (HERE/"firmware_fixture").is_dir():
    FW = HERE/"firmware_fixture"
    DESC = FW/"offline_descriptor.json"
    CACHE = HERE.parent/"build/ref_ros2_twin"
LIB = CACHE/("ref_model.dll" if os.name=="nt" else "libref_model.so")


def library():
    src = [HERE/"model.cpp", FW/"stream_controller.cpp", FW/"stream_controller.h"]
    CACHE.mkdir(parents=True,exist_ok=True)
    if not LIB.exists() or max(p.stat().st_mtime_ns for p in src)>LIB.stat().st_mtime_ns:
        cxx=shutil.which("g++")
        if not cxx:
            raise RuntimeError("离线测试需要 g++")
        options=["-static","-static-libgcc","-static-libstdc++"] if os.name=="nt" else ["-fPIC"]
        subprocess.run([cxx,"-shared","-O2","-std=c++14",*options,"-I",str(FW),
                        *map(str,src[:2]),"-o",str(LIB)],check=True)
    lib=ct.CDLL(str(LIB))
    p,u,f,i=ct.c_void_p,ct.c_uint32,ct.c_float,ct.c_int
    for name,rest,args in [
        ("create",p,[p]), ("destroy",None,[p]), ("advance",None,[p,u,u,i]),
        ("begin",i,[p,u,u,f,f]), ("submit",i,[p,u,p]), ("stop",None,[p]),
        ("count",u,[p,i]), ("snapshot",i,[p,u,p])]:
        fn=getattr(lib,"ref_"+name)
        fn.argtypes=args
        fn.restype=rest
    return lib


class Model:
    def __init__(self,q=REST,*,realtime=False):
        self.raw=DESC.read_bytes()
        self.lib=library()
        self.ptr=self.lib.ref_create((ct.c_float*6)(*q))
        self.clock=0.
        self.realtime=realtime
        self.epoch=time.perf_counter()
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
        return time.perf_counter()-self.epoch if self.realtime else self.clock

    def sleep(self,delay):
        if self.realtime:
            time.sleep(delay)
        else:
            self.clock+=delay

    def device(self):
        d=Device(self.exchange,writable=True,clock=self.now,sleep=self.sleep)
        d.verify()
        return d

    def exchange(self, packet):
        assert self.ptr
        token,field,n=struct.unpack_from("<HHH",packet)
        ep=field&0x7fff
        assert field&0x8000 and struct.unpack("<H",packet[-2:])[0]==(CRC if ep else 1)
        self.calls.append(ep)
        body=packet[6:-2]
        if not self.realtime:
            self.clock+=.0003
        t=round(self.now()*1e6)
        self.lib.ref_advance(self.ptr,t,self.age_us,int(self.freeze))
        result=b""
        if ep==0:
            start,=struct.unpack("<I",body)
            result=self.raw[start:start+n]
        elif ep==1:
            result=struct.pack("<Q",SERIAL)
        elif ep==351:
            assert not body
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
                assert len(body)==32
                self.lib.ref_submit(self.ptr,t,body)
            buf=ct.create_string_buffer(30)
            assert self.lib.ref_snapshot(self.ptr,t,buf)==30
            result=buf.raw
        else:
            raise AssertionError(f"模拟端收到未允许的端点 {ep}")
        ack=struct.pack("<H",token|0x8000)+result
        return self.intercept(ep,ack) if self.intercept else ack
