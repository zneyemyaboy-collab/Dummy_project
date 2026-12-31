"""只使用模拟端点、内存图像与管道，无 USB 导入或启动指令。"""
import base64
from dataclasses import dataclass
from io import BytesIO
import json
from pathlib import Path
import struct
import threading
import time
import unittest
from unittest.mock import patch

from dummy_studio import Dummy,StudioError
from dummy_studio.observation import (StreamCache,Observation,get_packet,actual_pose,matched_joints,
                                      image_shape,launch_command,LEASE_S)
from dummy_studio.ref_reader import (Sensor,ReadError,check_packet,SERIAL,DESC_SIZE,CRC)
from dummy_studio.watch_ref import read_sample,ObserveError
from dummy_studio.server import LocalServer
ROOT=Path(__file__).resolve().parents[1]
BASE=8800000000
JOINTS=[-2.0077,-77.6841,182.8097,1.0439,.1669,-8.5641]
IMAGE=b"\xff\xd8\xff\xc0\x00\x0b\x08\x01\xe0\x02\x80\x01\x01\x11\x00\xff\xd9"

def sample(n=2,ts=BASE,power=0,**fields):
    return {**dict(event="sample",q=JOINTS,tick=1000*n,seq=0,flags=0,enabled=False,age_ms=7,
                   rtt_ms=1.3,received_ns=ts,temperature_c=40.,state=0,fault=0,number=n,
                   power=power,dropped=0,arrived=[False]*6,at="2026-12-31T00:00:00.000-08:00",
                   temperature_at="2026-12-31T00:00:00-08:00"),**fields}

def pair(seq=5,ts=BASE,skew=2000000):
    return dict(event="pair",top=dict(seq=seq,received_ns=ts+3_000_000,sent_ns=ts,fps=30.0),
                wrist=dict(seq=seq,received_ns=ts+skew+3_000_000,sent_ns=ts+skew,fps=29.9))

def packet(meta,b1=b"",b2=b""):
    h=json.dumps(meta).encode()
    return struct.pack("<III",len(h),len(b1),len(b2))+h+b1+b2

def cache(mode="dual"):
    c=StreamCache(mode)
    c.ingest(dict(event="phase",phase="dual" if mode=="dual" else "watch"))
    c.ingest(sample(1,BASE-12000000))
    c.ingest(sample(2,BASE+22000000))
    if mode=="dual":c.ingest(pair(),IMAGE,IMAGE)
    return c

class Transport(unittest.TestCase):
    def test_allowlist(self):
        for ep in (0,1,2,3,4,6,7,8,110,205,303,304,305,306,336,337,339,341,342,343,349,350,351,352):
            allowed={1:8,2:0,3:4,343:30,349:4,350:4,351:1}
            sizes=(0,1,4,8,30,32)
            for size in sizes:
                q=struct.pack("<HHHH",120,0x8000|ep,size,CRC if ep else 1)
                if allowed.get(ep)==size:check_packet(q)
                else:
                    with self.assertRaises(ReadError):check_packet(q)
                if ep:
                    with self.assertRaises(ReadError):check_packet(q[:-2]+bytes(4)+q[-2:])
        with self.assertRaises(ReadError):check_packet(struct.pack("<HHHIH",1,0x8000,30,DESC_SIZE,1))

    @unittest.skipUnless((ROOT.parent/"K230_Dummy_USB/build/can_idle_fix_20261228/offline_descriptor.json").exists(),"本机 REF 目录缺失")
    def test_session(self):
        raw=(ROOT.parent/"K230_Dummy_USB/build/can_idle_fix_20261228/offline_descriptor.json").read_bytes()
        def exchange(p):
            check_packet(p)
            n,what,size=struct.unpack_from("<HHH",p)
            address=what&32767
            if address==0:
                offset=struct.unpack_from("<I",p,6)[0]
                value=raw[offset:offset+size]
            elif address==1:value=struct.pack("<Q",SERIAL)
            elif address==3:value=struct.pack("<f",36.4)
            else:value=bytes(size)
            return struct.pack("<H",n|0x8000)+value
        dev=Sensor(exchange,lambda x:x)
        with self.assertRaises(ReadError):dev.temperature()
        dev.verify()
        self.assertTrue(dev.verified)
        self.assertEqual(dev.temperature(),36.4)
        with self.assertRaises(ReadError):dev._read(3)
        self.assertEqual(dev.counters(),(0,0))
        self.assertEqual(len(dev.snapshot()),30)
        bad=Sensor(lambda x:bytes(33),lambda x:x)
        with self.assertRaises(ReadError):bad.verify()
        self.assertTrue(bad.broken)
        with self.assertRaises(ReadError):bad.power()
        self.assertFalse(hasattr(dev,"begin"))
        self.assertFalse(hasattr(dev,"set_standby"))

    def test_sample_policy(self):
        class Fake:
            rtt_ms=1.1
            def power(self):return 0
            def snapshot(self):return self.f
        f=Fake()
        from types import SimpleNamespace
        for change in (dict(flags=1),dict(state=2),dict(fault=1),dict(flags=0x8000),dict(q=[0]*5),dict(tick=9)):
            f.f=SimpleNamespace(**{**sample(1,tick=10),**change})
            with self.assertRaises(ObserveError):read_sample(f,0,9)
        f.f=SimpleNamespace(**sample(1,tick=10))
        with self.assertRaises(ObserveError):read_sample(f,1,9)
        with self.assertRaises(ObserveError):read_sample(f,0,9,[0]*6)
        f.rtt_ms=18
        self.assertIsNone(read_sample(f,0,9)[0])
        f.rtt_ms=1.
        self.assertEqual(read_sample(f,0,0xfffffff0)[0]["q"],JOINTS)

    def test_binary_headers(self):
        p=pair()
        self.assertEqual(get_packet(BytesIO(packet(p,IMAGE,IMAGE))),(p,IMAGE,IMAGE))
        with self.assertRaises(EOFError):get_packet(BytesIO(packet(p,IMAGE,IMAGE)[:-2]))
        with self.assertRaises(ValueError):get_packet(BytesIO(packet(p,IMAGE)))
        with self.assertRaises(ValueError):get_packet(BytesIO(struct.pack("<III",50,2**30,1)))
        with self.assertRaises(ValueError):get_packet(BytesIO(packet(sample(),IMAGE,IMAGE)))
        self.assertEqual(image_shape(IMAGE),(640,480))
        self.assertIsNone(image_shape(b"abc"))
        with self.assertRaises(ValueError):launch_command(ROOT,"wake")

class Measurements(unittest.TestCase):
    def test_unclamped(self):
        data=actual_pose(JOINTS)
        self.assertEqual(data["q"],JOINTS)
        self.assertEqual(data["limit_axes"],[2,3])
        self.assertEqual(data["start_axes"],[1,4,5,6])
        self.assertAlmostEqual(data["pose"]["gripper_center"]["xyz"][0],206.84256,4)
        self.assertAlmostEqual(data["pose"]["tcp"]["xyz"][2],141.34318,4)

    def test_clocks(self):
        c=cache()
        health=c.snapshot(True,now_ns=BASE+50000000)
        self.assertEqual(health["pair"]["skew_ms"],2)
        self.assertEqual(health["pair"]["q"],JOINTS)
        self.assertEqual(base64.b64decode(health["images"]["top"]),IMAGE)
        self.assertFalse(health["execution_allowed"])
        self.assertIsNone(health["sample"]["grip_mm"])
        self.assertIsNone(health["sample"]["motor_temp_c"][1])
        self.assertNotIn("images",c.snapshot(True,1,now_ns=BASE+50000000))
        self.assertIsNone(c.snapshot(True,now_ns=BASE+210000000)["pair"])
        self.assertIsNotNone(c.snapshot(True,now_ns=BASE+210000000)["sample"])
        stale=c.snapshot(True,now_ns=BASE+323000000)
        self.assertEqual(stale["phase"],"stale")
        self.assertIsNone(stale["sample"]);self.assertNotIn("images",stale)
        c.ingest(dict(event="released"))
        self.assertIsNone(c.pair);self.assertEqual(len(c.history),0)

    def test_pair_validation(self):
        c=cache()
        for p in [pair(5),pair(6,skew=34000000),pair(7,skew=100000000)]:
            c.ingest(p,IMAGE,IMAGE)
        c.ingest(pair(8),IMAGE,b'invalid')
        self.assertEqual(c.pairs,1)
        self.assertEqual(c.rejected,4)
        self.assertIsNone(matched_joints([sample(1,BASE-10),sample(3,BASE+1)],BASE))
        self.assertIsNone(matched_joints([sample(1,BASE-80000000),sample(2,BASE+1)],BASE))
        self.assertIsNone(matched_joints([sample(1,BASE),sample(2,BASE+15)],BASE+18))

    def test_aligned_only_uses_bracket(self):
        c=cache()
        c.ingest(pair(6,ts=BASE+37000000),IMAGE,IMAGE)
        fast=c.snapshot(True,now_ns=BASE+50000000)
        self.assertEqual(fast["pair"]["id"],2)
        self.assertIsNone(fast["pair"]["q"])
        older=c.snapshot(True,now_ns=BASE+50000000,synchronized=True)
        self.assertEqual(older["pair"]["id"],1)
        self.assertEqual(older["pair"]["q"],JOINTS)
        c.ingest(sample(3,BASE+54000000))
        matched=c.snapshot(True,now_ns=BASE+60000000,synchronized=True)
        self.assertEqual(matched["pair"]["id"],2)
        self.assertEqual(matched["pair"]["q"],JOINTS)
        for i in range(7,19):
            c.ingest(pair(i,ts=BASE+i*10_000_000),IMAGE,IMAGE)
        self.assertEqual(len(c.buffer),4)
        self.assertIsNone(c.snapshot(True,now_ns=BASE+190000000,synchronized=True)["pair"])
        c.clear()
        self.assertEqual(len(c.buffer),0)

    def test_rejections(self):
        for values in [dict(power=1),dict(flags=1),dict(rtt_ms=18),dict(state=5),dict(enabled=True),
                       dict(q=[float('nan')]*6),dict(tick=1),dict(fault=2)]:
            c=cache()
            with self.assertRaises(ValueError):
                c.ingest({**sample(3,BASE+33000000),**values})
        c=cache("ref")
        with self.assertRaises(ValueError):c.ingest(pair(),IMAGE,IMAGE)

    def test_lease(self):
        class Proc:
            def __init__(self):self.stdin=BytesIO()
        o=Observation()
        o.cache=cache();o.proc=Proc()
        o.clients={"ui":("dual",10.),"sdk":("ref",16.)}
        o._expire(10.+LEASE_S-.2);self.assertFalse(o.closing)
        o._expire(10.+LEASE_S+.01);self.assertTrue(o.closing)
        self.assertTrue(o.proc.stdin.closed);self.assertIsNone(o.cache.pair)
        with self.assertRaises(ValueError):o.poll("invalid")
        with self.assertRaises(ValueError):o.handle("wake",{})

    def test_no_hardware_in_simulation(self):
        with patch("subprocess.Popen",side_effect=AssertionError("offline")):
            o=Observation()
            for bad in ["motion","wake","camera","enable"]:
                with self.assertRaises(ValueError):o.start(bad)
            o.close()
            robot=Dummy()
            with self.assertRaises(StudioError):robot.get_state()
            watch=Dummy(mode="observe")
            with self.assertRaises(StudioError):watch.home()
            with self.assertRaises(StudioError):watch.preview()
            with self.assertRaises(ValueError):watch.get_camera("invalid")
            self.assertFalse(hasattr(watch,"enable"))

if __name__=="__main__":
    unittest.main()
