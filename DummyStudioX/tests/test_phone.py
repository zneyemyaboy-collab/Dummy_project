"""局域网伴随屏回归。所有监听仅限 127.0.0.1，不接真实设备。"""
import gzip
import json
import math
import socket
import threading
import time
import unittest
import urllib.error
import urllib.request
from contextlib import ExitStack
from unittest.mock import patch

import numpy as np
from websockets.exceptions import ConnectionClosed, InvalidStatus
from websockets.sync.client import connect

from dummy_studio.motion import ASSETS, MODEL
from dummy_studio.observation import Observation
from dummy_studio.phone import command, LOOPBACK
from dummy_studio.server import LocalServer
from test_observation import BASE, IMAGE, cache


def send(ws, **payload):
    ws.send(json.dumps(payload))


def receive(ws):
    return json.loads(ws.recv(timeout=2))


class MobileGeometry(unittest.TestCase):
    def test_matches_desktop(self):
        compact = json.loads((ASSETS/"mobile-model.json").read_text("utf8"))
        mesh = gzip.decompress((ASSETS/"mobile-arm.bin.gz").read_bytes())
        self.assertEqual(compact["bytes"],len(mesh))
        for k in ("limits","grip","joints","presets","units"):
            self.assertEqual(compact[k],MODEL[k])
        self.assertEqual(len(compact["parts"]),len(MODEL["parts"]))
        for p,a in zip(compact["parts"],MODEL["parts"]):
            for field in ("name","motion","link","side","shade"):
                self.assertEqual(p[field],a[field])
            for key in ("xyz","normal","occlusion","index"):
                self.assertEqual(0,p[key]%4)
            ids=np.frombuffer(mesh,dtype="<u2" if p["v"]<65536 else "<u4",
                              count=3*p["faces"],offset=p["index"])
            self.assertLess(ids.max(),p["v"])
            self.assertGreater(p["faces"],0)
            if "lod" in p:
                lo=p["lod"]
                self.assertLessEqual(lo["v"],p["v"])
                self.assertLess(lo["faces"],p["faces"])
                for field in ("xyz","normal","occlusion"):
                    self.assertEqual(lo[field],p[field])
                reduced=np.frombuffer(mesh,dtype="<u2" if lo["v"]<65536 else "<u4",
                                      count=3*lo["faces"],offset=lo["index"])
                self.assertLess(reduced.max(),lo["v"])
        total=sum(p["faces"] for p in compact["parts"])
        self.assertLess(sum(p.get("lod",p)["faces"] for p in compact["parts"]),total/2)
        self.assertLess((ASSETS/"mobile-arm.bin.gz").stat().st_size,3_000_000)

    def test_input_validation(self):
        for key in ("enable","execute","home","observe/start","observe/connect","lab/grasp",
                    "bench/command","ros/start","preview","request","command","stop"):
            with self.assertRaises(ValueError):
                command(dict(id=1,action=key))
        for i,v in ((-1,3),(0,True),(1,-76),(2,34),(6,61),(7,0),(3,math.nan),(1,math.inf)):
            with self.assertRaises(ValueError):
                command(dict(id=1,action="axis",i=i,value=v))
        sanitized=command(dict(id=1,action="axis",i=1,value=-75,route="ignored",enable=True))
        self.assertEqual(sanitized,dict(type="command",action="axis",id=1,i=1,value=-75))
        for name in ("   ","X"*41,"\n","p\0q"):
            with self.assertRaises(ValueError):
                command(dict(id=2,action="rename",value=name))
        self.assertEqual(command(dict(id=3,action="rename",value=" 取料 "))["value"],"取料")

    def test_mirror_is_passive_and_bounded(self):
        obs=Observation(launcher=lambda mode:self.fail("must not start an observer"))
        self.assertIsNone(obs.mirror_pair(1,1))
        obs.proc=object()
        obs.cache=cache()
        before=obs.clients.copy()
        with patch("time.perf_counter_ns",return_value=BASE+40_000_000):
            self.assertEqual(obs.mirror_pair(1,BASE+1_000_000),(BASE/1e6,1,IMAGE,IMAGE))
            self.assertIsNone(obs.mirror_pair(1,BASE+2_000_000))
            self.assertIsNone(obs.mirror_pair(0,BASE+1_000_000))
        with patch("time.perf_counter_ns",return_value=BASE+200_000_000):
            self.assertIsNone(obs.mirror_pair(1,BASE+1_000_000))
        self.assertEqual(before,obs.clients)


class PhoneProtocol(unittest.TestCase):
    def setUp(self):
        self.connections=ExitStack()
        self.addCleanup(self.connections.close)
        self.server=LocalServer(0)
        self.web=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.worker=threading.Thread(target=self.server.serve_forever,args=(.025,),daemon=True)
        self.worker.start()
        self.url=self.server.url[:-1]

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.worker.join(2)

    def api(self,action,body,origin=None):
        r=urllib.request.Request(self.server.url+"api/phone/"+action,
            data=json.dumps(body).encode(),headers={"X-Dummy-Studio":"1","Content-Type":"application/json",
                "Origin":origin or self.url})
        return json.load(self.web.open(r,timeout=5))

    def start(self,cameras=False):
        self.info=self.api("start",dict(address=LOOPBACK,cameras=cameras))
        self.base=self.info["url"][:-1]
        self.host=self.connections.enter_context(connect(self.info["socket"],origin=self.url,proxy=None,close_timeout=.5))
        send(self.host,type="auth",key=self.info["key"])
        self.assertEqual(receive(self.host)["type"],"ready")

    def participant(self,path="control",key=None,origin=None):
        ws=self.connections.enter_context(connect(self.base.replace("http://","ws://")+"/"+path,
            origin=origin or self.base,proxy=None,open_timeout=2,close_timeout=.5))
        send(ws,type="auth",key=key or self.info["invite"])
        return ws

    def denied(self,path,code,**headers):
        with self.assertRaises(urllib.error.HTTPError) as denied:
            self.web.open(urllib.request.Request(self.base+path,headers=headers),timeout=2)
        self.assertEqual(denied.exception.code,code)

    def test_no_listener_until_opt_in(self):
        self.assertIsNone(self.server.phone.room)
        self.assertTrue(self.api("show",{})["show"])
        options=self.api("options",{})
        self.assertIn(LOOPBACK,[i["address"] for i in options["interfaces"]])
        self.assertFalse(options["busy"])
        self.assertIsNone(self.server.phone.room)
        for address in ("0.0.0.0","::","8.8.8.8","localhost","198.18.0.1"):
            with self.assertRaises(urllib.error.HTTPError) as e:
                self.api("start",dict(address=address))
            self.assertEqual(e.exception.code,422)
        with self.assertRaises(urllib.error.HTTPError) as e:
            self.api("start",dict(address=LOOPBACK),"https://site.invalid")
        self.assertEqual(e.exception.code,403)
        self.assertIsNone(self.server.phone.room)
        self.assertIsNone(self.server.studio.observation.proc)

    def test_rejected_post_has_complete_response(self):
        # 保持请求头和正文分包，覆盖 Windows 上服务过早关闭连接的场景。
        with socket.create_connection((LOOPBACK,self.server.server_port),timeout=2) as sock:
            sock.sendall((f"POST /api/phone/show HTTP/1.1\r\nHost: 127.0.0.1:{self.server.server_port}\r\n"
                          "Content-Type: application/json\r\nContent-Length: 2\r\n\r\n").encode("ascii"))
            first=sock.recv(8192)
            self.assertIn(b" 403 ",first)
            sock.sendall(b"{}")
            body=first+b"".join(iter(lambda:sock.recv(8192),b""))
        self.assertIn("error",json.loads(body.split(b"\r\n\r\n",1)[1]))
        self.assertEqual(0,self.server.studio.phone_prompt)
        self.assertIsNone(self.server.phone.room)

    def test_same_origin_no_sdk_and_revocation(self):
        self.start()
        self.denied("/",403,Host="other.invalid")
        self.denied("/",403,Origin="http://other.invalid")
        for path in ("/api/observe/start","/api/phone/options","/api/plan","/api/ros/start","/api/info",
                     "/studio-sdk.py","/app.js","/model.json?key=x","/../server.py","/api/bench/start"):
            self.denied(path,404)
        for path in ("/arm.bin","/model.json"):
            self.denied(path,403)
        with self.assertRaises(InvalidStatus):
            self.participant(origin="http://other.invalid")
        with self.assertRaises(InvalidStatus):
            self.participant(path="host",key=self.info["key"])
        with self.assertRaises(InvalidStatus):
            self.participant(path="camera")
        with self.assertRaises(urllib.error.HTTPError) as e:
            self.api("stop",{"key":"bad"})
        self.assertEqual(e.exception.code,422)
        phone=self.participant(key=self.info["pin"])
        ticket=receive(phone)
        self.assertEqual(receive(self.host)["state"],"connected")
        self.assertFalse(ticket["cameras"])
        req=urllib.request.Request(self.info["url"]+"arm.bin",headers={"X-Phone-Session":ticket["session"]})
        self.assertEqual(self.web.open(req,timeout=4).read(),(ASSETS/"mobile-arm.bin.gz").read_bytes())
        self.assertTrue(self.api("stop",{"key":self.info["key"]})["closed"])
        self.assertIsNone(self.server.phone.room)
        with self.assertRaises(ConnectionClosed):
            phone.recv(timeout=2)
        with socket.socket() as probe:
            probe.settimeout(.8)
            self.assertNotEqual(probe.connect_ex((LOOPBACK,int(self.base.rsplit(":",1)[1]))),0)

    def test_one_time_pairing_resume_and_fresh_actions(self):
        self.start(True)
        phone=self.participant()
        ticket=receive(phone)
        self.assertNotEqual(ticket["session"],self.info["invite"])
        self.assertTrue(ticket["cameras"])
        self.assertEqual(receive(self.host)["state"],"connected")
        with self.assertRaises(ConnectionClosed):
            self.participant(key=ticket["session"]).recv(timeout=2)
        with self.assertRaises(ConnectionClosed):
            self.participant(path="camera",key=self.info["invite"]).recv(timeout=2)
        send(phone,type="command",action="axis",value=5,i=0,id=1,at=time.perf_counter()*1000-1200)
        self.assertEqual(receive(phone)["type"],"reject")
        send(phone,type="command",action="axis",value=12,i=0,id=2,at=time.perf_counter()*1000)
        self.assertEqual(receive(self.host)["value"],12)
        send(phone,type="command",action="axis",value=21,i=0,id=2,at=time.perf_counter()*1000)
        self.assertEqual(receive(phone)["type"],"reject")
        send(phone,type="command",action="observe/start",id=3,at=time.perf_counter()*1000)
        self.assertEqual(receive(phone)["type"],"reject")
        send(self.host,type="state",ack=2,pt={"q":[12,0,90,0,0,0]})
        self.assertEqual(receive(phone)["ack"],2)
        phone.close()
        self.assertEqual(receive(self.host)["state"],"waiting")
        for secret in (self.info["invite"],self.info["pin"]):
            with self.assertRaises(ConnectionClosed):
                self.participant(key=secret).recv(timeout=2)
        resumed=self.participant(key=ticket["session"])
        self.assertEqual(receive(resumed)["type"],"paired")
        self.assertEqual(receive(self.host)["state"],"connected")
        send(resumed,type="ping",sent=123)
        self.assertEqual(receive(resumed)["sent"],123)
        with self.assertRaises(TimeoutError):
            self.host.recv(timeout=.08)
        send(resumed,type="leave")
        self.assertEqual(receive(self.host)["state"],"left")
        self.server.phone.room.thread.join(2)
        self.assertFalse(self.server.phone.room.thread.is_alive())

    def test_pairing_code_throttled(self):
        self.start()
        for _ in range(5):
            with self.assertRaises(ConnectionClosed):
                self.participant(key="0000000").recv(timeout=2)
        with self.assertRaises(ConnectionClosed):
            self.participant(key=self.info["pin"]).recv(timeout=2)
        self.assertEqual(receive(self.participant())["type"],"paired")

    def test_busy_and_desktop_closure(self):
        self.start()
        self.assertTrue(self.api("options",{})["busy"])
        with self.assertRaises(urllib.error.HTTPError) as ex:
            self.api("start",dict(address=LOOPBACK))
        self.assertEqual(ex.exception.code,503)
        self.host.close()
        self.server.phone.room.thread.join(2)
        self.assertFalse(self.api("options",{})["busy"])

    def test_expiry(self):
        self.start()
        self.server.phone.room.deadline=time.monotonic()-.1
        self.assertEqual(receive(self.host)["type"],"expired")
        self.server.phone.room.thread.join(2)
        self.assertFalse(self.api("options",{})["busy"])


if __name__=="__main__":
    unittest.main()
