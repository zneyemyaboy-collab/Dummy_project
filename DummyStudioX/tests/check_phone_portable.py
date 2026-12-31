"""用独立的 Windows 便携进程完成配对，核对实际提供的资源和双向信道。"""
from __future__ import annotations
from pathlib import Path
import gzip
import json
import os
import socket
import subprocess
import sys
import time
import urllib.request
import urllib.error
from websockets.sync.client import connect

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from dummy_studio import Dummy,StudioError,__version__
from dummy_studio.phone import PUBLIC


def run():
    exe=(ROOT/"dist/Dummy Studio X/Dummy Studio X.exe" if len(sys.argv)==1 else Path(sys.argv[1])).resolve()
    with socket.socket() as probe:
        probe.bind(("127.0.0.1",0))
        port=probe.getsockname()[1]
    studio=Dummy(port=port,timeout=4)
    transport=urllib.request.build_opener(urllib.request.ProxyHandler({}))
    proc=subprocess.Popen([str(exe),"--headless","--port",str(port),"--phone"],cwd=exe.parent,
         creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0),stdin=subprocess.DEVNULL,
         env={k:v for k,v in os.environ.items() if k not in ("PYTHONHOME","PYTHONPATH")})
    try:
        limit=time.monotonic()+32
        while time.monotonic()<limit:
            if proc.poll() is not None:raise RuntimeError("便携版启动失败")
            try:
                info=studio.info()
                break
            except StudioError:time.sleep(.2)
        else:raise TimeoutError("便携版未就绪")
        assert info["version"]==__version__ and info["phone_prompt"]
        assert info["observer"] is None and info["execution_allowed"] is False
        origin="http://127.0.0.1:"+str(port)
        for _ in range(25):
            refused=urllib.request.Request(origin+"/api/phone/show",b"{}",headers={"Content-Type":"application/json"})
            try:
                transport.open(refused,timeout=3)
            except urllib.error.HTTPError as response:
                with response:
                    assert response.code==403 and "error" in json.load(response)
            else:raise AssertionError("unauthorized panel request accepted")
        assert studio.info()["phone_prompt"]==info["phone_prompt"]
        for k in ("index.html","app.js","app.css"):
            assert transport.open(origin+"/"+k,timeout=4).read()==(ROOT/"dummy_studio/static"/k).read_bytes(),k
        assert not studio._request("phone/options",{})["busy"]
        # 服务端冷启动上限为 7 秒。测试客户端需等到服务端返回结果或明确超时。
        before=time.monotonic()
        room=Dummy(port=port,timeout=12)._request("phone/start",dict(address="127.0.0.1",cameras=False))
        print("Pairing startup ms",round(1000*(time.monotonic()-before),1),flush=True)
        base=room["url"][:-1]
        for url,(name,mime) in PUBLIC.items():
            with transport.open(base+url,timeout=4) as r:
                body=r.read()
                if r.headers.get("Content-Encoding")=="gzip":body=gzip.decompress(body)
                assert body==(ROOT/"dummy_studio/static"/name).read_bytes(),name
        with connect(room["socket"],origin=origin,proxy=None) as host:
            host.send(json.dumps(dict(type="auth",key=room["key"])))
            assert json.loads(host.recv(3))["type"]=="ready"
            with connect(base.replace("http:","ws:")+"/control",origin=base,proxy=None) as phone:
                phone.send(json.dumps(dict(type="auth",key=room["invite"])))
                ticket=json.loads(phone.recv(3))
                assert ticket["type"]=="paired"
                assert json.loads(host.recv(3))["state"]=="connected"
                phone.send(json.dumps(dict(type="command",action="axis",i=0,value=4,id=1,at=ticket["now"])))
                edit=json.loads(host.recv(3))
                assert edit["action"]=="axis" and edit["value"]==4
                host.send(json.dumps(dict(type="state",ack=1)))
                assert json.loads(phone.recv(3))["ack"]==1
                for url,name in [("/model.json","mobile-model.json"),("/arm.bin","mobile-arm.bin.gz")]:
                    req=urllib.request.Request(base+url,headers={"X-Phone-Session":ticket["session"]})
                    payload=transport.open(req,timeout=6).read()
                    assert (gzip.decompress(payload) if name.endswith("json") else payload)==(ROOT/"dummy_studio/assets"/name).read_bytes()
        assert studio._request("phone/stop",dict(key=room["key"]))["closed"]
        assert studio.info()["observer"] is None
        print("PASS",__version__,"Windows portable: HTTP rejection, desktop, mobile assets, fonts, pairing, edit echo, release")
    finally:
        if proc.poll() is None:proc.terminate()
        proc.wait(timeout=15)


if __name__=="__main__":run()
