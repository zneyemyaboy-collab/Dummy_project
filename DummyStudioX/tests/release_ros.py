"""从 Windows 成品请求真实的 ROS 2 仿真规划，仅读取轨迹。运行会按需启动现有虚拟机。"""
from pathlib import Path
import sys,json,os,subprocess,threading,time,socket,math,urllib.request
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from dummy_studio import Dummy,StudioError
from dummy_studio.planner import vm_info
from dummy_studio.motion import pose

PORT=18797
A=[0,-22,98,-15,63,68]
B=[-30,-20,108,-5,66,52]
C=[16,-14,109,8,70,75]

def check_request(r,req):
    start=time.monotonic()
    data=r._request("plan",req)
    assert data["source"]==req["engine"]
    rows=data["rows"]
    dev=max(abs(x-y) for x,y in zip(rows[-1][1:7],req['points'][-1]['q']))
    assert dev<.025 and rows[0][0]==0
    assert len(rows)==len(set(a[0] for a in rows))
    return dict(engine=data["source"],elapsed=round(time.monotonic()-start,3),samples=len(rows),checked=data["checked"],
                marks=data["marks"],start=rows[0],goal=rows[-1],goal_error_deg=dev,
                z_minmax=[min(pose(v[1:7])['xyz'][2] for v in rows),max(pose(v[1:7])['xyz'][2] for v in rows)]),data

def run():
    exe=ROOT/"dist/Dummy Studio X/Dummy Studio X.exe"
    path=ROOT/"review/cross_platform.json"
    local_python="--desktop" in sys.argv
    r=Dummy(port=PORT,timeout=460)
    report=dict(initial=vm_info()["VMState"],launcher="Python window" if local_python else "portable",cases=[])
    def save():
        path.write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf8")
    with socket.socket() as s:
        s.settimeout(.3)
        if s.connect_ex(("127.0.0.1",PORT))==0:raise RuntimeError("测试端口已占用")
    cmd=([str(Path(sys.executable).with_name("pythonw.exe")),"-B","-m","dummy_studio"] if local_python else [str(exe)])
    p=subprocess.Popen([*cmd,"--port",str(PORT),"--headless"],cwd=ROOT if local_python else exe.parent,creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0))
    connected=False
    try:
        for _ in range(35):
            if p.poll() is not None:raise RuntimeError("Windows 成品进程已退出")
            try:
                info=Dummy(port=PORT,timeout=1).info()
                if info["app"]=="Dummy Studio X" and info["ros"]["phase"]=="idle" and info["simulation"]:
                    connected=True
                    break
            except StudioError:time.sleep(.4)
        assert connected
        print("Windows release online",flush=True)
        sample=Dummy(port=PORT,speed=15)
        for q in [A,B,C,A]:
            sample.move_j(q)
        sample.add_box([200,140,30],[60,60,60])
        initial=sample.snapshot()
        local,_=check_request(r,initial)
        report["cases"].append(local)
        blocked=json.loads((ROOT/"examples/绕障对照.json").read_text(encoding="utf8"))["program"]
        try:
            check_request(r,blocked)
            raise AssertionError("局部插值未拦住障碍物")
        except StudioError as e:
            assert "重叠" in str(e)
            report["collision_check"]=str(e)
        print("local",local["checked"],report["collision_check"],flush=True)
        save()
        start=time.monotonic()
        report["status"]=r._request("ros/start",{})
        if report["status"]["owned"]:
            v=vm_info()
            (ROOT/"build/vm-release-session.json").write_text(json.dumps([v["UUID"],v["VMStateChangeTime"]]),encoding="utf8")
        report["cold_start_s"]=round(time.monotonic()-start,3)
        print("ROS",report["status"],report["cold_start_s"],flush=True)
        assert report["status"]["phase"]=="ready"
        save()
        for req,name in [(initial,"demo"),(blocked,"detour")]:
            job=dict(req,engine="moveit")
            info,plan=check_request(r,job)
            print(name,info,flush=True)
            report["cases"].append(info)
            (ROOT/("review/"+name+"_trajectory.json")).write_text(json.dumps(dict(request=job,result=plan),ensure_ascii=False),encoding="utf8")
            save()
    finally:
        if connected:
            try: print("release",r._request("ros/stop",{"release":"--keep-vm" not in sys.argv}),flush=True)
            except Exception as e: print("disconnect error",e)
        if p.poll() is None:
            p.terminate()
        p.wait(timeout=15)
        save()

if __name__=="__main__":
    run()
