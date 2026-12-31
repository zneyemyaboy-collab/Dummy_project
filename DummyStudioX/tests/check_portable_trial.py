"""从全新便携进程通过回环 SDK 复核 C++ 固件台架、实验记录及接触重算。"""
import sys,os,json,socket,subprocess,time,hashlib,urllib.request
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from dummy_studio import Dummy,StudioError,__version__

def main():
    exe=ROOT/"dist/Dummy Studio X/Dummy Studio X.exe"
    with socket.socket() as sock:
        sock.bind(("127.0.0.1",0));port=sock.getsockname()[1]
    env={k:v for k,v in os.environ.items() if k not in ("PYTHONPATH","PYTHONHOME")}
    p=subprocess.Popen([str(exe),"--port",str(port),"--headless"],env=env,cwd=exe.parent,
        creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0),stdin=subprocess.DEVNULL)
    try:
        a=Dummy(port=port,timeout=48)
        for _ in range(72):
            if p.poll() is not None:raise RuntimeError("便携进程提前退出")
            try:info=a.info();break
            except StudioError:time.sleep(.2)
        else:raise TimeoutError("便携服务不可用")
        assert info["version"]==__version__ and info["simulation"] and not info["execution_allowed"]
        assert info["observer"] is None and info["ros"]["phase"]=="idle"
        data=dict(version=info["version"],offline=True,bytes=sum(f.stat().st_size for f in (exe.parent/"_internal").rglob("*") if f.is_file())+exe.stat().st_size)
        http=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        for f in ("app.js","app.css","sc.woff2"):
            body=http.open(f"http://127.0.0.1:{port}/"+f,timeout=10).read()
            assert body==(ROOT/"dummy_studio/static"/f).read_bytes()
            data[f]=hashlib.sha256(body).hexdigest()
        with a.bench() as b:
            d=b.inspect("detour");assert len(d["issues"])==11 and not d["ok"]
            assert b.inspect("fast",retime=True)["ok"]
            r=b.inspect("moveit")
            b.command("load");b.command("wake");b.command("enable")
            b.command("run")
            s=b.wait()
            assert s["receipt"]["status"]=="success" and s["receipt"]["confirmed"]
            data["simulated_ref"]=s["receipt"]
            print("virtual firmware",s["receipt"]["commands"],flush=True)
            b.command("disable");b.command("sleep")
        assert len(a.experiment("grasp")["cases"])==5
        data["policy_frames"]=a.experiment("policy")["n"]
        data["plane_points"]=a.experiment("plane")["n"]
        data["recovery_frames"]=len(a.experiment("recovery")["rows"])
        print("archives ok",flush=True)
        result=a.selfcheck()
        assert result["passed"]==result["count"]==10,result
        data["checks"]=result
        sample=a.simulate_grasp(x=195,y=-55,grams=42)
        data["physics"]=dict(version=sample["version"],grams=sample["grams"],metrics=sample["metrics"])
        assert not sample["replay"] and sample["metrics"]["placed"]
        other=a.simulate_grasp(x=195,y=-55,grams=42,mode="open")
        assert not other["metrics"]["placed"] and other["metrics"]["lift"]<1.
        data["control_lift_mm"]=other["metrics"]["lift"]
        assert a.info()["observer"] is None and a.info()["ros"]["phase"]=="idle"
        print(json.dumps(data["physics"]),flush=True)
        if "--with-ros" in sys.argv:
            from dummy_studio.planner import vm_info,check_vm
            vm=vm_info()
            check_vm(vm)
            assert vm.get("VMState")=="running"
            source=Dummy(port=port,engine="moveit",speed=4.,timeout=218)
            source.resting().move_j([1.5,-74.,179.,.5,-.5,.5])
            details={}
            try:
                try:
                    mode=source.connect_planner()
                except StudioError as automatic:
                    if "无权管理 VirtualBox" not in str(automatic):raise
                    details["automatic"]=str(automatic)
                    mode=source.connect_planner(existing_ubuntu=True)
                    assert mode["attached"] and not mode["owned"]
                plan=source.plan()
                with source.bench() as d:
                    report=d.inspect(plan=plan)
                    if report["retime"]:report=d.inspect(plan=plan,retime=True)
                    assert report["ok"]
                    d.command("load");d.command("wake");d.command("enable");d.command("run")
                    ack=d.wait()["receipt"]
                    assert ack["confirmed"] and ack["status"]=="success"
                    data["ros_ubuntu"]=dict(phase="ready",source=plan["source"],frames=ack["commands"],peak=ack["peak"],connection=mode,**details)
            except StudioError as e:
                data["ros_ubuntu"]=dict(phase="unavailable",reason=str(e),**details)
            finally:
                source.disconnect_planner()
                assert vm["VMStateChangeTime"]==vm_info()["VMStateChangeTime"]
            print(data["ros_ubuntu"],flush=True)
            (ROOT/"review/portable_ros.json").write_text(json.dumps(data["ros_ubuntu"],indent=2,ensure_ascii=False),encoding="utf8")
        (ROOT/"review/portable_trial.json").write_text(json.dumps(data,indent=2,ensure_ascii=False),encoding="utf8")
        if "--with-ros" in sys.argv:assert data["ros_ubuntu"]["phase"]=="ready"
    finally:
        if p.poll() is None:p.terminate()
        p.wait(timeout=20)
    with socket.socket() as sock:
        sock.settimeout(.5)
        assert sock.connect_ex(("127.0.0.1",port))!=0
    print("portable local test process ended")
    if "--window" in sys.argv:
        probe=(ROOT/"build/exe-bench.json").resolve()
        begin=time.time()
        run=subprocess.run([str(exe),"--port",str(port),"--desktop-smoke",str(probe)],
            env=env,cwd=exe.parent,timeout=110,capture_output=True)
        if run.returncode:raise RuntimeError(run.stderr.decode("utf8","replace")[-340:])
        proof=probe.with_suffix(".trial.json")
        assert probe.stat().st_mtime>=begin-1 and proof.stat().st_mtime>=begin-1
        main=json.loads(probe.read_text(encoding="utf8"))
        case=json.loads(proof.read_text(encoding="utf8"))
        assert main["ready"]=="yes" and case["checks"]==10 and case["recompute"] and "MuJoCo" in case["source"]
        assert "3.58" in case["contact"] and "隔离" in case["engine"]
        print("WebView2",case,flush=True)
if __name__=="__main__":main()
