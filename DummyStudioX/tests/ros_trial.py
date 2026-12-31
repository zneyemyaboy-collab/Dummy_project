"""Windows -> 已在运行的 Ubuntu -> MoveIt plan_only -> Windows 内存 REF 模型。"""
from pathlib import Path
import time,sys,threading,json
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from dummy_studio.planner import Planner,vm_info,check_vm
from dummy_studio import Dummy,StudioError
from dummy_studio.server import LocalServer

def check():
    before=vm_info()
    check_vm(before)
    if before.get("VMState")!="running":raise RuntimeError("请只在已准备的本地 Ubuntu 规划会话中复核")
    service=LocalServer(0);events=[]
    def reject(*args,**kw):
        events.append(1)
        raise AssertionError("USB disabled in ROS QA")
    service.studio.observation._launch=reject
    worker=threading.Thread(target=service.serve_forever,daemon=True)
    worker.start()
    start=time.monotonic()
    data=dict(mode="plan_only",domain=83,execution_allowed=False)
    try:
        a=Dummy(port=service.server_port,engine="moveit",speed=4.,timeout=260)
        ready=a._request("ros/start",{})
        assert ready["phase"]=="ready" and not ready["owned"]
        data["ready_s"]=round(time.monotonic()-start,2)
        print("Windows -> Ubuntu ready",data["ready_s"],flush=True)
        a.resting().move_j([1.5,-74.,179.,.5,-.5,.5])
        plan=a.plan()
        assert plan["source"]=="moveit"
        with a.bench() as b:
            pre=b.inspect(plan=plan)
            data["raw"]={k:v for k,v in pre.items() if k not in ("boxes","rows","axes")}
            if pre["retime"]:pre=b.inspect(plan=plan,retime=True)
            assert pre["ok"],pre["issues"]
            data["after"]={k:pre[k] for k in ("checked","count","travel","scale","speed","accel","duration","id")}
            print("virtual preflight",data["after"],flush=True)
            b.command("load");b.command("wake");b.command("enable")
            b.command("run")
            state=b.wait()
            assert state["receipt"]["status"]=="success" and state["receipt"]["confirmed"]
            b.command("disable");b.command("sleep")
            data["firmware"]=state["receipt"]
            print("virtual controller",state["receipt"]["commands"],state["receipt"]["peak"],flush=True)
            data["ui_recording"]=dict(request=a.snapshot(),result=plan)
        a.clear()
        a.speed=15.
        a.move_j([0,-22,98,0,60,0]).move_j([-30,-20,108,0,58,0]).move_j([16,-22,108,0,65,0]).move_j([0,-22,98,0,60,0])
        a.add_box([220,180,32],[58,58,64])
        long=a.plan()
        assert long["source"]=="moveit"
        with a.bench() as b:
            large=b.inspect(plan=long)
            assert not large["ok"] and large["retime"] is None
            data["large"]=dict(travel=large["travel"],first=large["first"],checked=large["checked"],
                            groups=len(large["issues"]),accepted=large["ok"],count=large["count"])
            try:b.command("load")
            except StudioError:pass
            else:raise AssertionError("large route should be blocked")
            assert b.status()["phase"]=="sleep"
        assert a.info()["observer"] is None and not a.info()["execution_allowed"] and not events
        print("large motion rejected",data["large"],flush=True)
    finally:
        service.shutdown();service.server_close();worker.join(timeout=2)
    assert service.studio.planner.proc is None
    after=vm_info()
    assert all(before[k]==after[k] for k in ("VMStateChangeTime","UUID","VMState"))
    data["closed"]=True
    (ROOT/"review/ros_trial.json").write_text(json.dumps(data,indent=2,ensure_ascii=False),encoding="utf8")
    # 只输出可导入示教工作台的仿真工程，不生成任何硬件会话文件。
    rec=data["ui_recording"]
    (ROOT/"examples/MoveIt六轴小行程.json").write_text(json.dumps(dict(version=1,program=rec["request"],
        recording=rec["result"]),ensure_ascii=False,indent=2),encoding="utf8")

if __name__=="__main__":check()
