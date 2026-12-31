"""在配置好的 Ubuntu 工作区验证规划和退出。不会访问串口或使能驱动。"""
from pathlib import Path
import json,os,sys,time,threading
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from dummy_studio.motion import task
from dummy_studio.planner import Planner

def verify():
    p=Planner()
    def observe():
        prev=None
        while not finished.wait(1.):
            if p.phase!=prev:
                print("phase",p.status(),flush=True)
                prev=p.phase
                if p.started_vm:
                    (ROOT/"build/vm_session.json").write_text(json.dumps(p.started_vm),encoding="utf8")
    finished=threading.Event()
    threading.Thread(target=observe,daemon=True).start()
    started=time.monotonic()
    try:
        print(p.start(),flush=True)
        data={"backend":p.status()["backend"],"domain":83,"startup_s":round(time.monotonic()-started,2),"plans":[]}
        print("ready after",data["startup_s"],flush=True)
        for i,pts in enumerate([[[0,-75,180,0,0,0],[1.5,-74,179,.5,-.5,.5]],
            [[0,-22,98,0,60,0],[-30,-20,108,0,58,0],[16,-22,108,0,65,0],[0,-22,98,0,60,0]]]):
            req=task(dict(engine="moveit",points=[dict(q=q) for q in pts],speed=15,
                          boxes=[] if not i else [dict(center=[220,180,32],size=[58,58,64])]))
            result=p.plan(req)
            assert result["source"]=="moveit"
            prop={"points":pts,"obstacles":req['boxes'],"marks":result["marks"],"samples":len(result["rows"]),
                  "checked":result["checked"],"start":result["rows"][0],"end":result["rows"][-1]}
            data["plans"].append(prop)
            print(json.dumps(prop),flush=True)
        (ROOT/"review/ros_planning.json").write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
    finally:
        p.close()
        finished.set()
        print("stopped", p.status(), list(p.log),flush=True)
if __name__=="__main__":
    verify()
