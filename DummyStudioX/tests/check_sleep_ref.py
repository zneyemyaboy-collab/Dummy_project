"""允许检查的 REF 快照。仅连接只读主控，不开相机，不唤醒。"""
import sys,threading,time,json,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from dummy_studio import Dummy
from dummy_studio.server import LocalServer

def main():
    s=LocalServer(0)
    task=threading.Thread(target=s.serve_forever,daemon=True)
    task.start()
    robot=Dummy(mode="observe",port=s.server_port,timeout=75)
    try:
        with robot:
            values=[]
            for i in range(8):
                data=robot.get_state()
                snap=data["sample"]
                assert not data["execution_allowed"] and data["phase"]=="sleep"
                assert snap["power"]==1 and not snap["enabled"] and snap["source"]=="ref_sleep"
                assert snap["fault"]==0 and snap["state"]==0
                values.append(snap)
                time.sleep(.16)
            assert values[0]["tick"]!=values[-1]["tick"]
            print("checked",values[-1],flush=True)
            result=robot.close()
            assert not result["connected"]
            print("release",result,flush=True)
            allowed={0,1,2,3,343,349,350,351}
            assert set(map(int,result["released"]["reads"]))<=allowed
        report=dict(first=values[0],last=values[-1],shutdown=result)
        (ROOT/"review/ref_sleep.json").write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding="utf8")
    finally:
        s.shutdown();s.server_close()
if __name__=="__main__":
    main()
