"""用本地 MuJoCo 引擎检查界面允许的位置、负载与负对照，不使用录制的位姿作为实验结果。"""
from pathlib import Path
import itertools,json,os,sys
os.environ.update(OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1")
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import numpy as np
from dummy_studio.physics import experiment
from dummy_studio.motion import LIMITS

def run():
    data=[];problems=[]
    samples=[(*v,"grip") for v in itertools.product([158,195,230],[-92,-55,-20],[20,120])]
    samples+= [(195,-55,35,"grip"),(195,-55,35,"slip"),(195,-55,35,"open"),(230,-92,120,"slip"),(230,-92,120,"open")]
    for x,y,g,how in samples:
        opts=dict(x=x,y=y,grams=g,mode=how)
        try:
            result=experiment(opts)
            m=result["metrics"]
            arr=np.asarray(result.pop("rows"))
            limits=bool(np.all((arr[:,7:13]>=LIMITS[:,0]) & (arr[:,7:13]<=LIMITS[:,1])))
            data.append(dict(**opts,lift_goal=result["lift_goal"],limits=limits,vision_mm=result["vision"]["error"],**m))
            print(x,y,g,how,result["lift_goal"],m["placed"],m["error"],m["unexpected"],flush=True)
            if not limits or m["unexpected"] or m["placed"]!=(how=="grip"):problems.append(opts)
        except Exception as e:
            print(opts,str(e),flush=True)
            problems.append(dict(**opts,error=str(e)))
    (ROOT/"review/physics_grid.json").write_text(json.dumps(dict(samples=data,issues=problems),ensure_ascii=False,indent=2),encoding="utf-8")
    assert not problems,problems
    print(len(data),"checks passed",flush=True)
if __name__=="__main__":run()
