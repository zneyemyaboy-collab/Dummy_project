"""用现有 USB 时序重放双镜头与关节的同步选择。时戳来自实测，不读取照片或设备。"""
from pathlib import Path
from collections import deque
from types import SimpleNamespace
import json,sys,math,statistics

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT.parent/"K230_Dummy_USB"),str(ROOT/"tests")]
from dummy_studio.observation import StreamCache
from test_observation import IMAGE,sample
from tools.imitation.pairing import pair_latest

def simulate(records):
    cache=StreamCache("dual")
    cache.ingest(dict(event="phase",phase="dual"))
    history=deque(maxlen=30)
    latest=None
    prev=None
    count=0
    statuses=dict(immediate={},synchronized={})
    frames=sorted(records,key=lambda x:x["received_ns"])
    start=frames[0]["received_ns"]
    end=frames[-1]["received_ns"]
    events=[(x['received_ns'],x) for x in frames]+[(t,None) for t in range(start,end,55_000_000)]
    for now,rec in sorted(events,key=lambda x:x[0]):
        if rec is None:
            for key,sets in statuses.items():
                snap=cache.snapshot(now_ns=now,synchronized=key=="synchronized")
                p=snap["pair"]
                if p:
                    ensure=p['q'] is not None
                    if key=='synchronized':assert ensure
                    sets[p['id']]=(ensure,p['age_ms'])
            continue
        if rec['name']=="joints":
            count+=1
            cache.ingest(sample(rec['seq'],now,tick=count*33000,age_ms=rec['age_ms'],q=rec['q_deg'],
                                rtt_ms=rec["rtt_ms"],enabled=rec["enabled"],state=rec["state"],fault=rec["fault"]))
            continue
        if rec["name"]=="cam_top":history.append(SimpleNamespace(**rec))
        else:latest=SimpleNamespace(**rec)
        a,b=pair_latest(history,latest,now_ns=now)
        if not a or not b:continue
        if prev and (a.seq<=prev[0] or b.seq<=prev[1]):continue
        prev=(a.seq,b.seq)
        def metadata(f):return dict(seq=f.seq,sent_ns=f.sent_ns,received_ns=f.received_ns,fps=0.)
        cache.ingest(dict(event="pair",top=metadata(a),wrist=metadata(b)),IMAGE,IMAGE)
    out=dict(source="ros2_ws/dualcdc_1230/restart_1231/second.json",kind="offline timing only",
             raw_records=len(records),poll_ms=55,received_joints=count,matched=cache.pairs)
    for name,v in statuses.items():
        vals=list(v.values())
        age=sorted(x[1] for x in vals)
        out[name]=dict(unique=len(vals),has_pose=sum(x[0] for x in vals),p50_ms=statistics.median(age),
            p95_ms=age[math.ceil(.95*len(vals))-1],max_ms=max(age))
    assert out["synchronized"]["unique"]==out["synchronized"]["has_pose"]>900
    assert out["synchronized"]["max_ms"]<=200
    return out

if __name__=="__main__":
    path=ROOT.parent/"ros2_ws/dualcdc_1230/restart_1231/second.json"
    result=simulate(json.loads(path.read_text("utf-8"))["records"])
    print(result)
    (ROOT/"review/observation_timing.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
