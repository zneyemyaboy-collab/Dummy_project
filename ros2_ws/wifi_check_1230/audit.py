"""Offline audit. Replay delivered metadata, never reuse an image, no hardware."""
from pathlib import Path
from collections import deque
import sys,json,statistics,math
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'K230_Dummy_USB'))
from tools.imitation.pairing import pair_latest

def audit(path):
    j=json.loads(path.read_bytes())
    assert j['error'] is None
    w=[x for x in j['records'] if x['name']=='cam_wrist']
    gaps=[(b['received_ns']-a['received_ns'])/1e6 for a,b in zip(w,w[1:])]
    latency=sorted((a['received_ns']-a['sent_ns'])/1e6 for a in w)
    hist=deque(maxlen=8)
    latest=None
    frames=[SimpleNamespace(**x) for x in j['records'] if x['name']!='joints']
    pos=0
    t0=frames[0].delivered_ns
    last=(0,0)
    available=0
    slots=j['seconds']*15
    # Mirror the 15 Hz consumer with up to 25 ms extra wait. Ignore future frames.
    for i in range(slots):
        due=t0+round(i*1e9/15)
        end=due+25_000_000
        now=due
        while now<=end:
            while pos<len(frames) and frames[pos].delivered_ns<=now:
                f=frames[pos];pos+=1
                if f.name=='cam_top':hist.append(f)
                else:latest=f
            top,wr=pair_latest(hist,latest,clocked=True,now_ns=now)
            if top and wr and top.seq>last[0] and wr.seq>last[1]:
                last=(top.seq,wr.seq)
                available+=1
                break
            if pos>=len(frames):break
            now=frames[pos].delivered_ns
    return dict(seconds=j['seconds'],wrist=len(w),fps=round(len(w)/j['seconds'],2),
        p50=round(statistics.median(latency),2),p95=round(latency[math.ceil(.95*len(w))-1],2),
        over200=sum(t>200 for t in gaps),maxgap=round(max(gaps),2),fresh=available,slots=slots,
        counters=j['counters']['cam_wrist'])
if __name__=='__main__':
    print(json.dumps({p.stem:audit(p) for p in map(Path,sys.argv[1:])},indent=2))