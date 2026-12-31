"""Compare real timing, using placeholder JPEG bytes only. No hardware access."""
from pathlib import Path
import json,statistics,sys,base64,math
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/dummy_driver'))
from dummy_driver.fusion import CameraJointFuser
def compare(p):
 j=json.loads(p.read_bytes())
 results={}
 for mode in ('received','sent'):
    f=CameraJointFuser(pair_basis=mode)
    pairs=[]
    for rec in j['records']:
        m={k:v for k,v in rec.items() if k not in ['size','luma','delivered_ns']}
        if m['name']!='joints':
            m['jpeg_b64']=base64.b64encode(b'\xff\xd8\xff\xe0\x00\x10JFIF\x00\xff\xd9').decode()
        pairs.extend(f.push_dict(m).fused_pairs)
    pairs.extend(f.flush())
    skews=[];used=set()
    for z in pairs:
        top,wrist=z.pair.cam_top,z.pair.cam_wrist
        gap=abs(top.sent_ns-wrist.sent_ns)/1e6
        skews.append(gap)
        assert not z.execution_allowed
        for frame in (top,wrist):
            key=(frame.name,frame.seq)
            assert key not in used
            used.add(key)
        if mode=='sent':
            assert z.mid_ns==(top.sent_ns+wrist.sent_ns)//2 and gap<=30
            assert z.pair.receive_skew_ns==abs(top.received_ns-wrist.received_ns)
    results[mode]=dict(n=len(skews),joint_ok=sum(x.q_deg is not None for x in pairs),median_ms=round(statistics.median(skews),3),p95_ms=round(sorted(skews)[math.ceil(len(skews)*.95)-1],3),max_ms=round(max(skews),3),over30=sum(v>30 for v in skews))
 return results
if __name__=='__main__':
 print(json.dumps({p.stem:compare(p) for p in map(Path,sys.argv[1:])},indent=1))