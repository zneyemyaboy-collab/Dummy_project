"""Local acceptance only. Decode frames in memory, persist no pixels."""
import sys,json,subprocess,time,statistics,io,math
from pathlib import Path
from collections import Counter
from PIL import Image
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src/dummy_driver'))
from dummy_driver.fusion import CameraJointFuser
def main():
    dest=Path(sys.argv[1])
    if dest.exists():raise FileExistsError(dest)
    pairer=CameraJointFuser()
    images={'cam_top':[],'cam_wrist':[]}
    samples=[]
    pairs=[]
    child=subprocess.Popen([sys.executable,'-X','utf8','-B','-u',str(root/'native_ref/live_feed.py'),
        '--live','--seconds','12','--observe-stationary-enabled'],stdout=subprocess.PIPE,stdin=subprocess.DEVNULL)
    errors=[]
    with child.stdout:
        for row in child.stdout:
            try:
                r=pairer.push_line(row.decode('utf8'))
                if r.accepted_frame:
                    f=r.accepted_frame
                    im=Image.open(io.BytesIO(f.jpeg_bytes))
                    im.load()
                    assert im.size==(640,480)
                    pix=im.convert("L").resize((20,15))
                    images[f.name].append([f.seq,f.received_ns,len(f.jpeg_bytes),round(statistics.mean(pix.tobytes()),1)])
                if r.accepted_joint:samples.append(json.loads(row))
                if r.rejected_reason:errors.append(str(r.rejected_reason))
                pairs.extend(x.to_metadata_dict() for x in r.fused_pairs)
            except Exception as e:
                errors.append(type(e).__name__)
    rc=child.wait(timeout=25)
    pairs.extend(x.to_metadata_dict() for x in pairer.flush())
    stats=pairer.get_stats()
    info=dict(rc=rc,stats=stats,errors=dict(Counter(errors)),images=images,joints=samples,pairs=pairs)
    dest.write_text(json.dumps(info,ensure_ascii=False),encoding='utf8')
    print(rc,len(samples),len(pairs),Counter(x["reason"] for x in pairs),Counter(errors),flush=True)
    for name,seq in images.items():
        print(name,len(seq),round((len(seq)-1)*1e9/(seq[-1][1]-seq[0][1]),2) if len(seq)>1 else None,flush=True)
    assert not rc and min(map(len,images.values()))>30 and len(samples)>60
    assert all(not m['execution_allowed'] for m in pairs)
    assert all(r['enabled'] and not r['fault'] and not r['state'] for r in samples)
    assert sum(m['q_deg'] is not None for m in pairs)>10
if __name__=='__main__':main()
