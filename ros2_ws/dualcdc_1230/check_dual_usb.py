"""Direct dual USB smoke/soak test. Uses the live observation entry, never saves pixels."""
import sys, io, json, time, base64, statistics, math, argparse
from pathlib import Path
from PIL import Image
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"native_ref"))
import live_feed
live_feed.ensure_project_paths()
from dummy_driver.fusion import CameraJointFuser

def metrics(items):
    v=sorted(items)
    if not v:return {}
    return {k:round(x,3) for k,x in zip(('p50','p95','max'),(statistics.median(v),v[math.ceil(.95*len(v))-1],v[-1]))}

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("path",type=Path)
    parser.add_argument("--seconds",type=int,choices=range(5,61),required=True)
    args=parser.parse_args()
    if args.path.exists():raise FileExistsError(args.path)
    records=[];pairs=[];errors=[]
    fuser=CameraJointFuser(pair_basis='sent')
    class Output:
        def write(self,line):
            msg=json.loads(line)
            result=fuser.push_dict(msg)
            pairs.extend(result.fused_pairs)
            if msg['name']!='joints':
                payload=base64.b64decode(msg.pop('jpeg_b64'),validate=True)
                msg['size']=len(payload)
                try:
                    img=Image.open(io.BytesIO(payload))
                    assert img.format=='JPEG' and img.size==(640,480)
                    img.draft('L',(80,60))
                    img.load()
                    msg['luma']=round(statistics.mean(img.convert('L').tobytes()),2)
                except Exception:
                    errors.append((msg['name'],msg['seq']))
            msg['delivered_ns']=time.perf_counter_ns()
            records.append(msg)
        def flush(self):pass
    err=io.StringIO()
    stats=live_feed.run_live_feed(seconds=args.seconds,wrist_transport="usb",stdout=Output(),stderr=err)
    pairs.extend(fuser.flush())
    status=json.loads(err.getvalue().strip().splitlines()[-1])
    summary={'host':status,'seconds':args.seconds,'decode_errors':len(errors),'pairs':len(pairs),'joint_ok':sum(z.q_deg is not None for z in pairs)}
    for key in ['cam_top','cam_wrist','joints']:
        data=[r for r in records if r['name']==key]
        gaps=[(y['received_ns']-x['received_ns'])/1e6 for x,y in zip(data,data[1:])]
        summary[key]=dict(count=len(data),fps=round(len(data)/args.seconds,3),gaps_ms=metrics(gaps),over200=sum(g>200 for g in gaps))
    summary['send_skew_ms']=metrics(z.pair.skew_ns/1e6 for z in pairs)
    args.path.write_text(json.dumps(dict(summary=summary,records=records,errors=errors),separators=(',',':')),encoding="utf8")
    print(json.dumps(summary,ensure_ascii=False))
    assert not stats.error and not stats.stop_error and not errors and not stats.dropped and pairs
    assert all(not z.execution_allowed and z.pair.skew_ns<=30_000_000 for z in pairs)
    assert all(not r['enabled'] and r['state']==0 and r['fault']==0 for r in records if r['name']=='joints')
    assert all(len({getattr(z.pair,key).seq for z in pairs})==len(pairs) for key in ('cam_top','cam_wrist'))
if __name__=='__main__':main()
