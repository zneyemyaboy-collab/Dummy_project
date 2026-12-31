"""Aggregate synthetic timing. No camera/robot or network access."""
from pathlib import Path
from verify_ros import stats
import json,sys,bisect,statistics
base=Path(__file__).resolve().parent
def load(tag):
    def data(ext):return json.loads((base/(tag+ext)).read_bytes())
    traces=data('_traces.json')
    writes=data('_writes.json')
    rec=data('.json')
    clk=[min(json.loads(l),key=lambda row:row[2]-row[0]) for l in (base/(tag+'_clock.jsonl')).read_text().splitlines()]
    stamps=[(a+c)/2 for a,b,c in clk]
    offsets=[b-(a+c)/2 for a,b,c in clk]
    def correct(t):
        i=max(1,min(len(stamps)-1,bisect.bisect(stamps,t)))
        return offsets[i-1]+(offsets[i]-offsets[i-1])*max(0,min(1,(t-stamps[i-1])/(stamps[i]-stamps[i-1])))
    bias=rec['pairs'][0]['ros_stamp_top_ns']-rec['pairs'][0]['top_received_ns']
    arr={name:{stamp-bias:mono for stamp,_,mono in rows} for name,rows in rec['images'].items()}
    arr['pair']={r['mid_ns']:r['sub_received_ns'] for r in rec['pairs']}
    report={'tag':tag,'counts':rec['stats']['counts'],'attempted':len(writes)//3,'clock_ms':stats([(c-a)/1e6 for a,b,c in clk]),'write_ms':stats([(b-a)/1e6 for _,_,_,a,b in writes])}
    for k in arr:
        v=[((entry-t-correct(t))/1e6,(pre-entry)/1e6,(post-pre)/1e6,(arr[k][t]-post)/1e6,(arr[k][t]-t-correct(t))/1e6)for name,seq,t,entry,pre,post in traces if k==name and t in arr[k]]
        report[k]=dict(zip(('to_handle','parse_and_match','publish','to_callback','total'),map(stats,zip(*v))))
        report[k].update(n=len(v),first_ms=round(v[0][-1],3),last_ms=round(v[-1][-1],3),steady=stats([x[-1] for x in v[30:-30]]))
    return report
if __name__=='__main__':
    summary=load(sys.argv[1])
    (base/(sys.argv[1]+'_profile.json')).write_text(json.dumps(summary,indent=1))
    print(summary)
