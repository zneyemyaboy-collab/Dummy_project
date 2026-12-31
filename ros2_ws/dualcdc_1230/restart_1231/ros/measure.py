"""Estimate elapsed time at subscriber. Linear interpolation of minimum-roundtrip observations."""
from pathlib import Path
import bisect,sys,json,statistics
import verify_ros
def measure(name):
    root=Path(__file__).resolve().parent
    sub=json.loads((root/(name+'.json')).read_bytes())
    observations=[]
    for l in (root/(name+'_clock.jsonl')).read_text().splitlines():
        a,b,c=min(json.loads(l),key=lambda t:t[2]-t[0])
        observations.append(((a+c)/2,b-(a+c)/2,c-a))
    stamps,offsets,rtt=zip(*observations)
    def correct(t):
        i=max(1,min(len(stamps)-1,bisect.bisect(stamps,t)))
        proportion=max(0,min(1,(t-stamps[i-1])/(stamps[i]-stamps[i-1])))
        return offsets[i-1]+proportion*(offsets[i]-offsets[i-1])
    pairs=sub['pairs']
    base={p['ros_stamp_top_ns']-p['top_received_ns'] for p in pairs}
    assert len(base)==1
    bias=base.pop()
    summary={'clock_samples':len(stamps),'min_rtt_per_window_ms':verify_ros.stats([x/1e6 for x in rtt]),
        'offset_span_ms':(max(offsets)-min(offsets))/1e6}
    for cam in ('top','wrist'):
        times=sub['images']['cam_'+cam]
        rx={stamp-bias:t for stamp,size,t in times}
        transit=[(t-win-correct(win))/1e6 for win,t in rx.items()]
        endtoend=[(rx[p[cam+'_received_ns']]-p[cam+'_sent_ns']-correct(p[cam+'_sent_ns']))/1e6 for p in pairs if p[cam+'_received_ns'] in rx]
        summary[cam]=dict(windows_to_subscriber=verify_ros.stats(transit),sender_to_subscriber_paired=verify_ros.stats(endtoend),
            first_after_sync=(min(rx)>stamps[0]),last_before_sync=(max(rx)<stamps[-1]),negative_samples=sum(x<0 for x in transit),over200=sum(x>200 for x in transit))
    summary['pairs_midpoint_to_callback']=verify_ros.stats([(p['sub_received_ns']-p['mid_ns']-correct(p['mid_ns']))/1e6 for p in pairs])
    return summary
if __name__=='__main__':print(json.dumps(measure(sys.argv[1]),indent=2))