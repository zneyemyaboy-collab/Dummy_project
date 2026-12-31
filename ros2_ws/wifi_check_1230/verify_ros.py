"""Offline ROS camera pair audit on subscriber metadata. No devices."""
from pathlib import Path
import json,math,sys
from statistics import median
def stats(v):
    v=sorted(v)
    return dict(median_ms=round(median(v),3),p95_ms=round(v[math.ceil(.95*len(v))-1],3),max_ms=round(v[-1],3))
def check(j):
    pairs=j['pairs']
    st=j['stats']
    assert not st['errors'] and len(pairs)==st['pairs'] and pairs
    out={k:st[k] for k in ['counts','pairs','errors','decoded','frame_rates']}
    for cam,rows in j['images'].items():
        assert len(rows)==st['counts'][cam]
        gaps=[(b[0]-a[0])/1e6 for a,b in zip(rows,rows[1:])]
        assert min(gaps)>0
        out[cam]=dict(gaps=stats(gaps),over200=sum(v>200 for v in gaps))
    for name in ('wrist','top'):
        assert len({p[name+'_seq'] for p in pairs})==len(pairs)
        images={row[0] for row in j['images']['cam_'+name]}
        assert all(p['ros_stamp_'+name+'_ns'] in images for p in pairs)
        transport=[(p[name+'_received_ns']-p[name+'_sent_ns'])/1e6 for p in pairs]
        assert min(transport)>=0 and max(transport)<=200
        out['cam_'+name]['paired_transport']=stats(transport)
    for p in pairs:
        assert p['pairing_basis']=='sent_ns' and not p['hardware_synced'] and not p['execution_allowed']
        assert p['mid_ns']==(p['top_sent_ns']+p['wrist_sent_ns'])//2
        assert p['skew_ns']==p['send_skew_ns']==abs(p['top_sent_ns']-p['wrist_sent_ns'])<=30_000_000
        assert p['ros_skew_ns']==p['receive_skew_ns']==abs(p['top_received_ns']-p['wrist_received_ns'])
        if p['q_deg'] is not None:
            assert p['left_joint_received_ns']<=p['mid_ns']<=p['right_joint_received_ns']
            assert p['joint_span_ns']<=80_000_000
    out['interpolated']=sum(p['q_deg'] is not None for p in pairs)
    out['send_skew']=stats([p['send_skew_ns']/1e6 for p in pairs])
    out['receive_skew']=stats([p['receive_skew_ns']/1e6 for p in pairs])
    return out
def verify(name):
    folder=Path(__file__).resolve().parent
    j=json.loads((folder/(name+'.json')).read_bytes())
    out=check(j)
    lines=(folder/(name+'_runtime.txt')).read_text('utf8').splitlines()
    host=next(json.loads(s) for s in lines if s.startswith('{"status"'))
    guest=next(json.loads(s.split('stats=',1)[1]) for s in lines if '(EOF); stats=' in s)
    assert host['status']=='ok' and not host['stop_error']
    out['windows_counts']={k:host[k+'_frames'] for k in out['counts']}
    out['windows_dropped']=host['dropped']
    out['published_counts']=guest['published_frames']
    out['relay_dropped']=guest.get('relay_dropped',0)
    out['relay_peak_extra_ms']=guest.get('relay_peak_extra_ms')
    out['host_records']=sum(out['windows_counts'].values())+host['joint_samples']
    out['records_accounted_for']=sum(guest['published_frames'].values())+guest['joints']['accepted']+out['relay_dropped']+host['dropped']
    out['published_equals_subscribed']=(out['counts']==guest['published_frames'] and guest['emitted_pairs']==out['pairs'])
    out['unaccounted']=out['host_records']-out['records_accounted_for']
    assert out['published_equals_subscribed']
    if 'relay_dropped' in guest:
        assert out['unaccounted']==0
    out['peak_stdin_queue']=guest.get('peak_stdin_queue')
    out['all_counts_match']=(out['windows_counts']==out['counts']==guest['published_frames'] and guest['emitted_pairs']==out['pairs'] and host['dropped']==0 and guest['joints']['accepted']==host['joint_samples'])
    out['windows']=host['diagnostics']
    for cam,rows in j['images'].items():
        if len(rows[0])>=3:
            # Difference between two monotonic timelines, relative to the best sample.
            # This removes a constant clock origin. It includes VM scheduling and drift.
            offsets=[r[2]-r[0] for r in rows]
            baseline=min(offsets)
            out[cam]['subscriber_extra_delay']=stats([(x-baseline)/1e6 for x in offsets])
            observed=[(b[2]-a[2])/1e6 for a,b in zip(rows,rows[1:])]
            out[cam]['subscriber_arrival_gaps']=stats(observed)
            out[cam]['subscriber_over200']=sum(x>200 for x in observed)
    return out

if __name__=='__main__':
 print(json.dumps(verify(sys.argv[1]),indent=2))
