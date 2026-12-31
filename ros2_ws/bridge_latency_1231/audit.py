"""Cross-check delivered observations, counters, and clock coverage offline."""
import bisect
import json
from pathlib import Path
import sys
import measure
from verify_ros import verify, stats

ROOT = Path(__file__).resolve().parent


def audit(tag):
    assert tag.isalnum()
    summary = verify(tag)
    timing = measure.measure(tag)
    assert summary['unaccounted'] == 0
    data = json.loads((ROOT / (tag + '.json')).read_bytes())
    lines = (ROOT / (tag + '_runtime.txt')).read_text('utf-8').splitlines()
    guest = next(json.loads(s.split('stats=',1)[1]) for s in lines if '(EOF); stats=' in s)
    assert guest['wire_format'] == 'binary'
    assert not (guest['bad_json'] or guest['unknown_stream'] or guest['pending_pairs'])
    assert guest['paired_before_publish_guard'] == guest['stale_pairs'] + summary['pairs']
    assert guest['interpolated_pairs'] == summary['interpolated']
    assert guest['uninterpolated_pairs'] == sum(guest['uninterpolated_reasons'].values())
    assert guest['uninterpolated_pairs'] + guest['interpolated_pairs'] == summary['pairs']
    for cam, rows in data['images'].items():
        assert summary['decoded'][cam] == (len(rows)+14)//15
        assert all(b[2]>=a[2] for a,b in zip(rows,rows[1:]))
    for k in ('top','wrist'):
        assert timing[k]['first_after_sync'] and timing[k]['last_before_sync']
        assert not timing[k]['negative_samples']
    pairs = data['pairs']
    assert all(b['pair_index']>a['pair_index'] for a,b in zip(pairs,pairs[1:]))
    assert all(not p['exposure_time_available'] and not p['execution_allowed'] for p in pairs)
    assert all(p['enabled'] is False for p in pairs if p['q_deg'] is not None)
    early = [p for p in pairs if p['committed_early']]
    assert len(early)==guest['early_pairs']
    assert all(p['pairing_mode']=='software_sent_time_nearest_available' and
               0 < p['wrist_sent_ns']-p['top_sent_ns'] <= 14_000_000 for p in early)
    # Independent retrospective check using all available top timestamps.
    # When there are unmatched images we can only audit the paired subset.
    top_times = sorted(p['top_sent_ns'] for p in pairs)
    closer = []
    for p in early:
        idx = bisect.bisect_right(top_times,p['wrist_sent_ns'])
        if idx < len(top_times) and top_times[idx]-p['wrist_sent_ns'] < p['send_skew_ns']:
            closer.append(p['pair_index'])
    summary['closer_later_top_in_known_pairs'] = len(closer)
    summary['top_all_paired'] = len(top_times) == summary['counts']['cam_top']
    assert len(closer) == 0
    samples = [min(json.loads(ln),key=lambda t:t[2]-t[0])
               for ln in (ROOT / (tag + '_clock.jsonl')).read_text().splitlines()]
    stamps, offsets = zip(*[((a+c)/2,b-(a+c)/2) for a,b,c in samples])
    def elapsed(p):
        t = p['mid_ns']
        i = max(1,min(len(stamps)-1,bisect.bisect(stamps,t)))
        k = max(0,min(1,(t-stamps[i-1])/(stamps[i]-stamps[i-1])))
        offset = offsets[i-1] + k*(offsets[i]-offsets[i-1])
        return (p['sub_received_ns']-t-offset)/1e6
    delays = [elapsed(p) for p in pairs]
    assert stats(delays) == timing['pairs_midpoint_to_callback'] and min(delays)>0
    timing['pair_detail'] = dict(first_ms=round(delays[0],3), last_ms=round(delays[-1],3),
                                 peak_index=delays.index(max(delays)),
                                 count_over_200ms=sum(t>200 for t in delays),
                                 count_over_1000ms=sum(t>1000 for t in delays),
                                 gap=stats([(b['sub_received_ns']-a['sub_received_ns'])/1e6
                                            for a,b in zip(pairs,pairs[1:])]))
    if 'warm_ms' in data:
        timing['warm_ms'] = data['warm_ms']
        timing['decode_ms'] = {k:stats(v) for k,v in data['decode_ms'].items()}
    summary.update({k:guest[k] for k in ('early_pairs','stale_pairs','uninterpolated_reasons','wire_format')})
    for key,out in (('summary',summary),('time',timing)):
        (ROOT/(tag+'_'+key+'.json')).write_text(json.dumps(out,indent=2),encoding='utf-8')
    print(tag, summary['counts'], summary['pairs'], summary['interpolated'], 'early',len(early),
          'drops host,relay,late', summary['windows_dropped'],summary['relay_dropped'],guest['stale_pairs'],
          'skew', summary['send_skew'])
    print([timing[k]['sender_to_subscriber_paired'] for k in ('top','wrist')],
          timing['pairs_midpoint_to_callback'], timing['pair_detail'])
    if 'warm_ms' in timing:
        print('warmup',timing['warm_ms'],'decode',timing['decode_ms'])
    return summary, timing


if __name__ == '__main__':
    for tag in sys.argv[1:]:
        audit(tag)
