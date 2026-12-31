import json,math,statistics
from pathlib import Path
qa=Path(__file__).resolve().parent
out={}
for tag in ['windows_camera_audit','live_out']:
    stream=json.loads((qa/(tag+'.json')).read_text(encoding='utf8'))
    records=stream['pairs']
    delay=[abs(q['top_sent_ns']-q['wrist_sent_ns'])/1e6 for q in records
           if q['top_sent_ns'] is not None and q['wrist_sent_ns'] is not None]
    info={'valid_sent':len(delay),'send_p50_ms':statistics.median(delay),
          'send_p95_ms':sorted(delay)[math.ceil(.95*len(delay))-1],
          'send_max_ms':max(delay),'send_gt30':sum(v>30 for v in delay)}
    for name,rows in stream['images'].items():
        stamps=[v[1 if tag=='windows_camera_audit' else 0] for v in rows]
        gaps=[(y-x)/1e6 for x,y in zip(stamps,stamps[1:])]
        assert min(gaps)>0
        info[name]=dict(count=len(stamps),fps=(len(stamps)-1)*1e9/(stamps[-1]-stamps[0]),
                        max_gap_ms=max(gaps),gaps_over200=sum(i>200 for i in gaps))
    out[tag]=info
print(json.dumps(out,indent=2))