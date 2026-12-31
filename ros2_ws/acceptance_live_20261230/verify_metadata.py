"""Validate pairing and interpolation using metadata only, without opening devices."""
from pathlib import Path
from collections import Counter
import json, math, statistics, sys
def validate(path):
    data=json.loads(Path(path).read_text(encoding='utf8'))
    pairs=data['pairs']
    assert pairs
    real=path.name.startswith("windows_")
    source={x['seq']:x for x in data.get('joints',())}
    matched=[]
    for ch in ('top','wrist'):
        seq=[p[ch+'_seq'] for p in pairs]
        assert seq==sorted(set(seq))
    for p in pairs:
        mid=p['mid_ns']
        assert p['hardware_synced'] is False and p['execution_allowed'] is False
        assert p['skew_ns']==abs(p['top_received_ns']-p['wrist_received_ns'])<=30_000_000
        assert mid==(p['top_received_ns']+p['wrist_received_ns'])//2
        if not real:
            assert p['ros_skew_ns']==p['skew_ns']
        if p['q_deg'] is None:
            assert p['reason']!='ok'
            continue
        assert len(p['q_deg'])==6 and all(map(math.isfinite,p['q_deg']))
        left,right=p['left_joint_seq'],p['right_joint_seq']
        assert 0<=right-left<=1
        tl,th=p['left_joint_received_ns'],p['right_joint_received_ns']
        assert tl<=mid<=th and th-tl<=80_000_000
        if source:
            x,y=source[left],source[right]
            assert tl==x['received_ns'] and th==y['received_ns']
            assert x['enabled']==y['enabled']==p['enabled']
            for k in [x,y]:
                assert not k['state'] and not k['fault'] and k['age_ms']+k['rtt_ms']<25
            f=(mid-tl)/(th-tl) if th!=tl else 0.
            assert max(abs(u+(v-u)*f-w) for u,v,w in zip(x['q_deg'],y['q_deg'],p['q_deg']))<1e-7
        if path.name.startswith('fixture'):
            expected=(mid-25353255029700)/20e6*.001
            assert abs(expected-p['q_deg'][0])<1e-6
        matched.append(p)
    assert len(matched)>10
    dx=sorted(p['skew_ns']/1e6 for p in pairs)
    summary=dict(pairs=len(dx),aligned=len(matched),reason=dict(Counter(p['reason'] for p in pairs)),
                 skew_p50_ms=statistics.median(dx),skew_p95_ms=dx[math.ceil(.95*len(dx))-1],
                 max_ms=max(dx),frames={k:len(v) for k,v in data['images'].items()})
    if not real:
        assert not data['stats']['errors']
    return summary

if __name__=='__main__':
    for name in sys.argv[1:]:
        print(name,json.dumps(validate(Path(name)),ensure_ascii=False))
