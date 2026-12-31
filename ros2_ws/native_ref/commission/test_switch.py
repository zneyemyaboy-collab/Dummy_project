"""Offline only: exercise gating, uncertain ACK and the exact reviewed path."""
from pathlib import Path
import sys, json, copy, struct
import pytest
HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE),str(HERE.parent)]
from twin import Model
from dummy_driver.ref_native import Device,RefError,EnableGate
from dummy_driver.ref_switch import transition_once
from dummy_driver.ref_motion import run
from dummy_driver.checks import REST
from j1_plan import approved


def test_j1_profile():
    p=approved()
    assert p.positions[0]==p.positions[-1]==REST
    assert all(q[1:]==REST[1:] and 0<=q[0]<=1 for q in p.positions)
    assert max(q[0] for q in p.positions)==1
    model=Model()
    try:
        rows=[]
        r=run(model.device(),p,lambda i,t,s,q:rows.append(s.q))
        assert r["stream_idle"]
        assert .985<=max(q[0] for q in rows)<=1.01 and abs(rows[-1][0])<.01
    finally:model.close()


@pytest.mark.parametrize('on',[True,False])
def test_order(on):
    g=EnableGate(on)
    with pytest.raises(RefError):g.check(303,b'',0)
    with pytest.raises(RefError):g.check(304,bytes([not on]),0)
    g.check(304,bytes([on]),0)
    with pytest.raises(RefError):g.check(304,bytes([on]),0)
    g.check(303,b'',0)
    with pytest.raises(RefError):g.check(303,b'',0)


@pytest.mark.parametrize('case',['enable','disable','target','stale','drift','noapproval','disconnected','noack','lostparam','wrongmode','commandmix'])
def test_transition(case):
    proof=json.loads((HERE/'pre_usb.json').read_text())
    enable=case!='disable'
    if not enable:
        for r in proof:r.update(enabled=1,actual=REST)
    if case=='target':proof[-1]['target'][0]=5
    if case=='wrongmode':proof[-1]['mode']=5
    if case=='drift':proof[0]['actual'][1]+=1
    if case=='stale':proof[-1]['diag'][1][3]=25000
    q0=proof[-1]['actual']
    model=Model()
    writes=[]
    def exchange(p):
        seq,ep=struct.unpack_from("<HH",p)
        ep&=32767
        if ep in (303,304):
            writes.append((ep,p[6:-2]))
            if (case=='noack' and ep==303) or (case=='lostparam' and ep==304):return b''
            return struct.pack("<H",seq|32768)
        if ep==343:
            enabled=enable if len(writes)==2 else not enable
            q=REST if enabled else q0
            flags=32257 if enabled else 0
            if case=='disconnected':raise OSError('offline')
            body=struct.pack("<IHH",round(model.now()*1e6),0,flags)
            return struct.pack("<H",seq|32768)+body+b''.join(round(v*1e4).to_bytes(3,'little',signed=True) for v in q)+bytes([8,0,0,0])
        return model.exchange(p)
    try:
        if case=='commandmix':
            with pytest.raises(RefError):Device(exchange,writable=True,transition=enable)
            return
        dev=Device(exchange,clock=model.now,sleep=model.sleep,transition=enable)
        dev.verify()
        def go():return transition_once(dev,enable,proof,confirmed=case!='noapproval',log={})
        if case in ('enable','disable'):
            assert bool(go().flags&1)==enable
            with pytest.raises(RefError):go()
            assert writes==[(304,bytes([enable])),(303,b'')]
        else:
            with pytest.raises((OSError,RefError)):go()
            assert len(writes)=={'lostparam':1,'noack':2}.get(case,0)
    finally:model.close()

def test_edge_measurements():
    from dummy_driver.checks import Frame,in_range
    from dummy_driver.ref_motion import checked_position
    from dummy_driver.ref_native import pack_position
    p=approved()
    for j3 in [180.0004,179.9996,180.0005,180.001,182.68]:
        s=Frame(100,0,32257,0,0,2,(0.,-75.,j3,0.,0.,0.))
        check=checked_position(s,p)
        assert in_range(check)==(j3 in (180.0004,179.9996))
        assert s.q[2]==j3
        if j3>180.:
            with pytest.raises(ValueError):pack_position(1,s.q)
    from dataclasses import replace
    moving=replace(p,positions=(*p.positions[:-1],(0.,-75.,179.99,0.,0.,0.)))
    s=Frame(100,0,32257,0,0,2,(0.,-75.,180.0004,0.,0.,0.))
    assert not in_range(checked_position(s,moving))
    for flag in [0,1,3]:
        assert not in_range(checked_position(replace(s,flags=flag),p))
    assert not in_range(checked_position(replace(s,q=(0.,-75.0004,180.0004,0.,0.,0.)),p))

def test_stream_entry_replay():
    from dummy_driver.ref_motion import checked_position, VMAX, AMAX, START_TOL
    from dummy_driver.checks import validate_points,Frame
    rows=json.loads((HERE/'stream-entry.json').read_text())
    p=approved()
    for raw in rows:
        s=Frame(**raw)
        validate_points(p.times,p.positions,checked_position(s,p),START_TOL,VMAX,AMAX)
        assert s.q==raw["q"]
    for j2 in [-75.0004,-74.9995,-74.99]:
        raw['q'][1]=j2
        with pytest.raises(ValueError):
            validate_points(p.times,p.positions,checked_position(Frame(**raw),p),START_TOL,VMAX,AMAX)

def test_edge_requires_confirmation():
    from dummy_driver.checks import Frame
    from dummy_driver.ref_motion import confirm_limit_sample
    s=Frame(100,0,32257,0,0,2,(0.,-75.0004,180.,0.,0.,0.))
    class Reader:
        t=0
        q=s.q
        def sleep(self,t):self.t+=t
        def clock(self):return self.t
        def fresh(self,x):assert x.age_ms<25
        def snapshot(self):return Frame(100+round(self.t*1e6),0,32257,0,0,2,self.q)
    dev=Reader()
    with pytest.raises(RefError):confirm_limit_sample(dev,s,approved())
    dev.q=REST
    assert confirm_limit_sample(dev,s,approved()).q==REST
    assert dev.edge_observations[-1].q[1]==-75.0004
