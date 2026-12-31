"""Host-only motor planner replay. Reads project files. No connected devices."""
from __future__ import annotations
import hashlib
import json
import os
from pathlib import Path
import statistics
import subprocess
from math import isfinite

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]
DRIVERS=ROOT/'dummy-auk/dummy-auk/firmware'
REF=ROOT/'K230_Dummy_USB/firmware/dummy-ref-core-fw'
WORK=ROOT/'K230_Dummy_USB/build/startup_model_1231'
NAMES=['J1','J2','J3','J4','J5','J6']
REST=(0.,-75.,180.,0.,0.,0.)
GEAR=(50,50,50,50,50,1)
SIGN=(1,-1,1,-1,-1,1)
ACC=(7.5,5.,10.,10.,10.,10.)
CEILING=(.5,.5,.5,1.5,1.5,1.5)
FREQUENCY=20000
OLD_LOG=HERE.parents[1]/'commission/enable.json'
PREVIOUS=HERE.parent/'awake_check_011236'
SUBDIR=DRIVERS/'dummy-35motor-fw/Ctrl/Motor'


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def read(p):
    return json.loads(p.read_bytes())


def write(p,obj):
    p.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf8')


def source_check():
    paths=[DRIVERS/('dummy-'+s+'motor-fw') for s in ['35','42']]
    hashes={}
    for name in ('Ctrl/Motor/motion_planner.h','Ctrl/Motor/motion_planner.cpp',
                 'Ctrl/Motor/motor.h','Ctrl/Motor/motor.cpp','UserApp/protocols/interface_can.cpp'):
        assert len(set(sha(p/name) for p in paths))==1
        hashes[name]=sha(paths[0]/name)
    assert sha(REF/'Robot/instances/dummy_robot.cpp')==read(HERE.parent/'rearm/validation.json')['files'][
        'K230_Dummy_USB/firmware/dummy-ref-core-fw/Robot/instances/dummy_robot.cpp']
    props=(REF/'Robot/instances/dummy_robot.cpp').read_text(encoding='utf8')
    for j in range(6):
        sign='true' if SIGN[j]<0 else 'false'
        assert f'CtrlStepMotor(_hcan, {j+1}, {sign}, {GEAR[j]},' in props
    hdr=(REF/'Robot/instances/dummy_robot.h').read_text(encoding='utf8')
    assert 'DEFAULT_JOINT_ACCELERATION_BASES = {150, 100, 200, 200, 200, 200}' in hdr
    assert 'DEFAULT_JOINT_ACCELERATION_LOW = 5;' in hdr
    assert 'REST_POSE = {0, -75, 180, 0, 0, 0}' in hdr
    motor=(SUBDIR/'motor.h').read_text(encoding='utf8')
    assert 'SOFT_DIVIDE_NUM = 256' in motor and 'MOTOR_ONE_CIRCLE_HARD_STEPS = 200' in motor
    return hashes


def build(option='-O2'):
    assert option in ('-O2','-Ofast')
    source_check()
    WORK.mkdir(parents=True,exist_ok=True)
    exe=WORK/('ref_plan'+option+'.exe')
    subprocess.run([os.environ.get('HOST_CXX','g++'),'-std=c++17',option,'-static','-I',str(SUBDIR),
                    str(HERE/'model.cpp'),str(SUBDIR/'motion_planner.cpp'),'-o',str(exe)],
                   check=True,timeout=90)
    return exe


def case(start,caps=CEILING,points=(),initial_acc=1000):
    assert len(start)==len(caps)==6
    out=[f'{len(points)} {initial_acc}']
    for x,t,g,s,cap,acc in zip(start,REST,GEAR,SIGN,caps,ACC):
        assert isfinite(x) and 0<cap<=1.5
        out.append(f'{x} {t} {g} {s} {cap} {acc}')
    for us,pos,v in points:
        assert len(pos)==len(v)==6 and us%50==0
        out.append(str(us//50)+' '+' '.join(f'{q} {sp}' for q,sp in zip(pos,v)))
    return '\n'.join(out)+'\n'


def replay(exe, spec):
    p=subprocess.run([str(exe)],input=spec,text=True,capture_output=True,timeout=20,check=True)
    trajectory=[]
    axes=[]
    for row in p.stdout.splitlines():
        parts=row.split()
        if parts[0]=='t':
            assert len(parts)==14
            trajectory.append((int(parts[1])/FREQUENCY,list(map(float,parts[2:8])),list(map(float,parts[8:]))))
        if parts[0]=='j':
            _,idx,velocity,elapsed,first,error,over,last,settled=parts
            axes.append(dict(axis='J'+idx,peak_reference_deg_s=float(velocity),arrival_s=float(elapsed),
                             first_position_change_s=float(first),max_reference_error_deg=float(error),
                             overshoot_deg=float(over),last_deg=float(last),settled=settled=='1'))
    assert len(axes)==6 and trajectory and p.stdout.rstrip().endswith('end')
    return dict(axes=axes,trajectory=trajectory)


def historical_check(exe):
    old=read(OLD_LOG)
    models=replay(exe,case(old['before']['q']))
    initial=old['before']['tick']
    pred=models['trajectory']
    # Compare the first second from the logged switch. Never align by fitting a lag.
    ts=[(0,old['before']['q'],[0]*6)]+pred
    errors=[[] for _ in NAMES]
    arrivals=None
    for row in old['feedback']:
        sec=((row['tick']-initial) & 0xffffffff)/1e6
        if arrivals is None and (row['flags'] & 0x7e00)==0x7e00: arrivals=sec
        if sec>1: break
        closest=min(ts,key=lambda p:abs(p[0]-sec))
        for i in range(6):
            errors[i].append(abs(row['q'][i]-closest[1][i]))
    return dict(actual_all_finished_s=arrivals,frames_checked=len(errors[0]),
                modeled_movement_end_s=max(a['arrival_s'] for a in models['axes']),
                mean_abs_deg=[round(statistics.mean(e),5) for e in errors],
                max_abs_deg=[round(max(e),5) for e in errors],model= models['axes'])


def evidence():
    status=read(PREVIOUS/'status.json')
    swd=read(PREVIOUS/'proof.json')
    q=read(PREVIOUS/'feedback.json')[-1]['q']
    assert status['motion_writes']==0 and not status['position_ok']
    assert len(swd)>=3 and all(r['enabled']==0 and r['mode']==2 and not r['fault']
            and tuple(r['speed'])==CEILING and tuple(r['target'])==REST
            and max(abs(a-b) for a,b in zip(q,r['actual']))<.05 for r in swd)
    return q

if __name__=='__main__':
    exe=build()
    q=evidence()
    raw=replay(exe,case(q))
    prior=historical_check(exe)
    print('prior', {k:v for k,v in prior.items() if k!='model'})
    print('current',q)
    for a in raw['axes']:
        print(a)
    write(HERE/'baseline.json',dict(offline=True,source_hashes=source_check(),start=q,reference=REST,
          caps_motor_rps=CEILING,gear=GEAR,nominal_accel_motor_rps2=ACC,prior=prior,
          counterfactual_only=raw['axes']))
