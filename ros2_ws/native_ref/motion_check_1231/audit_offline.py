"""Read-only analysis of already recorded USB and SWD samples. No device sessions."""
import json
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parent
WS = ROOT.parents[1]
C = ROOT.parent/'commission'
sys.path[:0] = [str(C), str(ROOT.parent), str(WS/'src/dummy_driver')]
from dummy_driver.ref_switch import check_target, RefError
from dummy_driver.checks import REST
from dummy_driver.ref_motion import Plan
from j1_plan import approved
from j1_trial import trial
from twin import Model

def load(p):
    return json.loads(p.read_bytes())

def analyze(usb, swd):
    sample = load(usb)
    rows = load(swd)
    last = rows[-1]
    if isinstance(sample,list):
        status=load(usb.parent/'status.json')
        sample=dict(samples=sample,power=status['standby'])
    drops = [a['flags'] for a in sample['samples']]
    q = sample['samples'][-1]['q']
    prev = load(WS/'bridge_latency_1231'/'restored_sleep.json')
    old = load(C/'rest_final.json')[-1]
    assert all(abs(a-b) < .03 for a,b in zip(q,last['actual']))
    assert len(rows)>=2 and len(sample['samples'])>=2
    assert all(r['enabled']==0 and not r['stream'] for r in rows)
    assert not any(drops)
    try:
        check_target(rows,True,q)
        gate='passed_snapshot_only'
    except RefError as err:
        gate=str(err)
    limits=(.1,3.2,3.1,.15,.15,.5)
    caps=(.5,.5,.5,1.5,1.5,1.5)
    axes=[]
    for i,r in enumerate(REST):
        diff=round(q[i]-r,5)
        axes.append(dict(name='J'+str(i+1),actual=q[i],rest=r,
                  delta_from_last_sleep_deg=round(q[i]-prev['snapshot']['q'][i],5),offset_from_rest=diff,
                  within_pose_window=abs(diff)<=limits[i], window=limits[i],
                  stored_motor_rps=last['speed'][i], cap_rps=caps[i],
                  within_speed_window=0<last['speed'][i]<=caps[i]))
    plan=approved()
    assert plan == Plan.from_dict(load(C/'reviewed_J1.json'))
    sim={}
    model=Model()
    try:
        trial(model.device(),plan,sim,ROOT/'STOP')
    finally:
        model.close()
    result=dict(source_usb=str(usb.relative_to(ROOT)),source_swd=str(swd.relative_to(ROOT)),samples=len(sample['samples']),
                current_power=sample['power'],gate=gate, target=last['target'],axes=axes,
                matches_previous_stream_speed=(old['speed']==last['speed']),
                max_swd_feedback_age_us=max(a[3] for row in rows for a in row['diag']),
                max_usb_age_plus_rtt_ms=max(row['age_ms']+row['rtt_ms'] for row in sample['samples']),
                simulated_from_rest=sim['result'],actual_motion_commands_sent=0)
    return result

if __name__=='__main__':
    awake=ROOT/'awake_check_003113'
    result=analyze(awake/'feedback.json',awake/'proof.json')
    assert result['gate']==load(awake/'status.json')['check_target']
    after=load(awake/'restored.json')
    assert after['power']==1 and after['snapshot']['flags']==0
    result['end_state']=after
    result['power_cycle_comparison']=dict(
        speed_unchanged=load(ROOT/'swd_002815'/'proof.json')[-1]['speed']==load(awake/'proof.json')[-1]['speed'],
        initial=load(ROOT/'readonly_002704.json')['samples'][-1]['q'],
        awake=load(awake/'feedback.json')[-1]['q'])
    (ROOT/'precheck.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(result['gate'],result['matches_previous_stream_speed'],result['simulated_from_rest'])
    print('pose:',[a['name'] for a in result['axes'] if not a['within_pose_window']])
    print('speed:',[a['name'] for a in result['axes'] if not a['within_speed_window']])
