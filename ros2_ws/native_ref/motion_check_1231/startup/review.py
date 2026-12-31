"""Verify timing, original gate, and isolated start-limit proposal offline."""
from pathlib import Path
import math
import sys
import statistics
import subprocess
import os
from motor_model import (HERE,ROOT,REF,WORK,CEILING,GEAR,REST,NAMES,PREVIOUS,OLD_LOG,
                         sha,read,write,replay,case,build,source_check,evidence)
sys.path.insert(0,str(ROOT/'ros2_ws/src/dummy_driver'))
from dummy_driver.ref_switch import check_target,RefError
from dummy_driver.checks import delta_deg
from stage import BIN,CURRENT

def compare_gate():
    original=read(HERE.parent/'rearm/validation.json')['files']
    for n in ('ref_switch','ref_native'):
        p=Path('ros2_ws/src/dummy_driver/dummy_driver')/(n+'.py')
        assert sha(ROOT/p)==original[p.as_posix()]
    history=read(OLD_LOG)
    check_target(read(OLD_LOG.with_name('before_enable.json')),True,history['before']['q'])
    try:
        check_target(read(PREVIOUS/'proof.json'),True,evidence())
    except RefError as e:
        assert str(e)=='超出本机已复核的下垂范围',str(e)
        return dict(previous='angle envelope accepted',source_pose='rejected',reason=str(e),
                    host_gate_unchanged=True)
    raise AssertionError('Current position gate unexpectedly accepted')

def timing():
    source=read(OLD_LOG)
    assert source['confirmed'] and source['ack'] and source['trigger_attempted'] and source['enable']
    prev=source['before']
    first_flag=inside=None
    streak=0
    stable=None
    trace=[]
    for row in source['feedback']:
        when=((row['tick']-source['before']['tick']) & 0xffffffff)/1e6
        assert row['state']==row['fault']==0 and row['flags']&1 and row['age_ms']<25
        flag=(row['flags']&0x7e00)==0x7e00
        close=delta_deg(row['q'],REST)<.1
        still=delta_deg(row['q'],prev['q'])<.03
        trace.append((when,row['q'][5],flag,close))
        if flag and first_flag is None:first_flag=(when,row['q'][5])
        if flag and close and inside is None:inside=when
        streak=streak+1 if flag and close and still else 0
        if streak>=6 and when>=1.5 and stable is None:stable=when
        prev=row
    assert stable==trace[-1][0] and first_flag[0]<inside<stable
    hold=read(OLD_LOG.with_name('hold.json'))
    assert len(hold)==500 and all((a['flags']&0x7e01)==0x7e01 and a['fault']==a['state']==0 for a in hold)
    write(WORK/'measured_timing.json',trace)
    return dict(first_flag_s=first_flag[0], J6_on_first_flag=first_flag[1],
                first_inside_s=inside, stable_s=stable, delayed_s=round(stable-first_flag[0],4),
                recorded_frames=len(trace),hold_frames=len(hold),
                note='relative to last disabled tick; per-frame RTT not in historical enable.json')

def run():
    if not __debug__: raise RuntimeError('Use Python without -O')
    source_check()
    guard=compare_gate()
    hist=timing()
    verify=read(HERE/'candidate_build.json')
    assert verify['baseline_sha256']==CURRENT and sha(BIN)==verify['candidate_sha256']
    assert verify['overlay']==sha(HERE/'rest_start.h')
    exe=build()
    start=evidence()
    low=[min(v,1*g/360) if i not in (1,2) else v for i,(g,v) in enumerate(zip(GEAR,CEILING))]
    raw=replay(exe,case(start))
    cap=replay(exe,case(start,caps=low))
    write(WORK/'existing_counterfactual.json',raw['trajectory'])
    write(WORK/'limit_counterfactual.json',cap['trajectory'])
    assert raw['axes']==read(HERE/'baseline.json')['counterfactual_only']
    assert all(a['settled'] for a in cap['axes'])
    assert all(a['peak_reference_deg_s']<=1.00001 for i,a in enumerate(cap['axes']) if i not in (1,2))
    assert all(cap['axes'][j]==raw['axes'][j] for j in (1,2))
    rates=[]
    for rate in (.2,.5,.75,.8,1.,1.5,2.,3.6):
        cc=[min(v,rate*g/360) if i not in (1,2) else v for i,(g,v) in enumerate(zip(GEAR,CEILING))]
        hyp=replay(exe,case(start,cc))
        rates.append(dict(rate=rate,last_deg=hyp['axes'][5]['last_deg'],
                          elapsed=max(r['arrival_s'] for r in hyp['axes']),
                          all_settled=all(r['settled'] for r in hyp['axes'])))
    staged=read(HERE/'staged.json')
    assert staged['actual_start_allowed']==False and staged['approved_for_equipment']==False
    assert staged['clean_scenarios']==111 and staged['fault_scenarios']==16
    assert staged['default']['max_moving_after_sag']==1
    assert all(r['reason']!='MODEL_COMPLETE' for r in staged['rejected_cases'])
    # A conservative sensitivity test. Do not predict a physical return time
    # by adding two unrelated trials or reclassify an overrun as success.
    hold_tail=hist['delayed_s']
    sensitivity=[round(t+hold_tail,4) for t in staged['duration_s']]
    info=dict(offline_only=True,physical_enable=False,approval_for_hardware=False,gate=guard,
              real_log=hist,drive_sources_match=True,drive_firmware_on_robot_verified=False,
              actual_start= start,stored_caps=CEILING,
              original_J6=raw['axes'][5],risk_envelope_J6_motor_rps=CEILING[5],
              slower_caps_sensitivity=cap['axes'],rate_sensitivity=rates,
              staged_duration_s=staged['duration_s'],after_sag_max_axes_in_reference_motion=1,
              stress_only_staged_plus_measured_tail_s=sensitivity,
              host_timeout_s=24,stall_detected=any(r['id']==314 and r['reason']=='NO_PROGRESS' for r in staged['rejected_cases']))
    assert min(sensitivity)>24 and info['stall_detected']
    write(HERE/'review.json',info)
    print(guard,hist)
    print('cap only', cap['axes'][5], 'sensitivity',sensitivity)
if __name__=='__main__':
    run()
