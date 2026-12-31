"""Timing sensitivity, field evidence and falsification tests. No device APIs."""
import itertools
import json
from pathlib import Path
import subprocess
import os
import sys
import math
import statistics
from motor_model import (ROOT, OLD_LOG, REST, CEILING, WORK, HERE, read, write,
                         sha, replay, case, evidence, GEAR, build, source_check)
from run_lab import lab_cases, compile_lab
from review import compare_gate, timing

def scan():
    gates=compare_gate()
    datum=timing()
    cases=[]
    q=evidence()
    model=compile_lab()
    # Vary the reference ramp only, leave physical speed ceilings and 24 s budget unchanged.
    specs=[(i+1,0,4,0,v/100,0) for i,v in enumerate(range(50,101,5))]
    results,_=lab_cases(model,q,specs)
    for (idx,delay,jitter,f,rate,_),run in zip(specs,results):
        completed=run['outcome']=='MODEL_COMPLETE'
        latency=round(run['elapsed']+datum['delayed_s'],3) if completed else None
        cases.append(dict(rate=rate,modeled_s=run['elapsed'] if completed else None,
                          projected_under_stress_s=latency,stage=run['outcome'],
                          passes_conservative_budget=bool(completed and latency<24),
                          peak_j6=run['peak_velocity'][5]))
    assert not any(r['passes_conservative_budget'] for r in cases)
    # Do not infer a real acceleration profile from the reference model.
    # Results below are only on the reference generator, conditional on its input assumptions.
    results2=[]
    previous=read(OLD_LOG)['before']['q']
    s=lab_cases(model,previous,[(1,2,2,0,.8,0)])[0][0]
    assert s['outcome']=='MODEL_COMPLETE'
    cases2=[(-.0998,.0998),(-78.1998,-74.9502),(179.9502,183.0998),
            (-.1498,.1498),(-.1498,.1498),(-.4998,.4998)]
    # Existing check_target, no actuation. Analytical corners are not physical authorizations.
    from dummy_driver.ref_switch import check_target
    for idx,pose in enumerate(itertools.product(*cases2)):
        position=list(pose)
        proof=[dict(enabled=0,standby=0,mode=2,stream=0,watchdog=0,fault=0,
                    speed=CEILING,actual=position,target=REST,
                    diag=[[0,0,n,4000,0,True,False] for _ in REST]) for n in (1,2)]
        check_target(proof,True,position)
        resp=lab_cases(model,position,[(idx+1,0,4,0,.8,0)])[0][0]
        assert resp['outcome']=='MODEL_COMPLETE' and resp['max_moving_after_sag']<=1
        results2.append(resp['elapsed'])
    summary=dict(offline=True,original_guard=gates,measured_tail_interval_s=datum['delayed_s'],
        reference_only=True,slider_study=cases,under_24_with_stress=sum(x['passes_conservative_budget'] for x in cases),
        previously_accepted_input_duration_s=s['elapsed'],
        previously_accepted_with_stress_s=round(s['elapsed']+datum['delayed_s'],3),
        corner_count=len(results2),corner_min_sec=min(results2),corner_max_sec=max(results2),
        worst_corner_under_stress_s=round(max(results2)+datum['delayed_s'],3),
        disclaimer='Indicator delay is added only as a conservative sensitivity check; it is not a physical return prediction.')
    print('stress, accepted corners',len(results2),min(results2),max(results2),'old pose',s['elapsed'])
    print('current pose',[(i['rate'],i['modeled_s'],i['projected_under_stress_s']) for i in cases])
    write(HERE/'sensitivity.json',summary)

if __name__=='__main__':scan()
