"""Comparison only. No hardware path. Do not infer approval to deploy a scenario."""
from pathlib import Path
import json
import sys
import os
from motor_model import HERE,WORK,read,write,evidence,REST,OLD_LOG
from run_lab import lab_cases,compile_lab
from review import compare_gate,timing

def compare():
    assert not read(HERE/'staged.json')['approved_for_equipment']
    guards=compare_gate()
    measured=timing()
    q=evidence()
    primary=None
    expected=['STALE','DISCONNECTED','DRIVE_FAULT','STOP_SIGNAL','TRACKING','INVALID',
              'TRACKING','NO_PROGRESS','MODE_CHANGED','CORRIDOR','TRACKING','TRACKING',
              'CORRIDOR','NO_PROGRESS','STALE','DEADLINE']
    summaries=[]
    for opt in ('-O2','-Ofast'):
        exe=compile_lab(opt)
        cases=[(0,0,0,0,.8,3)]
        cases+=[(i+1,0,4,0,.8,2) for i in range(100)]
        cases+=[(200+i,4,0,0,.8,2) for i in range(10)]
        cases+=[(300+i,0,3,i,.8,2) for i in range(1,15)]
        cases+=[(400,5,0,0,.8,2),(401,0,0,0,.17,2)]
        rows,trace=lab_cases(exe,q,cases)
        clean=rows[:111]
        failed=rows[111:]
        assert len(failed)==16 and len(clean)==111
        assert len(trace)>500
        for r in clean:
            assert r['outcome']=='MODEL_COMPLETE'
            assert r['leg_done_s'][0]>1.0 and r['max_moving_after_sag']==4
            assert r['max_command_rate']<=.80001
            assert max(abs(x-y) for x,y in zip(r['last'],REST))<.0001
            assert max(r['overshoot'])<.0001
            assert all(v<=c+.00001 for v,c in zip(r['peak_velocity'],(1.,3.6,3.6,1.,1.,1.)))
            assert all(v<=c+.00001 for v,c in zip(r['peak_error'],(.1,3.2,3.1,.15,.15,.5)))
        for r,reason in zip(failed,expected):
            assert r['outcome']==reason,(r,reason)
        dt=[min(r['elapsed'] for r in clean),max(r['elapsed'] for r in clean)]
        info=dict(option=opt,clean_cases=len(clean),fault_cases=len(failed),
                  complete_s=dt,max_leg_reference_deg_s=max(r['max_command_rate'] for r in clean),
                  peak_driver_deg_s=[max(r['peak_velocity'][i] for r in clean) for i in range(6)],
                  max_tracking_error_deg=[max(r['peak_error'][i] for r in clean) for i in range(6)],
                  measured_tail_stress_s=[round(t+measured['delayed_s'],4) for t in dt],
                  stop_reasons=[r['outcome'] for r in failed])
        assert max(info['measured_tail_stress_s'])<24
        summaries.append(info)
        print(opt,dt,info['measured_tail_stress_s'],info['peak_driver_deg_s'])
        if opt=='-O2':
            primary=clean[0]
            write(WORK/'shared_trace.json',trace)
            write(WORK/'shared_results.json',rows)
        else:
            assert abs(primary['elapsed']-clean[0]['elapsed'])<.01
    # The previously logged tail is a historical stress input. In a distinct
    # persistent-offset case the planner must return NO_PROGRESS, never success.
    write(HERE/'comparison.json',dict(offline_only=True,
          default=primary,checks=summaries,physical_authorization=False,
          hardware_gate=guards,measured=measured,
          tail_source='previous log first flag to sixth consecutive eligible sample',
          not_validated=['geometry and clearance','installed motor firmware','brakes, support and gravity',
                         'drive mode at transition','physical stop behavior','available motor torque']))
if __name__=='__main__':compare()
