"""Run bench hypotheses downstream of a denied start. No motion or device APIs."""
from motor_model import (HERE, ROOT, SUBDIR, WORK, CEILING, REST, GEAR, NAMES, ACC,
                         evidence, build, read, write, sha, replay, case, source_check)
import os
import subprocess
import statistics

def compile_lab(option="-O2"):
    source_check()
    assert option in ('-O2','-Ofast')
    exe=WORK/('bench_only'+option+'.exe')
    pre=(HERE/'model.cpp').read_text(encoding='utf8').split('int main() {')[0]
    cpp=WORK/'bench_only.cpp'
    cpp.write_text(pre+(HERE/'lab.cpp').read_text(encoding='utf8'),encoding='utf8')
    subprocess.run([os.environ.get('HOST_CXX','g++'),'-std=c++17',option,'-Wall','-Wextra',
                    '-static','-I',str(SUBDIR),str(cpp),str(SUBDIR/'motion_planner.cpp'),
                    '-o',str(exe)],timeout=90,check=True)
    return exe


def lab_cases(exe,q0,cases):
    data=read(HERE.parent/'pose/measurement_20261231_010417_318688.json')
    assert len(data['rows'])==100
    lines=[' '.join(map(str,q0))]
    for row in data['rows']:
        # Reuse the measured noise, not the absolute commanded pose.
        lines.append(' '.join(f'{s-v:.6f}' for v,s in zip(data['rows'][-1]['q'],row['q'])))
    lines.extend(' '.join(map(str,v)) for v in cases)
    job=subprocess.run([str(exe)],input='\n'.join(lines)+'\n',capture_output=True,
                       text=True,timeout=180,check=True)
    result=[]
    trace=[]
    for row in job.stdout.splitlines():
        cols=row.split()
        if cols[0]=='s':
            trace.append(list(map(float,cols[1:])))
        else:
            assert len(cols)==36,cols
            vals=list(map(float,cols[4:]))
            result.append(dict(id=int(cols[1]),fault=int(cols[2]),outcome=cols[3],
                     elapsed=vals[0],max_moving_after_sag=int(vals[1]),max_command_rate=vals[2],
                     leg_done_s=vals[3:8],peak_velocity=vals[8:14],peak_error=vals[14:20],
                     overshoot=vals[20:26],last=vals[26:32]))
    assert len(result)==len(cases)
    return result,trace


def main():
    q=evidence()
    exe=compile_lab()
    cases=[(0,0,0,0,.8,1)]
    cases+=[(i+1,0,4,0,.8,0) for i in range(100)]
    cases+=[(200+i,4,0,0,.8,0) for i in range(10)]
    cases+=[(300+i,0,3,i,.8,0) for i in range(1,15)]
    cases+=[(400,5,0,0,.8,0),(401,0,0,0,.17,0)]
    rows,trace=lab_cases(exe,q,cases)
    clean=rows[:111]
    injected=rows[111:]
    print('default',rows[0])
    print('normal outcomes',set(x['outcome'] for x in clean))
    print('injected',[(x['fault'],x['outcome'],x['elapsed']) for x in injected])
    assert all(x['outcome']=='MODEL_COMPLETE' for x in clean)
    for run in clean:
        assert run['max_moving_after_sag']<=1 and run['max_command_rate']<=.80001
        assert max(abs(a-b) for a,b in zip(run['last'],REST))<1e-4
        assert run['elapsed'] <24 and max(run['overshoot'])<.001
        assert all(t<=v+.00001 for t,v in zip(run['peak_velocity'],(1,3.6,3.6,1,1,1)))
    expected=['STALE','DISCONNECTED','DRIVE_FAULT','STOP_SIGNAL','TRACKING','INVALID',
              'TRACKING','NO_PROGRESS','MODE_CHANGED','CORRIDOR','TRACKING','TRACKING','CORRIDOR','NO_PROGRESS','STALE','DEADLINE']
    for idx,(x,wanted) in enumerate(zip(injected,expected)):
        assert x['outcome']==wanted, (idx,x['outcome'],wanted)
    assert len(injected)==len(expected)
    summary=dict(offline=True,actual_start_allowed=False,approved_for_equipment=False,source_pose=q,
                 model_inputs='20kHz position tracker, 200Hz hypothetical reference, logged jitter and synthetic delay',
                 default=rows[0],clean_scenarios=len(clean),fault_scenarios=len(injected),
                 duration_s=[min(x['elapsed'] for x in clean),max(x['elapsed'] for x in clean)],
                 max_driver_reference=[max(x['peak_velocity'][i] for x in clean) for i in range(6)],
                 max_tracking_residual=[max(x['peak_error'][i] for x in clean) for i in range(6)],
                 rejected_cases=[dict(id=r['id'],reason=r['outcome'],at=r['elapsed']) for r in injected])
    write(HERE/'staged.json',summary)
    write(WORK/'lab_results.json',rows)
    write(WORK/'simulation_trace.json',trace)
    print('verified',summary['clean_scenarios'],summary['duration_s'])
if __name__=='__main__':main()
