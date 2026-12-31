"""Build and exercise actual functions extracted from the isolated REF tree without hardware."""
from pathlib import Path
import json
import os
import re
import sys
import subprocess
from build_lab import WORK, SRC, HERE, ROOT, PREV, RELEASE, need, read, write, digest, env

DRIVERS = ROOT/'dummy-auk/dummy-auk/firmware'
MOTOR = DRIVERS/'dummy-35motor-fw/Ctrl/Motor'
ROBOT = SRC/'Robot/instances'
FILES = (
    ('Robot/actuators/ctrl_step/ctrl_step.cpp','void CtrlStepMotor::SetPositionWithVelocityLimit('),
    ('Robot/actuators/ctrl_step/ctrl_step.cpp','void CtrlStepMotor::SetAngleWithVelocityLimit('),
    ('Robot/actuators/ctrl_step/ctrl_step.cpp', 'void CtrlStepMotor::UpdateAngleCallback('),
    ('Robot/instances/dummy_robot.cpp','void DummyRobot::UpdateJointAnglesCallback('),
    ('UserApp/protocols/can_protocol.cpp','void OnCanMessage('),
    ('Robot/instances/dummy_robot.cpp','ref_lab::Sample DummyRobot::ReturnSample('),
    ('Robot/instances/dummy_robot.cpp','void DummyRobot::ReturnTick('),
    ('Robot/instances/dummy_robot.cpp','void DummyRobot::SetEnable('),
    ('Robot/instances/dummy_robot.cpp','static void RejectBenchConflict()\n{'),
    *(('Robot/instances/dummy_robot.cpp','void DummyRobot::'+n+'(') for n in
      ('Reboot','Resting','Homing','CalibrateHomeOffset','StreamEnd','SetJointSpeed','SetCommandMode')),
    ('Robot/instances/dummy_robot.cpp','bool DummyRobot::StreamBegin('),
    ('Robot/instances/dummy_robot.cpp','size_t DummyRobot::StreamState('),
    ('Robot/instances/dummy_robot.cpp','size_t DummyRobot::StreamExchange('),
    ('Robot/instances/dummy_robot.cpp','size_t DummyRobot::StandbyCommand('),
    ('Robot/instances/dummy_robot.cpp','void DummyRobot::CommandHandler::EmergencyStop('),
    ('UserApp/main.cpp','void ThreadControlLoopFixUpdate(')
)

def extract(path,signature):
    source=path.read_text('utf8')
    need(source.count(signature)==1,signature)
    begin=source.index(signature)
    return source[begin:source.index('\n}',begin)+2]

def integrated_source():
    for rel,sha in read(PREV/'baseline.json')['source_hashes'].items():
        for name in ('dummy-35motor-fw','dummy-42motor-fw'):
            need(digest(DRIVERS/name/rel)==sha,'motor source drift '+rel)
    for name in ('return_planner.hpp','return_planner.cpp','return_shadow.cpp','return_shadow.hpp'):
        need(digest(HERE/name)==digest(ROBOT/name),'overlay drift '+name)
    parts=[(HERE/'fixture.hpp').read_text('utf8')]
    parts.extend(extract(SRC/name,sig) for name,sig in FILES)
    parts.append((HERE/'loop_tests.cpp').read_text('utf8'))
    rows=read(HERE.parent/'pose/measurement_20261231_010417_318688.json')['rows']+read(PREV/'last_read.json')['rows']
    need(len(rows)==140 and all(len(row['q'])==6 and not row['flags'] for row in rows),'archived data mismatch')
    parts.append('static const Six recorded[]={'+','.join(
        '{'+','.join(f'{v:.6f}f' for v in row['q'])+'}' for row in rows)+'};')
    parts.append((HERE/'fault_tests.cpp').read_text('utf8'))
    return '\n\n'.join(parts)

def compile_case(option):
    need(option in ('-O2','-Ofast'), 'bad compiler flag')
    cpp=WORK/'shadow_test.cpp'
    cpp.write_text(integrated_source(),encoding='utf8')
    exe=WORK/('check'+option+'.exe')
    args=[os.getenv('HOST_CXX','g++'),'-std=c++17',option,'-static','-Wall','-Wextra','-Wno-unused-parameter',
          '-I',str(SRC/'Robot'),'-I',str(MOTOR),str(cpp),str(ROBOT/'return_planner.cpp'),
          str(ROBOT/'return_shadow.cpp'),str(ROBOT/'stream_controller.cpp'),str(MOTOR/'motion_planner.cpp'),
          '-o',str(exe)]
    job=subprocess.run(args,cwd=WORK,capture_output=True,text=True,encoding='utf8',errors='replace',timeout=140)
    (WORK/('compiler'+option+'.txt')).write_text(job.stdout+job.stderr,encoding='utf8')
    if job.returncode:print(job.stderr[:1650]);job.check_returncode()
    return exe

def record_case():
    # Observe the original integration functions with RAII probes in the
    # desktop binary only. No conditional code is added to the ARM methods.
    shadow=(ROBOT/'return_shadow.cpp').read_text(encoding='utf8')
    marks=[
        ('void Shadow::heartbeat(u32 now) {','0,now'),
        ('void Shadow::tick(const Sample& s) {','1,s'),
        ('void Shadow::request(const Sample& s,bool on){','on?2:6,s'),
        ('void Shadow::cancel(){','3'),
        ('void Shadow::stop(){','4'),
        ('void Shadow::conflict(){','5')]
    for tag,args in marks:
        need(shadow.count(tag)==1,'observer marker '+tag)
        shadow=shadow.replace(tag,tag+'\n    ref_capture::Event event('+args+');')
    source=integrated_source()
    tag='shadow=ref_lab::Shadow{};'
    need(source.count(tag)==1,'observer reset')
    source=source.replace(tag,tag+'\n        ref_capture::beginCase();')
    text=(HERE/'capture.hpp').read_text('utf8')+'\n'+shadow+'\n'+source
    cpp=WORK/'instrument.cpp'
    cpp.write_text(text,encoding='utf8')
    exe=WORK/'instrument.exe'
    subprocess.run([os.getenv('HOST_CXX','g++'),'-std=c++17','-Ofast','-static',
                    '-I',str(SRC/'Robot'),'-I',str(ROBOT),'-I',str(MOTOR),str(cpp),
                    str(ROBOT/'return_planner.cpp'),str(ROBOT/'stream_controller.cpp'),str(MOTOR/'motion_planner.cpp'),
                    '-o',str(exe)],cwd=WORK,check=True,timeout=150)
    run=subprocess.run([str(exe)],cwd=WORK,capture_output=True,text=True,timeout=120)
    need(run.returncode==0 and 'PASS integrated capture-only firmware' in run.stdout, run.stderr[:400])
    need((WORK/'model_events.bin').stat().st_size%257==0,'truncated events')
    print("Recorded host events",(WORK/'model_events.bin').stat().st_size//257)
    return run.stdout

def metrics(stdout):
    out={}
    samples=[]
    axes=[]
    for line in stdout.splitlines():
        p=line.split()
        if not p:continue
        if p[0]=='sample':
            samples.append(dict(elapsed_us=int(p[1]),phase=int(p[2]),
                                target=list(map(float,p[3:9])),predicted_next=list(map(float,p[9:15]))))
        elif p[0]=='summary':
            out.update(hold_s=float(p[1]),blend_s=float(p[2]),verify_s=float(p[3]),
                       max_ref_norm=float(p[4]),frames=int(p[5]))
        elif p[0]=='curve':
            out.update(math_only_duration_s=float(p[1]),math_only_end_us=int(p[2]))
        elif p[0]=='axis':
            axes.append(dict(axis='J'+p[1],first_deg=float(p[2]),motor_cap_rps=float(p[3]),peak_planner_dps=float(p[4])))
        elif p[0]=='batch':
            out.update(batch=int(p[1]),fastest=float(p[2]),slowest=float(p[3]),peak_norm=float(p[4]),
                       rejected_requests=int(p[5]),latched_fault_cases=int(p[6]))
        elif p[0]=='standalone':
            out.update(synthetic_rejections=int(p[1]),injected_fault_scenarios=int(p[2]))
        elif p[0]=='history':
            out['archived_positions_refused']=int(p[1])
        elif p[0]=='encoding':
            out.update(captured_mock_encodings=int(p[1]))
    need(len(axes)==6 and len(samples)>20 and out.get('batch')==164 and out.get('peak_norm',1)<=.8,'missing batch')
    need('PASS integrated capture-only firmware' in stdout,'incomplete harness')
    out.update(axes=axes)
    return out,samples

def main():
    cases={}
    previous=read(HERE.parent.parent/'commission/enable.json')
    need(previous['before']['q']==[-.0006,-77.8481,182.6869,.0325,.0338,.1898],'historical input changed')
    need(read(PREV/'last_read.json')['summary']['outside']==['J1','J4','J5','J6'],'historical negative input changed')
    for option in ('-O2','-Ofast'):
        exe=compile_case(option)
        need(not (WORK/('compiler'+option+'.txt')).read_text().strip(),'check compiler diagnostics')
        run=subprocess.run([str(exe)],text=True,capture_output=True,timeout=90)
        need(run.returncode==0,run.stderr[:700])
        data,samples=metrics(run.stdout)
        cases[option]=data
        if option=='-Ofast':write(HERE/'example.json',samples)
        print(option, 'normal',data['batch']+1,'rejected', data['rejected_requests'],
              'faults',data['latched_fault_cases'],'virtual encodings',data['captured_mock_encodings'],flush=True)
    replay=record_case()
    need(metrics(replay)[0]==cases['-Ofast'],'probes affected test outcome')
    write(HERE/'host_results.json',dict(offline_only=True,results=cases,control_Hz=200,planner_Hz=20000,
            initial=previous['before']['q'],motor_sources=read(PREV/'baseline.json')['source_hashes']))
if __name__=='__main__':main()
