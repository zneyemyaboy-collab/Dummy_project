"""Offline 1+6 processor simulation. No bus device, serial connection, real-time kernel or power interface."""
import json
import math
import os
from pathlib import Path
import struct
import sys
from logic_lab import HERE,LAB,OUT,PC,Cortex,digest,need,read,save
sys.path.insert(0,str(LAB))
import arm_integration
from arm_replay import IMAGE,ELF,REST,Q
GEAR=(50,50,50,50,50,1)
SIGN=(1,-1,1,-1,-1,1)
FIELDS=('active axis clock last acknowledged actual requested running status peak demand nonzero '
        'powerMock accepted refused alarm triggerTick firstSleep nonzeroAfter quantizedTarget configured scenarioId').split()
VIRTUAL=['normal','fixed_J2','fixed_J6','lost_link_with_fixture_inhibit',
         'lost_link_observer_only','lost_peer_with_fixture_inhibit','fixed_J4']
FLOAT=lambda value:struct.unpack('<I',struct.pack('<f',value))[0]

class CPUdrive:
    def __init__(self,index):
        self.axis=index
        self.model=42 if index<3 else 35
        self.exe=PC/('m'+str(self.model))/'logic-only.elf'
        self.chip=Cortex(self.exe)
        self.loc,self.size=self.chip.sym['desk_port']
        need(self.size==4*len(FIELDS),'model layout wrong')
    def call(self,sym,*args):
        result=self.chip.invoke(self.chip.sym[sym][0],args)
        need(result==1, f'model failure J{self.axis+1} {sym} {result}')
        data=struct.unpack('<'+'i'*len(FIELDS),self.chip.p.mem_read(self.loc,self.size))
        r=dict(zip(FIELDS,data))
        need(r['configured'] and r['axis']==self.axis+1,'drive identity mismatch')
        return r
    def begin(self,mode):
        m=self.chip
        m.p.context_restore(m.ctx)
        m.p.mem_write(m.SRAM,m.sram)
        for addr in m.initializers:m.invoke(addr)
        return self.call('fixture_begin',self.axis,self.model,mode)
    def next(self,trace,deliver):
        i=self.axis
        if not deliver:return self.call('fixture_advance',0,0,0)
        return self.call('fixture_advance',FLOAT(trace[16+i]),FLOAT(trace[22+i]),1)

def joint(index,count):
    return REST[index]+count*360*SIGN[index]/(51200*GEAR[index])

def rejected(cpu):
    sense=read(next(OUT.glob('ref_*.json')))
    need(sense['completed'] and sense['summary']['disabled'],'reference record')
    # Feed actual angles at their original host time spacing, without filling gaps.
    # A 10 Hz supervisory read is not a fresh 200 Hz CAN trace.
    cpu.reset()
    origin=sense['rows'][0]['received_ns']
    for x in sense['rows']:
        elapsed=(x['received_ns']-origin)//1000
        t=cpu.step(105000+elapsed,x['q'],True,flags=0)
        need(not t[12] and t[8]==0,'unintended auto start')
    r=cpu.virtual_request()
    need(not r[12] and r[8]==0 and r[9]==12,'archived position not refused')
    # Also test each distinct observed pose as a stationary input under favorable,
    # fresh timing. This is synthetic conditioning, not a device operation.
    unique=set(tuple(row['q']) for row in sense['rows'])
    for q in unique:
        t=cpu.warm(q)
        need(not t[12] and t[8]==0 and t[9]==12,'repeated input not refused')
    return dict(captured_rows=len(sense['rows']),distinct_angles=len(unique),last=sense['rows'][-1]['q'],
                input_is_historical=True,raw_pose_series_accepted=False,
                fresh_stationary_replay_accepted=False,virtual_actuator_frames=0)

def simulate(cpu,drives,mode):
    cpu.reset()
    base=345000
    for k in range(48):
        t=cpu.step(105000+5000*k,Q,k%8==0,flags=0)
        need(not t[12] and t[8]==0,'early output')
    t=cpu.virtual_request()
    need(t[8]==1 and not t[12],'historical start rejected')
    models=[d.begin(mode) for d in drives]
    need(all(x['running']==2 and not x['demand'] for x in models),'cold mode mismatch')
    q=[joint(i,m['actual']) for i,m in enumerate(models)]
    flags=0
    first_hold=first_fault=ref_fault=None
    history=[]
    start_q=list(q)
    start_goal=[]
    peak=[0.]*6
    freezes=[]
    alarm_axes=set()
    no_output=0
    for k in range(4801):
        now=base+5000*k
        lose=(mode in (3,4) and k>=90)
        peer=not(mode==5 and k>=90)
        if lose:
            cpu.time(now)
            if k%8==0 and peer:cpu.read_status()
            cpu.run('_ZN10DummyRobot10ReturnTickEv',cpu.robot)
            t=cpu.trace()
        else:
            t=cpu.step(now,q,peer and k%8==0,flags=flags)
        if k==0:
            need(t[12] and t[13] and t[8]==2,'first frame')
            start_goal=list(t[16:22])
            need(all(abs(start_goal[i]-q[i])<.0001 for i in (0,3,4,5)),'first position discontinuity')
            need(start_goal[1]==-75 and start_goal[2]==180,'support axes')
        if t[8]==6 and first_fault is None:
            first_fault=k;ref_fault=t[9]
        if first_fault is not None:need(not t[12] and not t[14],'resumption after fault')
        if t[14] and first_hold is None:first_hold=k
        send=bool(t[12] and not lose)
        no_output+=int(not send)
        if k%4==0 or k<3 or k==first_hold or k==first_fault:
            history.append(dict(step=k,time_us=t[3],phase=t[8],reason=t[9],virtual_valid=bool(t[12]),
                 observed_joint_deg=[round(x,6) for x in q] if not lose else None,observed_finish_mask=flags if not lose else None))
        models=[d.next(t,send) for d in drives]
        flags=0
        for i,d in enumerate(models):
            if send:
                q[i]=joint(i,d['last'])
                flags|=(d['acknowledged']&1)<<(i+1)
            if d['alarm']:alarm_axes.add(i+1)
            peak[i]=max(peak[i],abs(d['peak']*360./51200/GEAR[i]))
        if k==first_fault:
            # Verify that a repeat request after the fault cannot restart the controller.
            post=cpu.virtual_request()
            need(not post[12] and post[8]==6,'fault not latched')
        if ((first_fault is not None and k>=first_fault+40) or
            (first_hold is not None and k>=first_hold+40)):
            break
    need(first_fault is not None or first_hold is not None,'no final result')
    need(all(v<=r+1.e-5 for v,r in zip(peak,[1,3.6,3.6,1,1,1])),'modeled reference peak')
    if mode in (3,4,5):need(alarm_axes==set(range(1,7)),'missed frame gap')
    if mode in (3,5):need(all(m['firstSleep']>=0 and m['nonzeroAfter']==0 for m in models),'inhibit not observed')
    if mode==0:need(first_hold is not None and first_fault is None,'missed reference return')
    if mode in (1,2,3,4,5):need(first_fault is not None and first_hold is None,'fault missed')
    return dict(mode=VIRTUAL[mode],tick_count=k+1,hold_us=None if first_hold is None else 5000*(first_hold+1),
        fault_us=None if first_fault is None else 5000*(first_fault+1),ref_reason=ref_fault,initial_sensor_deg=start_q,
        first_reference_deg=start_goal,last_encoder_deg=[joint(i,d['actual']) for i,d in enumerate(models)],
        encoder_span_from_start=[abs(joint(i,d['actual'])-start_q[i]) for i,d in enumerate(models)],
        drive_flags_at_end=[d['status'] for d in models],
        peaks_dps=peak,blocked_output_periods=no_output,
        simulated_nonzero_after_inhibit=[m['nonzeroAfter'] for m in models],
        drive_alarms=sorted(alarm_axes),trace=history)

def run_closed_loop(extra=False):
    if extra:
        from witness import select
        import arm_replay
        checked=select()
        need(digest(arm_replay.ELF)==checked['elf_sha256'] and digest(arm_replay.IMAGE)==checked['sha256'],'wrong veto test image')
    source=read(LAB/'firmware_audit.json')
    need(source['elf_sha256']==digest(ELF) and source['bin_sha256']==digest(IMAGE)
        and not source['hal_transmit_linked'],'wrong REF lab image')
    if not extra:
        import arm_replay
        from logic_lab import WORK
        arm_integration.WORK=WORK
    cpu=arm_integration.Integration()
    refused=rejected(cpu)
    print('Read-only angle replay:',refused,flush=True)
    drives=[CPUdrive(i) for i in range(6)]
    evidence=[]
    for mode in range(len(VIRTUAL)):
        trial=simulate(cpu,drives,mode)
        evidence.append(trial)
        print(trial['mode'],'hold/fault us',trial['hold_us'],trial['fault_us'],'code',trial['ref_reason'],
              'after alarm active ticks',trial['simulated_nonzero_after_inhibit'],flush=True)
    if extra:
        need(evidence[6]['hold_us'] is None and evidence[6]['ref_reason']==19,'small freeze missed by new monitor')
        prior=read(OUT/'coupled.json')
        need(prior['cases'][6]['hold_us'] is not None and prior['cases'][6]['fault_us'] is None,'baseline freeze must reproduce')
        need(evidence[0]['hold_us']==prior['cases'][0]['hold_us'],'normal start regressed')
        need(all(evidence[i]['ref_reason']==prior['cases'][i]['ref_reason'] for i in range(1,6)),'old guard changed')
    record=dict(type='processor_only_no_io',extra_veto=extra,physically_verified=False,hardware_authorized=False,ref_image=checked['sha256'] if extra else digest(IMAGE),
        motor_images={str(d.model):digest(d.exe) for d in drives},calls=cpu.ops,position_rows=refused,
        contact_model='synthetic ideal encoder, 1 inner tick lag or fixed sensor, no gravity, torque, power or inertia',
        cases=evidence)
    save(OUT/('coupled_veto.json' if extra else 'coupled.json'),record)
    return record

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--with-veto',action='store_true')
    run_closed_loop(parser.parse_args().with_veto)
