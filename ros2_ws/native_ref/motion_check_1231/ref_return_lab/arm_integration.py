"""Emulated application-level integration smoke. Never connects a target.
Reads the compiler's object layout from an offline ELF. All test addresses
below belong to a private emulator, including two read-only mock registers.
"""
from arm_replay import (Thumb,TRACE,SAMPLE,BUFFER,STACK,STOP,REST,CAP,Q,
                        WORK,HERE,ELF,ARM,IMAGE,read,write,digest,need,struct,sys,subprocess,re)
import math
from pathlib import Path

def layout():
    fields={
    'robot':['REST_POSE','initPose','targetJoints','currentJoints','motorJ','hcan','isEnabled','dynamicJointSpeeds','commandMode','DEFAULT_COMMAND_MODE','jointsStateFlag','streamCtrl','streamFault','streamWatchdog','streamClamped','standbyPower'],
    'motor':['nodeID','reduction','inverseDirection','angleLimitMin','angleLimitMax','lastReplyUs','angle','state','hcan'],
    'header':['StdId','IDE','RTR','DLC'],
    'handler':['Instance'],'bus':['handle','unexpected_errors'],'axis':['replies','ageUs','seen','stale','staleEpisodes'],
    'trace':['identity','phase','reference','motorRps'],'sample':['now','age','measured','target','speed','gearing','finished','telemetryOK']}
    types={'robot':'DummyRobot','motor':'CtrlStepMotor','header':'CAN_RxHeaderTypeDef','handler':'CAN_HandleTypeDef','bus':'CAN_context','axis':'idle_can::Axis','trace':'ref_lab::Trace','sample':'ref_lab::Sample'}
    args=[str(ARM/'arm-none-eabi-gdb.exe'),'-q','-nx','-batch',str(ELF),'-ex','set language c++','-ex','set host-charset UTF-8']
    keys=[]
    for name,fs in fields.items():
        for field in ['size',*fs]:
            typ="'"+types[name]+"'" if "::" in types[name] else types[name]
            exp=f'sizeof({typ})' if field=='size' else f'(unsigned int)&(({typ}*)0)->{field}'
            args+=['-ex',f'printf "field.{name}.{field}=%u\\n",{exp}']
            keys.append((name,field))
    r=subprocess.run(args,capture_output=True,timeout=60)
    offsets={}
    for line in r.stdout.decode('utf8','replace').splitlines():
        match=re.match(r'field\.(\w+)\.(\w+)=(\d+)',line)
        if match:offsets.setdefault(match[1],{})[match[2]]=int(match[3])
    missing=[p for p in keys if p[1] not in offsets.get(p[0],{})]
    need(not missing and r.returncode==0,'debug information incomplete: '+str(missing))
    need(offsets['sample']['size']==SAMPLE.size and offsets['trace']['size']==TRACE.size,'packing')
    need(offsets['sample']['measured']==84 and offsets['trace']['reference']==40,'field ordering')
    write(WORK/'layout.json',offsets)
    return offsets

class Integration:
    def __init__(self):
        self.core=Thumb()
        self.cpu=self.core.cpu
        self.fields=layout()
        self.cpu.mem_map(0xe0001000,0x1000,1)
        self.cpu.mem_map(0xe000e000,0x1000,1)
        self.bus=self.addr('can1Ctx')
        self.robot=self.addr('dummy')
        self.can=self.addr('hcan1')
        self.ops=0
        self.polls=0
        self.measured=0
        self.writes=0
        self.screened=0
        self.base_ram=bytes(self.cpu.mem_read(0x20000000,0x20000))

    def addr(self,name):
        return self.core.sym[name][0]

    def poke(self,address,encoding,*values):
        need((0x20000000 <= address < 0x20020000 or address==0xe0001004),'test RAM only')
        self.cpu.mem_write(address,struct.pack('<'+encoding,*values))

    def reset(self):
        self.core.reset()
        self.cpu.mem_write(0x20000000,self.base_ram)
        self.poke(self.addr('uxCriticalNesting'),'I',0)
        self.poke(self.can+self.fields['handler']['Instance'],'I',0x40006400)
        self.poke(self.bus+self.fields['bus']['handle'],'I',self.can)
        self.time(0)
        # Constructors and the RTOS are not booted. Initialize only model
        # fields actually consumed by the compiled functions under test.
        rb=self.robot; fo=self.fields['robot']; mo=self.fields['motor']
        need(fo['size']==self.core.sym['dummy'][1],'wrong object size')
        for k in ('REST_POSE','initPose','targetJoints','currentJoints'):
            self.poke(rb+fo[k],'6f',*REST)
        self.poke(rb+fo['dynamicJointSpeeds'],'6f',*CAP)
        self.poke(rb+fo['hcan'],'I',self.can)
        self.poke(rb+fo['commandMode'],'B',2)
        self.poke(rb+fo['DEFAULT_COMMAND_MODE'],'B',2)
        for i in range(6):
            d=BUFFER+2048+i*128
            self.poke(rb+fo['motorJ']+4*(i+1),'I',d)
            self.poke(d+mo['hcan'],'I',self.can)
            self.poke(d+mo['nodeID'],'B',i+1)
            self.poke(d+mo['reduction'],'B',1 if i==5 else 50)
            self.poke(d+mo['inverseDirection'],'B',int(i in (1,3,4)))
            self.poke(d+mo['angleLimitMin'],'f',[-170,-75,35,-180,-120,-720][i])
            self.poke(d+mo['angleLimitMax'],'f',[170,90,180,180,120,720][i])

    def time(self,us):
        self.poke(0xe0001004,'I',(us*168)&0xffffffff)

    def run(self,sym,*values):
        a=self.core.arm;cpu=self.cpu
        regs=[a.UC_ARM_REG_R0,a.UC_ARM_REG_R1,a.UC_ARM_REG_R2,a.UC_ARM_REG_R3]
        cpu.reg_write(a.UC_ARM_REG_SP,STACK)
        for i,v in enumerate(values):
            if i<4:cpu.reg_write(regs[i],v)
            else:self.poke(STACK+4*(i-4),'I',v)
        cpu.reg_write(a.UC_ARM_REG_LR,STOP|1)
        try:cpu.emu_start(self.addr(sym)|1,STOP,count=48000)
        except Exception as e:raise RuntimeError(f'{sym} at {cpu.reg_read(a.UC_ARM_REG_PC):#x}: {e}') from e
        need(cpu.reg_read(a.UC_ARM_REG_PC)==STOP and cpu.reg_read(a.UC_ARM_REG_SP)==STACK,'incomplete method '+sym)
        need(bytes(cpu.mem_read(self.addr('uxCriticalNesting'),4))==bytes(4),'unbalanced critical section')
        need(not cpu.mem_read(self.robot+self.fields['robot']['isEnabled'],1)[0],'test image asserted physical enable bit')
        need(not int.from_bytes(cpu.mem_read(self.bus+self.fields['bus']['unexpected_errors'],4),'little'),
             'a motion/motor TX entry fired')
        self.ops+=1
        return cpu.reg_read(a.UC_ARM_REG_R0)

    def trace(self):
        return TRACE.unpack(bytes(self.cpu.mem_read(self.core.trace,TRACE.size)))

    def feed(self,now,q,flags=126,omit=-1,broken=-1):
        self.time(now-1000)
        for j in range(6):
            if j==omit:continue
            h=self.fields['header']
            self.poke(BUFFER+h['StdId'],'I',((j+1)<<7)|0x23)
            self.poke(BUFFER+h['DLC'],'I',4 if j==broken else 8)
            sign=-1 if j in (1,3,4) else 1
            turns=(q[j]-REST[j])*(1 if j==5 else 50)*sign/360.
            self.poke(BUFFER+128,'fB3x',turns,(flags>>(j+1))&1)
            self.run('_Z12OnCanMessageP11CAN_contextP19CAN_RxHeaderTypeDefPh',self.bus,BUFFER,BUFFER+128)
            self.measured+=1
        self.time(now)

    def read_status(self):
        n=self.run('_ZN10DummyRobot11StreamStateEPKhjPhj',self.robot,0,0,BUFFER+320,30)
        frame=self.cpu.mem_read(BUFFER+320,30)
        need(n==30 and frame[6]&1==0,'invalid read-only status')
        self.polls+=1

    def step(self,t,q,poll=True,**kw):
        self.feed(t,q,**kw)
        if poll:self.read_status()
        self.run('_ZN10DummyRobot10ReturnTickEv',self.robot)
        return self.trace()

    def virtual_request(self):
        self.run('_ZN10DummyRobot9SetEnableEb',self.robot,1)
        return self.trace()

    def warm(self,q):
        self.reset()
        for k in range(48):
            tr=self.step(105000+5000*k,q,k%8==0)
            need(tr[8]==0 and tr[12]==0,'output on own')
        return self.virtual_request()

def nominal_inputs():
    # The first held event of the historical starting-pose scenario is unique.
    with (WORK/'model_events.bin').open('rb') as f:
        rows=[]
        while True:
            r=f.read(257)
            if not r:break
            if r[0]==255:rows=[]
            if r[0]!=1:continue
            out=TRACE.unpack(r[169:])
            if not out[12]:continue
            s=SAMPLE.unpack(r[1:169])
            rows.append((s,out))
            if out[8]==5 and out[4]==369 and out[3]==1845000 and s[0]==2185000:
                need(len(rows)==369 and rows[0][1][13],'first trial mismatch')
                return rows
    raise RuntimeError('nominal case absent')

def main():
    cpu=Integration()
    archived=read(HERE.parent/'startup/last_read.json')['rows'][-1]['q']
    blocked=cpu.warm(archived)
    need(blocked[8]==0 and blocked[9]==12 and not blocked[12],'out-of-window accepted')
    for i in range(36):
        row=cpu.step(345000+5000*i,archived,i%8==0)
        need(row[8]==0 and not row[12],'rejected request leaked')
    old=cpu.warm(Q)
    need(old[8]==1 and old[12]==0,'request must be pending, not released')
    # Re-inject the synthetic measured inputs of the historical-start trial
    # as incoming feedback, without substituting the expected output bytes.
    rows=nominal_inputs()
    max_error=0
    phase_first={}
    timeline=[]
    for i,(s,expected) in enumerate(rows):
        q=s[21:27]
        t=cpu.step(s[0],q,i%8==0,flags=s[45])
        need(t[8:16]==expected[8:16] and t[2:5]==expected[2:5],
             f'phase mismatch: {i} {t[:16]} vs {expected[:16]}')
        err=max(abs(x-y) for x,y in zip(t[16:],expected[16:]))
        max_error=max(max_error,err)
        need(err<.0001,'injected CAN precision')
        phase_first.setdefault(str(t[8]),t[3])
        timeline.append(dict(us=t[3],phase=t[8],confirmed=t[14],fresh_votes=t[11],
            all_drive_flags=s[45]==126,virtual_ref_deg=list(t[16:22]),simulated_input_deg=list(q)))
        if i==0:
            first=t

    need(t[14] and t[8]==5,'no verified hold')
    for n in range(25):
        need(cpu.virtual_request()==t,'duplicate republished a reference')
    cpu.run('_ZN10DummyRobot9SetEnableEb',cpu.robot,0)
    need(cpu.trace()[8]==0 and not cpu.trace()[12],'cancel did not clear output')
    faults={}
    for label in ('feedback_loss','peer_loss','truncated','immobile','target_drift','repeat_enable'):
        need(cpu.warm(Q)[8]==1,'bad admission')
        for i in range(550):
            u=345000+i*5000
            if label=='target_drift' and i==6:
                # An unexpected change in the in-memory test fixture's goal must be rejected.
                cpu.poke(cpu.robot+cpu.fields['robot']['targetJoints'],'f',.001)
            kw={'omit':5} if label=='feedback_loss' and i>=3 else {'broken':4} if label=='truncated' and i==6 else {}
            t=cpu.step(u,Q,i%8==0 and label!='peer_loss',**kw)
            if label=='repeat_enable' and i<100:
                need(cpu.virtual_request()==t,'duplicate advanced the return trace')
            if t[8]==6:break
        expected={'feedback_loss':5,'peer_loss':25,'truncated':4,'immobile':19,'target_drift':24,'repeat_enable':19}
        need(t[8]==6 and t[9]==expected[label] and not t[12],f'fault {label} {t[:16]}')
        cpu.virtual_request()
        cpu.step(u+5000,Q)
        need(not cpu.trace()[12] and cpu.trace()[8]==6,'latched fault auto-recovered')
        faults[label]=dict(reason=t[9],tick_us=t[3])
    result=dict(elf_sha256=digest(ELF),bin_sha256=digest(IMAGE),arm_assembly=True,
                measured_inputs='synthetic position-planner response on a historical approved start; recorded latest position tested for refusal',
                emulated_scope='compiled CAN receive, StreamState, SetEnable, ReturnTick, shadow controller; synthetic scheduler and constructor state, DWT and ICSR mocked; no physical peripherals',
                method_calls=cpu.ops,can_feedback_decodes=cpu.measured,status_reads=cpu.polls,
                physical_enable_bit_assertions=0,bus_errors=0,latest_pose_accepted=False,
                frames_checked=len(rows),phase_first_us=phase_first,first_virtual_degrees=first[16:22],
                motor_cap_rps=first[22:],max_tick_reference_difference=max_error,
                cases=faults)
    write(HERE/'integration_arm.json',result)
    write(HERE/'virtual_feedback.json',dict(offline_only=True,source='Cortex-M4 emulation and desktop drive model, no physical sensor samples',ticks=timeline))
    print('Application layer',cpu.ops,'calls',cpu.measured,'simulated RX',len(rows),'matched ticks',
          phase_first,'max float error',max_error,'faults',faults)

if __name__=='__main__':main()
