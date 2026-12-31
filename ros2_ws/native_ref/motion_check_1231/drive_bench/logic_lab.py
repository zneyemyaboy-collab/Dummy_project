"""Build and run isolated driver logic. All peripheral operations are replaced by RAM-only test doubles."""
import hashlib
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import sys

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]
OUT=HERE/'results'
WORK=ROOT/'K230_Dummy_USB/build/drive_bench_1231'
RUN=os.environ.get('REF_BENCH_SCRATCH_ID','')
if RUN:
    if not re.fullmatch(r'[0-9]{8}T[0-9]{6}_[0-9]{6}',RUN):raise ValueError('bad private run id')
    WORK=WORK/'isolated'/RUN
    OUT=WORK/'results'
    if WORK.resolve()!=WORK.absolute() or OUT.resolve()!=OUT.absolute():raise ValueError('path alias')
ARM=Path(os.environ['LOCALAPPDATA'])/'Programs/arm-gnu-toolchain/12.3/bin'
VENDOR=ROOT/'dummy-auk/dummy-auk/firmware'
LAB=HERE.parent/'ref_return_lab'
SEED=HERE.parent/'startup'
TOOLS=ROOT/'K230_Dummy_USB/build/ref_return_lab_1231/host-tools'
PC=WORK/'drive_models'
SOURCES=['UserApp/protocols/interface_can.cpp','UserApp/configurations.h','UserApp/main.cpp',
         'Ctrl/Motor/motor.cpp','Ctrl/Motor/motor.h','Ctrl/Motor/motion_planner.cpp',
         'Ctrl/Motor/motion_planner.h','Ctrl/Driver/driver_base.h','Ctrl/Sensor/Encoder/encoder_base.h']
CASES=['cold','positive_memory','negative_memory','unexpected_position',
       'bus_silence','explicit_stop','late_position','second_target',
       'duplicate_enable','protect_on','uncalibrated','idle_only','historical_small_gap','limited_small_gap','long_silence','long_silence_protected']

def need(x,msg):
    if not x:raise RuntimeError(msg)
def read(p):
    return json.loads(p.read_bytes())
def save(p,obj):
    p.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf8')
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def run(cmd,cwd=WORK,timeout=130):
    res=subprocess.run([str(x) for x in cmd],cwd=cwd,stdin=subprocess.DEVNULL,capture_output=True,timeout=timeout)
    if res.returncode:
        print((res.stdout+res.stderr).decode('utf8','replace')[-1650:])
        res.check_returncode()
    return res.stdout.decode('utf8','replace')

def labels():
    src=(HERE/'drive_test.cpp').read_text('utf8')
    fields=[]
    for x in re.findall(r'int32_t ([^;]+);',src.split('struct Observation {',1)[1].split('};',1)[0]):
        fields.extend(k.strip().split('=')[0] for k in x.split(','))
    return fields

def base(profile):
    return VENDOR/f'dummy-{profile}motor-fw'

def check_sources():
    manifest={str(n):{key:digest(base(n)/key) for key in SOURCES} for n in (35,42)}
    for key in SOURCES:
        if key!='UserApp/main.cpp':
            need(manifest['35'][key]==manifest['42'][key],f'updated code {key}')
    for name,h in read(SEED/'baseline.json')['source_hashes'].items():
        need(manifest['35'][name]==h,'archived source differs '+name)
    for n,kp in ((35,195),(42,200)):
        source=(base(n)/'UserApp/main.cpp').read_text(encoding='utf8')
        need(f'.dce_kp = {kp}' in source and '.enableMotorOnBoot=false' in source and
             '.enableStallProtect=false' in source,'configuration mismatch')
    return manifest

def build(profile):
    need(profile in (35,42),'unknown variant')
    dest=PC/f'm{profile}'
    dest.mkdir(exist_ok=True,parents=True)
    need(dest.resolve()==dest.absolute() and dest.resolve().is_relative_to(WORK.resolve()),'output alias')
    src=base(profile)
    stub=dest/'Platform/Memory/eeprom_interface.h'
    stub.parent.mkdir(exist_ok=True,parents=True)
    stub.write_text('// intentionally empty: no nonvolatile storage in this model\n',encoding='ascii')
    original=(src/'UserApp/protocols/interface_can.cpp').read_text(encoding='utf8')
    body=original[original.index('void OnCanCmd('):]
    need(body.rstrip().endswith('}') and body.count('void OnCanCmd(')==1,'handler mismatch')
    (dest/'command_model.cpp').write_text('#include "sandbox.hpp"\n#include <cstdio>\n#define printf(...) ((void)0)\n'+body,encoding='utf8')
    render_model_trace(dest)
    core=['-DCPU_FIXTURE_ONLY=1','-std=gnu++17','-fno-strict-aliasing','-fwrapv','-fno-exceptions','-fno-rtti','-fno-use-cxa-atexit',
          '-ffunction-sections','-fdata-sections','-I',dest,'-I',HERE,'-I',src/'Ctrl','-I',src/'UserApp',
          HERE/'drive_test.cpp',dest/'command_model.cpp',src/'Ctrl/Motor/motor.cpp',src/'Ctrl/Motor/motion_planner.cpp']
    exe=dest/'desktop-model.exe'
    run(['g++','-O2','-static',*core,'-o',exe])
    elf=dest/'logic-only.elf'
    run([ARM/'arm-none-eabi-g++.exe','-Ofast','-g','-mcpu=cortex-m3','-mthumb',
         '-mfloat-abi=soft','-DDRIVER_MODEL_M3=1','-nostartfiles','--specs=nano.specs','--specs=nosys.specs',
         *core,'-Wl,--gc-sections,-u,sweep,-u,fixture_begin,-u,fixture_advance','-T',HERE/'model_memory.ld','-o',elf])
    return exe,elf

class Cortex:
    CODE=0x00100000
    SRAM=0x20000000
    def __init__(self,elf):
        # Verify the already staged emulator. No system installation or network access.
        import zipfile
        archive=TOOLS/'unicorn-2.1.4-cp37-abi3-win_amd64.whl'
        need(digest(archive)=='d7107500c64ce5c168fbff6bef9485b5db1350050036f4cea568650cf8bdbdf5','wheel mismatch')
        with zipfile.ZipFile(archive) as z:
            for name in z.namelist():
                if name.startswith('unicorn/') and name.endswith(('.dll','.pyd','.py')):
                    need((TOOLS/name).read_bytes()==z.read(name),'emulator mismatch')
        sys.path.insert(0,str(TOOLS))
        import unicorn as uc
        from unicorn import arm_const as a
        need(Path(uc.__file__).resolve().is_relative_to(TOOLS.resolve()),'unverified engine')
        self.a=a
        self.p=uc.Uc(uc.UC_ARCH_ARM,uc.UC_MODE_THUMB|uc.UC_MODE_MCLASS)
        self.p.ctl_set_cpu_model(a.UC_CPU_ARM_CORTEX_M3)
        self.p.mem_map(self.CODE,0x40000,uc.UC_PROT_READ|uc.UC_PROT_EXEC)
        self.p.mem_map(self.SRAM,0x5000,uc.UC_PROT_READ|uc.UC_PROT_WRITE)
        maps=run([ARM/'arm-none-eabi-objdump.exe','-h',elf])
        image=elf.read_bytes()
        need('.isr_vector' not in maps and '.vectors' not in maps,'unexpected bootable image')
        symbols=run([ARM/'arm-none-eabi-nm.exe','-S','--defined-only',elf])
        self.sym={}
        for line in symbols.splitlines():
            m=re.match(r'^([a-fA-F0-9]+)\s+([a-fA-F0-9]+)\s+\w\s+(\S+)',line)
            if m:self.sym[m[3]]=(int(m[1],16),int(m[2],16))
        for wanted in ['scenario','observation','_ZN5Motor9Tick20kHzEv','_Z8OnCanCmdhPhm']:
            need(wanted in self.sym,'missing executable unit '+wanted)
        need(not any(x in symbols for x in ('HAL_CAN_AddTxMessage','Reset_Handler','HAL_GPIO','HAL_TIM_','tb67h450')),'hardware code linked')
        self.initializers=[]
        for line in maps.splitlines():
            cols=line.split()
            if len(cols)<6 or cols[1] not in ('.text','.init_array','.data'):continue
            size,address,offset=[int(cols[k],16) for k in (2,3,5)]
            buf=image[offset:offset+size]
            self.p.mem_write(address,buf)
            if cols[1]=='.init_array':self.initializers=list(struct.unpack('<'+'I'*(size//4),buf))
        need(len(self.initializers)>0,'missing test object initialization')
        self.sram=bytes(self.p.mem_read(self.SRAM,0x5000))
        self.sp=self.SRAM+0x4fc0;self.stop=self.CODE+0x3f000
        self.p.reg_write(a.UC_ARM_REG_SP,self.sp)
        self.ctx=self.p.context_save()

    def invoke(self,address,args=()):
        pc=self.p;a=self.a
        for reg,value in zip((a.UC_ARM_REG_R0,a.UC_ARM_REG_R1,a.UC_ARM_REG_R2),args):
            pc.reg_write(reg,value)
        pc.reg_write(a.UC_ARM_REG_LR,self.stop|1)
        pc.emu_start(address|1,self.stop,count=120000000)
        need(pc.reg_read(a.UC_ARM_REG_PC)==self.stop and pc.reg_read(a.UC_ARM_REG_SP)==self.sp,
             f'incomplete emulation at {pc.reg_read(a.UC_ARM_REG_PC):#x}')
        return pc.reg_read(a.UC_ARM_REG_R0)

    def one(self,profile,which,gap):
        self.p.context_restore(self.ctx)
        self.p.mem_write(self.SRAM,self.sram)
        for addr in self.initializers:self.invoke(addr)
        need(self.invoke(self.sym['scenario'][0],(which,gap,profile))==1,'simulated I/O rejected')
        addr,size=self.sym['observation']
        col=labels()
        need(size==4*len(col),'test layout')
        return dict(zip(col,struct.unpack('<'+'i'*len(col),self.p.mem_read(addr,size))))

def native(exe,profile,which,gap):
    nums=list(map(int,run([exe,which,gap,profile],timeout=12).split()))
    fields=labels()
    need(len(nums)==len(fields),'host layout')
    return dict(zip(fields,nums))

def verify(r):
    which=r['scenario']
    gap=r['lead_ticks']
    need(r['code']==1 and r['mode_pre']==0 and r['real_shift']==0 and r['unexpected_io']==0,'lab boundary')
    if which==11:
        need(r['n_nonzero']==0 and r['mode_final']==0 and not r['feedback_records'],'idle')
    if which==0:
        need(r['velocity_before_peak']==0 and r['demand_before_peak']==0 and r['mode_final']==1,'cold case')
    if which in (1,2) and gap>=20:
        need(r['mode_request']==2 and r['velocity_before_peak']>0 and r['demand_before_peak']>0,'stored velocity did not reproduce')
    if which==3:
        need(r['mode_request']==0 and r['mode_final']==1 and r['nonzero_after']>0,'position from STOP')
    if which in (4,14):
        need(r['mode_at_250ms']==1 and r['output_at_250ms']!=0 and r['mode_final']==1 and r['remaining_demand']!=0,'retained target')
    if which==5:
        need(r['mode_final']==0 and r['remaining_demand']==0 and r['first_sleep_after_stop']>=0,'explicit stop')
    if which==6:
        need(r['first_sleep_after_stop']>=0 and r['mode_final']==1 and r['enable_after_stop']==1 and r['remaining_demand']!=0,'late frame')
    if which==8:need(r['mode_final']==2,'duplicate mode change')
    if which==10:need(r['status_final']==5 and not r['n_nonzero'],'uncalibrated sensor')
    if which in (12,13):
        need(r['observed_finish_with_error']>0 and r['feedback_error_at_finish']>0,'completion flag semantics')
    if which==15:
        need(r['status_final']==4 and not r['remaining_demand'],'stall latch fixture')

def matrix(recompile=True):
    profiles=check_sources()
    cases=[(k,100) for k in range(len(CASES))]
    cases.extend((k,dt) for k in (0,1,2) for dt in (0,1,5,20,40,200,400,500,1000,2000))
    rows=[]
    images={}
    for profile in (35,42):
        dest=PC/f'm{profile}'
        if recompile:exe,elf=build(profile)
        else:exe,elf=dest/'desktop-model.exe',dest/'logic-only.elf'
        images[str(profile)]={'elf':digest(elf),'host':digest(exe)}
        cpu=Cortex(elf)
        for i,gap in cases:
            d=native(exe,profile,i,gap)
            m=cpu.one(profile,i,gap)
            delta={k:[d[k],m[k]] for k in m if d[k]!=m[k]}
            need(not delta,f'host vs M3 difference profile={profile} trial={i}/{gap}: {delta}')
            verify(m)
            rows.append(dict(case=CASES[i],gap_ms=gap/20,**m))
        print('ARM M3 / host',profile,len(cases),'matched',flush=True)
    result=dict(scope='Non-bootable isolated CPU fixtures. Encoder fixed; no physical voltage, torque or movement observations.',
        clock_hz=20000,per_profile=len(cases),profiles=[35,42],matched=len(rows),mismatches=0,
        physical_devices_opened=False,source=profiles,models=images,
        fields='current/drive demands are internal integer setpoints only, never measured current',
        stimulus={'position':'quantized example from recorded J1 and J6, small-gap cases from previous successful reference',
                  'velocity_seed':'+/-0.1 motor rev/s in the two prior-velocity cases; not measured'},
        table=rows)
    save(OUT/'drive_logic.json',result)
    return result


def render_model_trace(dest):
    lab=read(LAB/'virtual_feedback.json')
    meta=read(LAB/'manifest.json')['evidence']
    for f in ('virtual_feedback.json','host_results.json','firmware_audit.json'):
        need(digest(LAB/f)==meta[f],f+' changed')
    need(lab['offline_only'] and len(lab['ticks'])==369,'trace provenance')
    host=read(LAB/'host_results.json')['results']['-Ofast']['axes']
    refs=(0,-75,180,0,0,0)
    gear=(50,50,50,50,50,1)
    sign=(1,-1,1,-1,-1,1)
    f32=lambda n:struct.unpack('<f',struct.pack('<f',n))[0]
    def literal(x):
        return f32(x).hex()+'f'
    code=['// Fixed, prerecorded, synthetic samples; no bus or system calls.',
          'struct Entry {float target;int32_t encoder;};',
          'struct TraceRow {int initial;int allowed_error;float cap;Entry input[369];};',
          'static const TraceRow fixture[6]={']
    for i in range(6):
        values=[]
        for n,tick in enumerate(lab['ticks']):
            need(tick['us']==(n+1)*5000,'non-uniform sample')
            q=f32(tick['virtual_ref_deg'][i])
            raw=f32(f32(f32((q-refs[i])*sign[i])/360.)*gear[i])
            obs=round((tick['simulated_input_deg'][i]-refs[i])*gear[i]*sign[i]/360*51200)
            need(-25000<obs<25000 and abs(raw)<.5,'outside fixed replay range')
            if not values:first=obs
            values.append('{'+literal(raw)+','+str(obs)+'}')
        code.append('{'+str(first)+','+str(int(.1*gear[i]/360*51200))+','+
                    literal(host[i]['motor_cap_rps'])+',{'+',\n'.join(values)+'}},')
    code.append('};')
    (dest/'trace_data.hpp').write_text('\n'.join(code),encoding='utf8')

def sweep_fields():
    src=(HERE/'virtual_sweep.hpp').read_text('utf8')
    fields=[]
    for x in re.findall(r'int32_t ([^;]+);',src.split('struct SweepResult {',1)[1].split('};',1)[0]):
        fields.extend(k.strip().split('=')[0] for k in x.split(','))
    return fields

def sweep_cpu(chip,profile,index,condition):
    chip.p.context_restore(chip.ctx)
    chip.p.mem_write(chip.SRAM,chip.sram)
    for addr in chip.initializers:chip.invoke(addr)
    need(chip.invoke(chip.sym['sweep'][0],(index,condition,profile))==1,'sweep test failed')
    addr,size=chip.sym['sweep_result']
    fields=sweep_fields()
    need(len(fields)*4==size,'layout mismatch')
    return dict(zip(fields,struct.unpack('<'+'i'*len(fields),chip.p.mem_read(addr,size))))

def drive_sweeps():
    outcomes=[]
    conditions=['nominal_sensor_replay','immobile_sensor','no_updates','stop_then_late','repeated_enable',
                'mock_local_inhibit_on_loss','mock_local_inhibit_on_stop','mock_local_inhibit_on_duplicate']
    for profile,axes in [(35,(3,4,5)),(42,(0,1,2))]:
        dest=PC/f'm{profile}'
        chip=Cortex(dest/'logic-only.elf')
        exe=dest/'desktop-model.exe'
        for i in axes:
            for cond,label in enumerate(conditions):
                u=sweep_cpu(chip,profile,i,cond)
                vals=list(map(int,run([exe,'sweep',i,cond,profile]).split()))
                need(len(vals)==len(u) and list(u.values())==vals, f'CPU differences: {profile} {i} {cond} {u} {vals}')
                need(u['samples']==369 and u['ticks']==37000 and not u['real_io'],'sample integrity')
                if cond in (0,1):need(u['command_accepted']==369 and u['fault']==0 and u['first_fault']==-1,'normal timing')
                if cond>=2:need(u['command_accepted']==90 and u['trailing_position_frames']==0 and u['fault']>0,'monitor missed interruption')
                if cond in (2,5):need(u['first_fault']==9500,'inhibit deadline')
                if cond in (3,6):need(u['final_mode']==0 and u['first_fault']==9100,'injected stop')
                if cond>=5:
                    need(u['mock_inhibit']==1 and u['first_sleep_tick']>=u['first_fault'],'inhibit status')
                    need(u['first_sleep_tick']-u['first_fault']<=1 and not u['after_first_tick'] and not u['nonzero_after_sleep'],'output persisted after simulated inhibit')
                    original=next(x for x in outcomes if x['axis']==i+1 and x['case']==conditions[cond-3])
                    need(all(u[y]==original[y] for y in ('command_accepted','first_fault','first_ack','first_error','missing_commands')),'paired runs differ before fault')
                scale=360./51200/(50 if i<5 else 1)
                outcomes.append(dict(case=label,profile=profile,**u,
                    first_error_deg=round(u['first_error']*scale,6),
                    last_error_deg=round(u['last_error']*scale,6),
                    peak_planner_deg_s=round(u['peak_speed']*scale,7)))
            print('driver replay J'+str(i+1),'eight conditions matched',flush=True)
    save(OUT/'sweeps.json',dict(offline_only=True,real_device_samples=False,ref_trace_sha256=digest(LAB/'virtual_feedback.json'),
        input_kind='Archived virtual REF target and interpolated virtual measurement. No plant model or load.',
        checked=len(outcomes),profiles=[35,42],cases=outcomes))
    return outcomes
