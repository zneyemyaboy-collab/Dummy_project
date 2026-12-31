"""Execute only the linked Cortex-M4 shadow methods in a CPU emulator.
FLASH is read/execute, SRAM read/write; no peripheral pages or external I/O.
"""
from pathlib import Path
import os
import re
import struct
import subprocess
import sys
import json
import math
from build_lab import HERE, ROOT, SRC, WORK, ARM, ELF, IMAGE, read, digest, write, need

TOOL=WORK/"host-tools"
PACKAGE='unicorn-2.1.4-cp37-abi3-win_amd64.whl'
PIN='d7107500c64ce5c168fbff6bef9485b5db1350050036f4cea568650cf8bdbdf5'
SAMPLE=struct.Struct('<21I18f10B2x')
TRACE=struct.Struct('<8I8B12f')
RAM=0x20000000
FLASH=0x08000000
STOP=FLASH+0xff000
BUFFER=RAM+0x1a000
STACK=RAM+0x1ffc0
def read_tools(name,*args):
    return subprocess.check_output([str(ARM/('arm-none-eabi-'+name+'.exe')),*args,str(ELF)],
             stderr=subprocess.PIPE,timeout=35).decode('utf8','replace')

def symbols():
    sym={}
    for line in read_tools('nm','-S','--defined-only').splitlines():
        m=re.fullmatch(r'([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+(\w)\s+(\S+)',line)
        if m:sym[m[4]]=(int(m[1],16),int(m[2],16),m[3])
    return sym

def data_placement():
    text=read_tools('objdump','-h')
    m=re.search(r'\s+\.data\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)',text)
    need(m,'ELF .data absent')
    return [int(x,16) for x in m.groups()]

class Thumb:
    def __init__(self):
        import zipfile
        need(digest(TOOL/PACKAGE)==PIN,'unexpected emulator package')
        # Pin the runtime files, not just the accompanying archive.
        with zipfile.ZipFile(TOOL/PACKAGE) as archive:
            for name in archive.namelist():
                if name.startswith('unicorn/') and name.endswith(('.dll','.pyd','.py')):
                    need((TOOL/name).read_bytes()==archive.read(name),'emulator file differs '+name)
        sys.path.insert(0,str(TOOL))
        import unicorn
        from unicorn import arm_const as arm
        need(Path(unicorn.__file__).resolve().is_relative_to(TOOL.resolve()),'unexpected local module')
        self.arm=arm
        self.cpu=unicorn.Uc(unicorn.UC_ARCH_ARM,unicorn.UC_MODE_THUMB|unicorn.UC_MODE_MCLASS)
        self.cpu.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_M4)
        image=IMAGE.read_bytes()
        self.sym=symbols()
        self.obj,self.size,where=self.sym['_ZN7ref_lab6shadowE']
        self.trace,self.traceSize,kind=self.sym['_ZN7ref_lab11shadowTraceE']
        need(where=='D' and kind=='B' and self.traceSize==TRACE.size,'unexpected data layout')
        self.methods={}
        for name in ['tick','request','cancel','heartbeat','stop','conflict']:
            prefix='_ZN7ref_lab6Shadow'+str(len(name))+name
            versions=[x for k,x in self.sym.items() if k.startswith(prefix) and x[2]=='T']
            need(len(versions)==1,'unrecognized method '+name)
            self.methods[name]=versions[0][0]
        n,v,l=data_placement()
        need(v==RAM and l+n<=FLASH+len(image) and v+n<=BUFFER,'invalid load addresses')
        self.cpu.mem_map(FLASH,0x100000,unicorn.UC_PROT_READ|unicorn.UC_PROT_EXEC)
        self.cpu.mem_write(FLASH,image)
        self.cpu.mem_map(RAM,0x20000,unicorn.UC_PROT_READ|unicorn.UC_PROT_WRITE)
        self.cpu.mem_write(v,image[l-FLASH:l-FLASH+n])
        self.init=bytes(self.cpu.mem_read(self.obj,self.size))
        self.cpu.reg_write(arm.UC_ARM_REG_C1_C0_2,0xf<<20)
        self.cpu.reg_write(arm.UC_ARM_REG_FPEXC,1<<30)
        self.cpu.reg_write(arm.UC_ARM_REG_CONTROL,0)
        self.cpu.reg_write(arm.UC_ARM_REG_SP,STACK)
        self.context=self.cpu.context_save()
        self.steps=0

    def reset(self):
        self.cpu.context_restore(self.context)
        self.cpu.mem_write(self.obj,self.init)
        self.cpu.mem_write(self.trace,bytes(self.traceSize))
        self.steps=0

    def call(self,op,blob):
        a=self.arm;cpu=self.cpu
        need(len(blob)==SAMPLE.size and op in range(7),'bad replay row')
        cpu.mem_write(BUFFER,blob)
        method=('heartbeat','tick','request','cancel','stop','conflict','request')[op]
        entry=self.methods[method]
        t=struct.unpack_from('<I',blob)[0]
        for reg,value in [(a.UC_ARM_REG_R0,self.obj),(a.UC_ARM_REG_R1,t if op==0 else BUFFER),
                          (a.UC_ARM_REG_R2,int(op==2)),(a.UC_ARM_REG_SP,STACK),
                          (a.UC_ARM_REG_LR,STOP|1)]:
            cpu.reg_write(reg,value)
        try:cpu.emu_start(entry|1,STOP,count=60000)
        except Exception as ex:
            raise RuntimeError(f'ARM {method} at {cpu.reg_read(a.UC_ARM_REG_PC):#x}, step {self.steps}: {ex}') from ex
        need(cpu.reg_read(a.UC_ARM_REG_PC)==STOP and cpu.reg_read(a.UC_ARM_REG_SP)==STACK,'unbalanced return')
        self.steps+=1
        return bytes(cpu.mem_read(self.trace,self.traceSize))

REST=(0.,-75.,180.,0.,0.,0.)
Q=(-.0006,-77.8481,182.6869,.0325,.0338,.1898)
CAP=(.5,.5,.5,1.5,1.5,1.5)
def pack(now,q=Q,n=1,age=1000,flags=126,cap=CAP,bad=0,good=1):
    return SAMPLE.pack(now&0xffffffff,bad,0,*([age]*6),*([n&0xffffffff]*6),*([0]*6),
                       *q,*REST,*cap,50,50,50,50,50,1,flags,1,1,good)

def run_events():
    machine=Thumb()
    path=WORK/'model_events.bin'
    n=0
    resets=0
    mismatch=0
    max_error=0.
    phases=[0]*7
    n_first=0
    inputs=[0]*7
    reasons={}
    denied_cases={}
    fault_cases={}
    sample_count=0
    traces=0
    accepted=0
    previous_generation=0
    with path.open('rb') as f:
        while True:
            r=f.read(1+SAMPLE.size+TRACE.size)
            if not r:break
            need(len(r)==257,'short event file')
            op=r[0]
            if op==255:
                machine.reset()
                resets+=1
                previous_generation=0
                continue
            n+=1
            inputs[op]+=1
            expected=r[169:]
            actual=machine.call(op,r[1:169])
            t=TRACE.unpack(actual)
            e=TRACE.unpack(expected)
            if t[:16]!=e[:16]:
                raise RuntimeError(f'Event {n}, case {resets}, op {op}: ARM {t[:16]}, host {e[:16]}')
            if expected!=actual:
                mismatch+=1
                err=max(abs(a-b) for a,b in zip(t[16:],e[16:]))
                need(err<=.00001 and all(math.isfinite(v) for v in t[16:]),f'value difference {err} in row {n}')
                max_error=max(max_error,err)
            if t[0]!=previous_generation:
                need(t[0]%2==0 and t[1]==0x52544c31,'debug snapshot')
                previous_generation=t[0]
                traces+=1
                if t[12]:
                    sample_count+=1
                    need(t[8] in (2,3,4,5) and op==1,'valid output outside a tick')
                    for i,cap in enumerate(t[22:]):
                        need(0<cap<=(.5 if i<3 else 1.5),'bad stored limit')
                    if t[13]:n_first+=1
                else:need(not any(t[16:]),'nonzero rejected output')
                if t[8]==6:
                    reasons[t[9]]=reasons.get(t[9],0)+1
                    fault_cases.setdefault(resets,t[9])
                elif op==2 and t[8]==0:
                    denied_cases.setdefault(resets,t[9])
                phases[t[8]]+=1
                accepted+=int(op==2 and t[8]==1)
    need(resets>250 and n>40000 and sample_count>40000 and all(phases) and len(reasons)>=12,'incomplete instruction replay')
    from collections import Counter
    spec=(HERE/'return_planner.hpp').read_text(encoding='utf8')
    names=[s.strip() for s in spec.split('enum class Reason : uint8_t {',1)[1].split('};',1)[0].split(',')]
    reasons_by_case=Counter(names[i] for i in fault_cases.values())
    denials_by_case=Counter(names[i] for i in denied_cases.values())
    result=dict(fault_cases=dict(reasons_by_case),denied_cases=dict(denials_by_case),
        engine='Unicorn 2.1.4, ARM Cortex-M4, Thumb M-class',offline=True,
        scope='Shadow controller functions in linked ELF. No HAL, RTOS scheduling, real peripherals or physical timing.',
        emulator_sha256=PIN,elf_sha256=digest(ELF),bin_sha256=digest(IMAGE),input_sha256=digest(path),
        method_calls=n,resets=resets,methods=inputs,trace_updates=traces,mode_counts=phases,
        fault_update_counts=reasons,accepted_requests=accepted,first_virtual_samples=n_first,
        output_frames=sample_count,discrete_mismatches=0,rows_with_float_roundoff=mismatch,max_abs_float_difference=max_error)
    write(HERE/'arm_results.json',result)
    print(n,'calls',resets,'cases',sample_count,'virtual frames',mismatch,'roundoff rows',max_error)
if __name__=='__main__':run_events()
