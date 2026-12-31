"""Cross-check ARM layout, identity, test-only transport isolation and memory evidence."""
from build_lab import (ROOT,FW,HERE,IMAGE,ELF,SRC,WORK,OUT,ARM,BASE_DIGEST,
                       RELEASE,ADDED,PREV,digest,read,write,need,protect,run)
from arm_replay import Thumb, read_tools, symbols, BUFFER, STACK, STOP, TRACE
from overlay import transform,CHANGED
import struct
import re
import subprocess
import hashlib

def verify_files():
    protect()
    need(read(WORK/'base.json')['sha256']==BASE_DIGEST,'wrong baseline')
    for path in CHANGED:
        src=(FW/path).read_bytes().decode('utf8','surrogateescape').replace('\r\n','\n')
        dst=(SRC/path).read_bytes().decode('utf8','surrogateescape').replace('\r\n','\n')
        need(transform(path,src)==dst,'overlay changed '+path)
    for name in ADDED:
        path=(PREV if name=='rest_start.h' else HERE)/name
        need(digest(path)==digest(SRC/'Robot/instances'/name),'staged module changed '+name)
    can=(SRC/'Core/Src/can.c').read_text('utf8')
    need(can.count('.Init.Mode = CAN_MODE_SILENT;')==2 and 'CAN_MODE_NORMAL' not in can,'CAN silence')
    for pin in (9,13):
        part=can.split(f'GPIO_InitStruct.Pin = GPIO_PIN_{pin};',1)[1].split('HAL_GPIO_Init(',1)[0]
        need('GPIO_MODE_INPUT' in part and 'GPIO_PULLUP' in part and 'GPIO_AF' not in part,'TX pin assignment')
    bus=(SRC/'Bsp/communication/interface_can.cpp').read_text('utf8')
    need(not any(s in bus for s in ('HAL_CAN_AddTxMessage(', 'CAN_TI0R_TXRQ','CAN_TI1R_TXRQ','CAN_TI2R_TXRQ')), 'unexpected bus sender')
    ctrl=(SRC/'Robot/instances/dummy_robot.cpp').read_text('utf8')
    need('isEnabled = true' not in ctrl and 'isEnabled = _enable' not in ctrl and 'motorJ[ALL]->SetEnable' not in ctrl,'enable write in test dispatcher')
    need('ref_lab::shadow.request(ReturnSample(), true)' in ctrl,'no handler')
    need('dummy.ReturnTick();' in (SRC/'UserApp/main.cpp').read_text('utf8'),'missing 200 Hz tick')
    need('SetEnable(true)' not in (SRC/'UserApp/protocols/ascii_protocol.cpp').read_text('utf8'),'ASCII entry present')

def calls(symbol):
    text=read_tools('objdump','-d','--disassemble='+symbol)
    need('<'+symbol+'>:' in text,'symbol missing '+symbol)
    return [r.split('+0x')[0] for r in re.findall(r'\s(?:bl|blx|b\.w)\s+[0-9a-f]+\s+<([^>]+)>',text)]

def stack_table():
    table={}
    for file in OUT.rglob('*.su'):
        for line in file.read_text('utf8',errors='replace').splitlines():
            if '\t' not in line:continue
            func,n,kind=line.split('\t')[-3:]
            for key in ('ThreadControlLoopFixUpdate(','DummyRobot::ReturnTick(','DummyRobot::ReturnSample(',
                        'DummyRobot::SetEnable(','ref_lab::Controller::','ref_lab::Shadow::','ref_lab::Curve::'):
                if key in func and n.isdigit():
                    name=func[func.index(key):].split('(')[0]
                    table[name]=max(table.get(name,0),int(n))
    need(len(table)>12 and 'ref_lab::Controller::tick' in table,'compiler stack data missing')
    return table

def test_sink(symbol):
    # Synthetic SRAM only. No device is opened; no MMIO is mapped.
    t=Thumb()
    t.reset()
    cpu,a=t.cpu,t.arm
    address=t.sym[symbol][0]
    original=bytes(256)
    cpu.mem_write(BUFFER,original)
    for i,ctx in enumerate((0, BUFFER, BUFFER)):
        for reg,v in [(a.UC_ARM_REG_R0,ctx),(a.UC_ARM_REG_R1,0),(a.UC_ARM_REG_R2,0),
                      (a.UC_ARM_REG_SP,STACK),(a.UC_ARM_REG_LR,STOP|1)]:
            cpu.reg_write(reg,v)
        cpu.emu_start(address|1,STOP,count=1000)
        need(cpu.reg_read(a.UC_ARM_REG_PC)==STOP,'unexpected sender branch')
        content=bytes(cpu.mem_read(BUFFER,len(original)))
        differences=[k for k,(x,y) in enumerate(zip(content,original)) if x!=y]
        need((not differences if i==0 else len(differences)==1 and content[differences[0]]==i),'bad sink')
    return dict(mapped_peripherals=0,test_calls=3,only_write='context error count',
                context_error_offset=differences[0])

def verify():
    verify_files()
    image=IMAGE.read_bytes()
    need(b'REF_RETURN_LAB_1231 | SHADOW ONLY | NO MOTOR CAN TX | NOT A LIVE RELEASE' in image,'test marker absent')
    sp,reset=struct.unpack_from('<II',image)
    need(0x20000000<sp<=0x20020000 and reset&1 and 0x08000000<reset<0x08000000+len(image),'vectors')
    sym=symbols()
    need(sym['Reset_Handler'][0]==reset-1,'entry mismatch')
    need(not any('HAL_CAN_AddTxMessage' in name or 'TrySendIdleAngle' in name for name in sym),'HAL TX present')
    tracesym=sym['_ZN7ref_lab11shadowTraceE']
    need(tracesym[1]==TRACE.size and tracesym[2]=='B','trace layout')
    tick='_ZN10DummyRobot10ReturnTickEv'
    trigger='_ZN10DummyRobot9SetEnableEb'
    outer='_Z26ThreadControlLoopFixUpdatePv'
    blocked=next(s for s in sym if s.startswith('_Z14CanSendMessage'))
    paths={k:calls(k) for k in (outer,tick,trigger,blocked)}
    need(tick in paths[outer],'200 Hz control route not linked')
    need(any('Shadow4tick' in x for x in paths[tick]), 'shadow tick not linked')
    need(any('Shadow7request' in x for x in paths[trigger]),'request not linked')
    for callees in paths.values():
        need(not any(any(v in c for v in ('CtrlStepMotor','MoveJoints','AddTxMessage','CanSendMessage')) for c in callees),'unexpected hardware call')
    need(not paths[blocked],'CanSendMessage has an outgoing call')
    sink=test_sink(blocked)
    for src,fmt in ((ELF,'elf32-littlearm'),(IMAGE.with_suffix('.hex'),'ihex')):
        out=WORK/('from-'+fmt+'.bin')
        run([str(ARM/'arm-none-eabi-objcopy.exe'),'-I',fmt,'-O','binary',str(src),str(out)],fmt+'.log')
        need(out.read_bytes()==image,'BIN mismatch '+fmt)
    compilelog=(WORK/'shadow.log').read_text('utf8',errors='replace')
    flags=(OUT/'build.ninja').read_text('utf8',errors='replace')
    for item in ('-DREF_RETURN_LAB=1','-DDUMMY_DIRECTED_IDLE_CAN=1','-DDUMMY_STANDBY_POWER=1','-DDUMMY_RGB_RING=1','-mcpu=cortex-m4','-Ofast','-mfpu=fpv4-sp-d16'):
        need(item in flags,'unexpected flags '+item)
    sizes={k:int(n) for k,n in re.findall(r'^\s*(RAM|CCMRAM|FLASH):\s+(\d+) B\b',compilelog,re.M)}
    sizes['CCMRAM']=65536 if re.search(r'CCMRAM:\s+64 KB',compilelog) else sizes.get('CCMRAM')
    need(sizes['RAM']<128*1024 and sizes['FLASH']==len(image)<1024*1024,'size accounting')
    codefiles=list(ADDED)+list(CHANGED)
    audit=dict(physical_device_used=False,profile='REF_RETURN_LAB / no actuator transport',
         original_bin=BASE_DIGEST,bytes=len(image),bin_sha256=digest(IMAGE),elf_sha256=digest(ELF),
         hex_sha256=digest(IMAGE.with_suffix('.hex')),entry=hex(reset),stack_top=hex(sp),
         trace_address=hex(tracesym[0]),trace_bytes=tracesym[1],sections=sizes,
         stack_per_function_bytes=stack_table(),can_silent_interfaces=2,tx_pins_configured_as_inputs=['PB9','PB13'],
         hal_transmit_linked=False,mailbox_retry_removed=True,serializer_sink=sink,branches=paths,
         elf_and_hex_match=True,base_matches_release=True,
         code={s:digest(SRC/'Robot/instances'/s if s in ADDED else SRC/s) for s in codefiles},
         linker_warnings=[x.split('warning:')[-1].strip() for x in compilelog.splitlines() if 'warning:' in x])
    write(HERE/'firmware_audit.json',audit)
    print('ARM verification passed:',audit['bytes'],audit['bin_sha256'],audit['trace_address'],audit['sections'])
if __name__=='__main__':verify()
