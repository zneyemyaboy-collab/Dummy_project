"""Build an isolated, version-checked copy from the operator's actual REF tree. Never flash."""
import hashlib,sys,pathlib,shutil,difflib,subprocess,json,os,re
from pathlib import Path
R=Path(__file__).resolve().parents[1];P=R.parent
ORIGINAL=P/'K230_Dummy_USB/firmware/dummy-ref-core-fw'
SRC=R/'work/ref-source'; BUILD=R/'work/ref-build'
dest=R/'output/firmware'
def sha(data):return hashlib.sha256(data).hexdigest()
def edit(name,f):
 p=SRC/name
 old=p.read_text(encoding='utf8')
 s=f(old)
 if old==s:raise ValueError('source drift: '+name)
 p.write_text(s,encoding='utf8',newline='\n')
 return ''.join(difflib.unified_diff(old.splitlines(True),s.splitlines(True),'a/'+name,'b/'+name))
def once(s,k,v):
 if s.count(k)!=1:raise ValueError('REF source changed at '+k)
 return s.replace(k,v)
def header(s):
 k='    size_t RGBBrightness('
 s=once(s,k,'    size_t GV5Exchange(const uint8_t* in, size_t length, uint8_t* out, size_t capacity);\n'+k)
 k='            , make_raw_endpoint("rgb_brightness", *this, &DummyRobot::RGBBrightness)'
 return once(s,k,k+'\n            , make_raw_endpoint("gv5_exchange", *this, &DummyRobot::GV5Exchange)')
def robot(s):
 s='#include "instances/gv5_ref.hpp"\n'+s
 i=s.index('void DummyHand::SetAngle(');j=s.index('uint32_t DummyRobot::CommandHandler::Push',i)
 s=s[:i]+'''// Legacy endpoints retained to keep the Fibre table stable. No angle or calibration frames.
void DummyHand::SetAngle(float) {}
void DummyHand::SetMaxCurrent(float v) { if(v==0.0f) gv5ref::disable(); }
void DummyHand::SetEnable(bool enable) { if(!enable) gv5ref::disable(); }

'''+s[j:]
 for fn in ['void DummyRobot::CommandHandler::EmergencyStop()', 'void DummyRobot::Reboot()', 'void DummyRobot::SetEnable(bool _enable)']:
  s=once(s,fn+'\n{',fn+'\n{\n    '+('if (!_enable) ' if '_enable' in fn else '')+'gv5ref::disable();')
 return s
def rx(s):
 k='    if (canCtx->handle->Instance == CAN1)\n    {'
 block='''
        if (rxHeader->IDE != CAN_ID_STD || rxHeader->RTR != CAN_RTR_DATA ||
            rxHeader->StdId > 0x7ff || rxHeader->DLC > 8) {
            ++idle_can::diag.invalidRx;
            return;
        }
        if ((rxHeader->StdId >> 7) == 7u) {
            if (!gv5ref::inbox.ingest(HAL_GetTick(),rxHeader->StdId,false,false,rxHeader->DLC,data))
                ++idle_can::diag.invalidRx;
            return;
        }
        if ((rxHeader->StdId >> 7) < 1u || (rxHeader->StdId >> 7) > idle_can::kJoints) {
            ++idle_can::diag.invalidRx;
            return;
        }'''
 return '#include "instances/gv5_ref.hpp"\n'+once(s,k,k+block)
def tx(s):
 return '#include "instances/gv5_ref.hpp"\n'+s+'''
// Use the same semaphore and completion paths as directed idle requests. Never block the motion loop.
bool gv5ref::try_send(const uint8_t* bytes){
    if(!bytes || can1Ctx.handle!=&hcan1 || !sem_can1_tx ||
       (HAL_CAN_GetError(&hcan1)&HAL_CAN_ERROR_BOF) || osSemaphoreAcquire(sem_can1_tx,0)!=osOK)return false;
    CAN_TxHeaderTypeDef h{};
    h.StdId=gv5::RX;h.IDE=CAN_ID_STD;h.RTR=CAN_RTR_DATA;h.DLC=8;
    uint8_t payload[8];for(int j=0;j<8;j++)payload[j]=bytes[j];
    uint32_t mailbox;
    if(HAL_CAN_AddTxMessage(&hcan1,&h,payload,&mailbox)==HAL_OK)return true;
    osSemaphoreRelease(sem_can1_tx);
    return false;
}
'''
def tick(s):
 k='        if (!tick) continue;  // never run motion/FK on a timeout'
 return '#include "instances/gv5_ref.hpp"\n'+once(s,k,k+'\n        gv5ref::age();')
def ascii_handler(s):
 s=once(s,'dummy.hand->SetAngle(30);','// Legacy OPEN has no actuator on this profile.')
 s=once(s,'dummy.hand->SetAngle(0);','// Legacy CLOSE has no actuator on this profile.')
 for val in ['"30 ok"','"0 ok"']:s=once(s,val,'"use gv5_exchange"')
 return s
def linker(s):
 # GNU Arm 12.3: these three init tables reside in Flash, not writable SRAM.
 for name in ('preinit_array','init_array','fini_array'):
  s,n=re.subn(r'(?m)^  [.]'+name+r' +:', '  .'+name+' (READONLY) :',s)
  if n!=1:raise ValueError('Link script drift')
 return s
def prepare():
 files=['Robot/instances/dummy_robot.h','Robot/instances/dummy_robot.cpp','UserApp/protocols/can_protocol.cpp',
        'Bsp/communication/interface_can.cpp','UserApp/main.cpp','UserApp/protocols/ascii_protocol.cpp','STM32F405RGTx_FLASH.ld']
 hashes={x:sha((ORIGINAL/x).read_bytes()) for x in files}
 if not re.search(r'motorJ\[6\]\s*=.*6, false, 1,', (ORIGINAL/files[1]).read_text(encoding='utf8')):
  raise ValueError('not a J6 direct-drive tree')
 for p in ['Robot/instances/gv5_ref.hpp','Robot/instances/gv5_ref.cpp','Robot/instances/gv5_wire.hpp']:
  if (ORIGINAL/p).exists():raise ValueError('unexpected existing GV5 integration')
 SRC.mkdir(exist_ok=True,parents=True)
 def omit(d,names):return {v for v in names if v in {'build','.git','__pycache__','host_tests','.idea','.cache'} or v.startswith('cmake-build')}
 shutil.copytree(ORIGINAL,SRC,ignore=omit,dirs_exist_ok=True)
 patch=''
 for fn,op in zip(files,[header,robot,rx,tx,tick,ascii_handler,linker]):patch+=edit(fn,op)
 for src in [R/'ref/gv5_ref.hpp',R/'ref/gv5_ref.cpp',R/'firmware/shared/gv5_wire.hpp']:
  name='Robot/instances/'+src.name
  shutil.copyfile(src,SRC/name)
  patch+=''.join(difflib.unified_diff([],src.read_text(encoding='utf8').splitlines(True),'/dev/null','b/'+name))
 (R/'ref/GV5-REF.patch').write_text(patch,encoding='utf8',newline='\n')
 assert all(sha((ORIGINAL/p).read_bytes())==h for p,h in hashes.items())
 (R/'reports/ref-inputs.json').write_text(json.dumps(hashes,indent=2),encoding='utf8')
 print('isolated copy',SRC,flush=True)
def build():
 env=os.environ.copy()
 tool=Path(env.get('ARM_GCC_BIN',str(Path.home()/'AppData/Local/Programs/arm-gnu-toolchain/12.3/bin')))
 env['PATH']=str(tool)+os.pathsep+env['PATH']
 def run(args,log):
  with (R/'work/logs'/log).open('w',encoding='utf8') as f:
   ret=subprocess.run(args,env=env,stdout=f,stderr=subprocess.STDOUT)
  if ret.returncode:
   print((R/'work/logs'/log).read_text(encoding='utf8',errors='replace')[-1800:]);raise SystemExit(ret.returncode)
 run(['cmake','-S',str(SRC),'-B',str(BUILD),'-G','Ninja','-DCMAKE_BUILD_TYPE=RelWithDebInfo','-DDUMMY_STANDBY_POWER=ON','-DDUMMY_RGB_RING=ON','-DDUMMY_DIRECTED_IDLE_CAN=ON'],'config-ref.txt')
 run(['cmake','--build',str(BUILD),'--parallel','2'],'build-ref.txt')
 target='Core-STM32F4-fw'
 data=(BUILD/(target+'.bin')).read_bytes()
 run([str(tool/'arm-none-eabi-objcopy.exe'),'-I','ihex','-O','binary',str(BUILD/(target+'.hex')),str(BUILD/'check.bin')],'objcopy-ref.txt')
 assert data==(BUILD/'check.bin').read_bytes()
 assert b'gv5_exchange' in data and b'stream_state' in data and b'rgb_brightness' in data
 for suffix in ['elf','bin','hex']:shutil.copyfile(BUILD/(target+'.'+suffix),dest/('GV5-REF-F405-review.'+suffix))
 (R/'reports/ref-build.json').write_text(json.dumps(dict(length=len(data),sha256=sha(data),verified=['HEX roundtrip','new endpoint literal','stream_state and RGB strings'],physical_test=False),indent=2))
 print('REF bin',len(data),sha(data))
if __name__=='__main__':
 prepare()
 if '--source-only' not in sys.argv:build()
