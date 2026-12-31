"""Build against the live project files in an isolated directory. Never touches USB/CAN or a programmer."""
from pathlib import Path
import hashlib,re,shutil,json,os,subprocess,difflib,argparse
R=Path(__file__).resolve().parents[1]
ORIGINAL=R.parent/'K230_Dummy_USB/firmware/dummy-ref-core-fw'
SRC=R/'work/ref-source';BUILD=R/'work/ref-build'
DEST=R/'output/firmware'
def sha(x):return hashlib.sha256(x).hexdigest()
def once(s,k,v):
 if s.count(k)!=1:raise ValueError('unexpected source variant '+k[:65])
 return s.replace(k,v)
def validate(p,full=False):
 if p.get('origin')!='MEASURED_28D_CAN' or not p.get('unit') or any(p.get(k) is not True for k in
  ['address_audited','boot_disarmed','no_auto_home','contact_tested','voltage_tested','limit_tested','heartbeat_tested','direction_tested','physical_cutoff','current_38_verified','no_wrap']):raise ValueError('unconfirmed commissioning profile')
 def integer(k,lo,hi):
  a=p[k]
  if type(a)!=int or not lo<=a<=hi:raise ValueError(k)
  return a
 a=integer('motor_ma',100,1500);b=integer('contact_ma',30,a-1);c=integer('cut_ma',b+1,a)
 h=integer('heartbeat_ms',120,250);v=integer('rpm',1,12);lo=integer('min_mv',12000,23999);hi=integer('max_mv',lo+1,24000)
 dlc=integer('model_dlc',6,7);version=integer('fw',1,65535 if dlc==6 else 16777215)
 rows=p['knots']
 if len(rows)!=7 or any(len(r)!=2 or not all(type(t)==int for t in r)for r in rows):raise ValueError('seven measured points')
 if rows[0][0]>400 or rows[-1][0]<6200:raise ValueError('insufficient travel')
 d=1 if rows[-1][1]>rows[0][1] else -1
 for i,(g,r) in enumerate(rows):
  if not (0<=g<=6600 and 64<=r<16320):raise ValueError('gap/count bounds')
  if i:
   dg=g-rows[i-1][0];dr=d*(r-rows[i-1][1])
   if not (300<=dg<=1400 and 175*dg<=dr*100<=255*dg):raise ValueError('non-monotone or incorrect ratio')
 if full:
  if p.get('joint_system_verified')is not True or not isinstance(p['j6_reverse'],bool) or p['j6_ratio']!=50:raise ValueError('requires J6 validation')
  integer('j6_lo',-359,-1);integer('j6_hi',1,359)
 return ('#pragma once\n#include "bcan_controller.hpp"\nnamespace bc_profile{\nconstexpr bcan::Profile p{true,'+
  ','.join(map(str,(a,b,c,h,v,lo,hi,version,dlc)))+',{'+','.join('{%d,%d}'%tuple(r) for r in rows)+'}};\nconstexpr bool writes=true;\n}\n')
def header(s):
 k='    size_t RGBBrightness('
 s=once(s,k,'    size_t BCanExchange(const uint8_t* in, size_t length, uint8_t* out, size_t capacity);\n'+k)
 k='            , make_raw_endpoint("rgb_brightness", *this, &DummyRobot::RGBBrightness)'
 return once(s,k,k+'\n            , make_raw_endpoint("bcan_exchange", *this, &DummyRobot::BCanExchange)')
def robot(s,cfg):
 opts='true, 50, -90, 90' if not cfg else '%s, 50, %d, %d'%('true' if cfg['j6_reverse'] else 'false',cfg['j6_lo'],cfg['j6_hi'])
 s=once(s,'new CtrlStepMotor(_hcan, 6, false, 1, -720, 720);','new CtrlStepMotor(_hcan, 6, '+opts+'); // Verify Mini8 direction, cable limits and zero before use')
 s=once(s,'0.052f, 0.0625f);','0.052f, 0.0956f); // Mini8 output only. TCP from external tool transform')
 s='#include "instances/bcan_ref.hpp"\n'+s
 i=s.index('void DummyHand::SetAngle(');j=s.index('uint32_t DummyRobot::CommandHandler::Push',i)
 s=s[:i]+'''// Disable legacy 0x381/0x382/0x383 actuator frames; use typed bcan_exchange.
void DummyHand::SetAngle(float) {}
void DummyHand::SetMaxCurrent(float i) { if(i<=0)bc_ref::disable(); }
void DummyHand::SetEnable(bool on) { if(!on)bc_ref::disable(); }

'''+s[j:]
 for fn in ['void DummyRobot::CommandHandler::EmergencyStop()', 'void DummyRobot::Reboot()', 'void DummyRobot::SetEnable(bool _enable)']:
  s=once(s,fn+'\n{',fn+'\n{\n    '+('if (!_enable) ' if '_enable' in fn else '')+'bc_ref::disable();')
 return s
def rx(s):
 k='    if (canCtx->handle->Instance == CAN1)\n    {'
 return '#include "instances/bcan_ref.hpp"\n'+once(s,k,k+'''
        // Full arbitration-ID match before six-axis node decoding.
        if(rxHeader->IDE!=CAN_ID_STD || rxHeader->RTR!=CAN_RTR_DATA ||
           rxHeader->StdId>0x7ff || rxHeader->DLC>8 || !data) {
            ++idle_can::diag.invalidRx; return;
        }
        if(rxHeader->StdId==bcan::Node){
            bc_ref::rx(rxHeader->StdId,false,false,rxHeader->DLC,data);
            return;
        }
        if ((rxHeader->StdId>>7)<1u || (rxHeader->StdId>>7)>idle_can::kJoints ||
            ((rxHeader->StdId&0x7fu)!=0x23u && (rxHeader->StdId&0x7fu)!=0x25u)){
            ++idle_can::diag.invalidRx;return;
        }''')
def tx(s):
 return '#include "instances/bcan_ref.hpp"\n#include "instances/bcan_profile.hpp"\n'+s+'''
// Never wait on a joint CAN mailbox. Verify that an intervening stop has not cancelled the command.
bool bc_ref::send(const bcan::Frame& q){
    if(!bcan::permitted(q.id,false,false,q.dlc,q.d,bc_profile::writes) ||
       can1Ctx.handle!=&hcan1||!sem_can1_tx||
       (HAL_CAN_GetError(&hcan1)&(HAL_CAN_ERROR_BOF|HAL_CAN_ERROR_EPV))||
       osSemaphoreAcquire(sem_can1_tx,0)!=osOK)return false;
    CAN_TxHeaderTypeDef h{};h.StdId=q.id;h.IDE=CAN_ID_STD;h.RTR=CAN_RTR_DATA;h.DLC=q.dlc;
    uint8_t payload[8]={};for(unsigned j=0;j<q.dlc;j++)payload[j]=q.d[j];
    uint32_t box=0,prev=__get_PRIMASK();__disable_irq();
    bool good=bc_ref::node.awaiting()==bcan::Code(q.d[0]?q.d[0]:q.d[1]) &&
              HAL_CAN_AddTxMessage(&hcan1,&h,payload,&box)==HAL_OK;
    __set_PRIMASK(prev);
    if(!good)osSemaphoreRelease(sem_can1_tx);
    return good;
}
'''
def tick(s):
 k='        if (!tick) continue;  // never run motion/FK on a timeout'
 return '#include "instances/bcan_ref.hpp"\n'+once(s,k,k+'\n        bc_ref::tick(dummy.standbyPower.status()==StandbyPower::Awake);')
def ascii_handler(s):
 s=once(s,'dummy.hand->SetAngle(30);','// no legacy gripper motion')
 s=once(s,'dummy.hand->SetAngle(0);','// no legacy gripper motion')
 for v in ['"30 ok"','"0 ok"']:s=once(s,v,'"use bcan_exchange"')
 return s
def linker(s):
 for name in ('preinit_array','init_array','fini_array'):
  s,n=re.subn(r'(?m)^  [.]'+name+r' +:', '  .'+name+' (READONLY) :',s)
  if n!=1:raise ValueError('unexpected linker script')
 return s
def hal_guard(s,mode):
 k='HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *pHeader, uint8_t aData[], uint32_t *pTxMailbox)\n{'
 # HAL-level containment ensures even legacy commands cannot address the 28D via 0 or group aliases.
 guard='''
  /* Single-board B-CAN integration. No broadcast at ID=0. No CAN configuration writes. */
  if (!pHeader || !hcan || !aData || pHeader->IDE!=CAN_ID_STD ||
      pHeader->RTR!=CAN_RTR_DATA || pHeader->StdId>0x7ffu || pHeader->DLC>8u) return HAL_ERROR;
  if (hcan->Instance==CAN1) {
    uint32_t bc_id=pHeader->StdId;
    if (bc_id==0x3f0u) {
      uint8_t bc_op=aData[0], bc_sum=0xf0u;
      unsigned bc_n=(unsigned)pHeader->DLC;
      if(bc_n<2u)return HAL_ERROR;
      for(unsigned bc_j=0;bc_j+1u<bc_n;bc_j++)bc_sum+=aData[bc_j];
      if(bc_sum!=aData[bc_n-1])return HAL_ERROR;
      if(!((bc_n==2u && (bc_op==0x31||bc_op==0x32||bc_op==0x38||bc_op==0x39||
            bc_op==0x3a||bc_op==0x3e||bc_op==0x40||bc_op==0xf1)) ||
           (bc_n==3u && bc_op==0u && (aData[1]==0x82||aData[1]==0x83||aData[1]==0x88||
            aData[1]==0x8a||aData[1]==0x8c||aData[1]==0x8d||aData[1]==0x98||aData[1]==0x9d))@WRITE@))return HAL_ERROR;
    }else if(@OTHER@)return HAL_ERROR;
  }@CAN2@
'''
 write=' || (bc_n==3u&&bc_op==0xf3u&&aData[1]<=1u) || (bc_n==8u&&bc_op==0xf4u&&aData[1]==0&&aData[2]<=12u&&aData[3]<=10u)'
 return once(s,k,k+guard.replace('@WRITE@',write if mode!='observe' else '').replace('@OTHER@',
  'bc_id==0u || (bc_id>>7)>6u' if mode=='arm' else '(bc_id>>7)<1u || (bc_id>>7)>6u || (bc_id&127u)!=0x23u').replace('@CAN2@','' if mode=='arm' else ' else return HAL_ERROR;'))
def prepare(mode='observe',cfg=None):
 if mode!='observe' and not cfg:raise ValueError('required measured profile')
 files=['Robot/instances/dummy_robot.h','Robot/instances/dummy_robot.cpp','UserApp/protocols/can_protocol.cpp','Bsp/communication/interface_can.cpp','UserApp/main.cpp','UserApp/protocols/ascii_protocol.cpp','STM32F405RGTx_FLASH.ld','Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c']
 generated=validate(cfg,mode=='arm') if mode!='observe' else (R/'ref/bcan_profile.hpp').read_text('utf8')
 assert mode!='observe' or 'bool writes=false' in generated
 hashes={x:sha((ORIGINAL/x).read_bytes())for x in files}
 for n in ('bcan_ref.hpp','bcan_ref.cpp','bcan_controller.hpp','bcan_wire.hpp','bcan_profile.hpp'):
  if (ORIGINAL/'Robot/instances'/n).exists():raise ValueError('this base has already been modified')
 SRC.mkdir(parents=True,exist_ok=True)
 def omit(d,names):return {v for v in names if v in {'build','.git','__pycache__','host_tests','.idea','.cache'} or v.startswith('cmake-build')}
 shutil.copytree(ORIGINAL,SRC,ignore=omit,dirs_exist_ok=True)
 patch=''
 def update(f,s):
  nonlocal patch
  path=SRC/f
  old=(ORIGINAL/f).read_text('utf8') if (ORIGINAL/f).exists() else ''
  if s==old:raise ValueError(f)
  path.write_text(s,encoding='utf8',newline='\n')
  patch+=''.join(difflib.unified_diff(old.splitlines(True),s.splitlines(True),'a/'+f if old else '/dev/null','b/'+f))
 for fn,op in zip(files,[header,lambda s:robot(s,cfg if mode=='arm' else None),rx,tx,tick,ascii_handler,linker,lambda s:hal_guard(s,mode)]):
  update(fn,op((SRC/fn).read_text('utf8')))
 for x in ('ref/bcan_ref.hpp','ref/bcan_ref.cpp','firmware/bcan_controller.hpp','firmware/bcan_wire.hpp'):
  update('Robot/instances/'+Path(x).name,(R/x).read_text('utf8'))
 update('Robot/instances/bcan_profile.hpp',generated)
 DEST.mkdir(exist_ok=True,parents=True)
 (DEST/f'BCAN-REF-{mode}.patch').write_text(patch,encoding='utf8',newline='\n')
 assert hashes=={x:sha((ORIGINAL/x).read_bytes())for x in files}
 (R/'reports/ref-inputs.json').write_text(json.dumps(hashes,indent=2),encoding='utf8')
 print('Isolated build:',mode,flush=True)
def build(mode='observe'):
 env=os.environ.copy()
 tool=Path(env.get('ARM_GCC_BIN',str(Path.home()/'AppData/Local/Programs/arm-gnu-toolchain/12.3/bin')))
 env['PATH']=str(tool)+os.pathsep+env['PATH']
 def run(args,log):
  with (R/'work/logs'/log).open('w',encoding='utf8')as f:ret=subprocess.run(args,env=env,stdout=f,stderr=subprocess.STDOUT)
  if ret.returncode:
   print((R/'work/logs'/log).read_text(encoding='utf8',errors='replace')[-2100:]);raise SystemExit(ret.returncode)
 run(['cmake','-S',str(SRC),'-B',str(BUILD),'-G','Ninja','-DCMAKE_BUILD_TYPE=RelWithDebInfo','-DDUMMY_STANDBY_POWER=ON','-DDUMMY_RGB_RING=ON','-DDUMMY_DIRECTED_IDLE_CAN=ON'],'config-ref.txt')
 run(['cmake','--build',str(BUILD),'--parallel','2'],'build-ref.txt')
 target='Core-STM32F4-fw'
 data=(BUILD/(target+'.bin')).read_bytes()
 run([str(tool/'arm-none-eabi-objcopy.exe'),'-I','ihex','-O','binary',str(BUILD/(target+'.hex')),str(BUILD/'check.bin')],'objcopy-ref.txt')
 assert data==(BUILD/'check.bin').read_bytes()
 assert b'bcan_exchange' in data and b'stream_state' in data and b'rgb_brightness' in data and b's62_exchange' not in data
 assert int.from_bytes(data[:4],'little') in range(0x20000000,0x20040001)
 assert 0x08000001<=int.from_bytes(data[4:8],'little')<0x08000000+len(data) and data[4]&1
 for ext in ['hex','bin','elf']:shutil.copyfile(BUILD/(target+'.'+ext),DEST/('BCAN-REF-'+mode+'.'+ext))
 (R/'reports'/('ref-'+mode+'.json')).write_text(json.dumps(dict(bytes=len(data),sha256=sha(data),arm_writes_blocked=mode!='arm',gripper_writes_blocked=mode=='observe',endpoint='bcan_exchange',validated=['vector table','hex roundtrip','expected endpoint in image'],real_hardware=False),indent=2),encoding='utf8')
 print('PASS',len(data),sha(data))
if __name__=='__main__':
 arg=argparse.ArgumentParser();arg.add_argument('--mode',choices=['observe','bench','arm'],default='observe')
 arg.add_argument('--calibration',type=Path);arg.add_argument('--source-only',action='store_true')
 x=arg.parse_args()
 prepare(x.mode,json.loads(x.calibration.read_text('utf-8-sig')) if x.calibration else None)
 if not x.source_only:build(x.mode)
