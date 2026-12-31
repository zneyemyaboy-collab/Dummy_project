"""Compile and exercise the real REF CAN callback + Fibre handler using in-memory transport stubs, no peripherals."""
from pathlib import Path
import subprocess,os,sys
base=Path(__file__).resolve().parents[2]
out=base/'work/hostmock'
s=base/'work/ref-source'
out.mkdir(exist_ok=True,parents=True)
assert (s/'Robot/instances/gv5_ref.cpp').read_bytes()==(base/'ref/gv5_ref.cpp').read_bytes()
assert (s/'Robot/instances/gv5_wire.hpp').read_bytes()==(base/'firmware/shared/gv5_wire.hpp').read_bytes()
for f in ['communication.hpp','common_inc.h','dummy_robot.h','instances/idle_can_poll.h']:
 p=out/f;p.parent.mkdir(exist_ok=True);p.write_text('// standalone stub header\n')
for v,w in [('Robot/instances/gv5_ref.cpp','gv5_ref.cpp'),('UserApp/protocols/can_protocol.cpp','can_protocol.cpp')]:
 (out/w).write_bytes((s/v).read_bytes())
pre=r'''
#include <cstdlib>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cassert>
#include "instances/gv5_ref.hpp"
#define DUMMY_DIRECTED_IDLE_CAN 1
#define DUMMY_STANDBY_POWER 1
#define DUMMY_RGB_RING 1
enum {DISABLE=0,CAN1=1,CAN2=2,CAN_ID_STD=0,CAN_RTR_DATA=0};
uint32_t tickCount;uint32_t HAL_GetTick(){return tickCount;}
int mask=0;uint32_t __get_PRIMASK(){return mask;}
void __disable_irq(){mask=1;} void __set_PRIMASK(uint32_t i){mask=i;}
struct CAN_TxHeaderTypeDef {uint32_t StdId,ExtId,IDE,RTR,DLC,TransmitGlobalTime;};
using CAN_RxHeaderTypeDef=CAN_TxHeaderTypeDef;
struct Handle{int Instance;};struct CAN_context{Handle*handle;};
namespace idle_can{
 constexpr unsigned kJoints=6; struct Axis {unsigned n=0;void onReply(){++n;}};
 struct {unsigned invalidRx=0;Axis axis[6];}diag;
}
struct StandbyPower {enum Status {Awake,Asleep}; Status current=Awake;Status status(){return current;}};
struct Axis {int temperature=0;int angle=0;void UpdateAngleCallback(float f,int){angle=int(f);}};
class DummyRobot{
 public:StandbyPower standbyPower{};Axis* motorJ[7]{};unsigned updates=0;
 void UpdateJointAnglesCallback(){++updates;}
 size_t GV5Exchange(const uint8_t*,size_t,uint8_t*,size_t);
};
DummyRobot dummy;bool sending=true;int tx=0;
namespace gv5ref{bool try_send(const uint8_t* d){
 gv5::Cmd q;assert(gv5::Cmd::parse(gv5::RX,false,false,8,d,q));++tx;return sending;
}}
#include "gv5_ref.cpp"
#include "can_protocol.cpp"
'''
post=r'''
int main(){
 using namespace gv5;
 assert(txHeader.DLC==8u);
 Axis motors[7];for(int j=0;j<7;++j)dummy.motorJ[j]=motors+j;
 Handle h{CAN1};CAN_context c{&h};CAN_RxHeaderTypeDef hdr{};
 uint8_t data[8]={0},o[30]={};
 for(unsigned id=0;id<2048;++id){
  hdr.StdId=id;hdr.DLC=8;unsigned before=dummy.updates;
  OnCanMessage(&c,&hdr,data);
  if((id>>7)==0||(id>>7)>6)assert(dummy.updates==before);
 }
 hdr.StdId=0x3a3;hdr.DLC=8;unsigned old=dummy.updates;
 OnCanMessage(&c,&hdr,data);hdr.StdId=0x3a5;OnCanMessage(&c,&hdr,data);
 assert(dummy.updates==old);
 hdr.StdId=(6<<7)|0x23;hdr.DLC=5;float value=12.5f;memcpy(data,&value,4);
 OnCanMessage(&c,&hdr,data);assert(dummy.updates==old+1&&motors[6].angle==12);
 hdr.DLC=3;OnCanMessage(&c,&hdr,data);assert(dummy.updates==old+1);
 auto x=[&](Cmd q){
  auto f=q.encode();
  assert(dummy.GV5Exchange(f.data,8,o,sizeof(o))==30);assert(!mask);
  return Reply(o[1]);};
 assert(x({Op::Query,0,0,0})==Reply::Queued && u16(o+2)==Invalid);
 assert(x({Op::Prepare,1,3300,100})==Reply::Stale);
 Sample sample{};sample.seq=2;sample.angle=8222;sample.ticket=222;sample.ma=-97;sample.peak=321;
 auto inject=[&](uint32_t ms){for(int i=0;i<4;i++){
  tickCount=ms+i;
  auto f=sample.part(i);hdr.StdId=f.id;hdr.DLC=8;OnCanMessage(&c,&hdr,f.data);
 }};
 inject(100);
 assert(x({Op::Prepare,sample.ticket,3300,100})==Reply::Rejected);
 assert(x({Op::LoadPrepare,sample.ticket,0x4c44,0xb1})==Reply::Queued);
 assert(u16(o+12)==8222&&int16_t(u16(o+16))==-97&&u16(o+18)==321);
 assert(dummy.updates==old+1);
 sample.seq++;sample.ticket++;sample.bits=DriveBuild|Calibrated|EncoderOK|AnalogOK;
 inject(120);
 assert(x({Op::LoadPrepare,sample.ticket,0x4c44,0xb1})==Reply::Rejected);
 assert(x({Op::Prepare,sample.ticket,3300,100})==Reply::Queued);
 dummy.standbyPower.current=StandbyPower::Asleep;
 assert(x({Op::Move,sample.ticket,4400,100})==Reply::Rejected);
 assert(x({Op::Off,0,0,0})==Reply::Queued);
 dummy.standbyPower.current=StandbyPower::Awake;sending=false;
 assert(x({Op::Keep,sample.ticket,0,0})==Reply::Busy);
 tickCount=120+NewCmdAge;assert(x({Op::Keep,sample.ticket,0,0})==Reply::Stale);
 assert(dummy.GV5Exchange(data,7,o,30)==30&&Reply(o[1])==Reply::Rejected);
 assert(dummy.GV5Exchange(data,8,o,28)==0);
 tickCount=1300;gv5ref::age();assert(!gv5ref::inbox.ready.valid);
 printf("PASS real REF dispatcher and gv5_exchange with simulated timing and transport, all 2048 CAN IDs, queue expiry and standby checks.\n");
}
'''
(out/'test.cpp').write_text(pre+post,encoding='utf8')
exe=out/'test.exe'
subprocess.run(['g++','-O2','-std=c++17','-static','-Wall','-Wextra','-Werror','-I'+str(out),'-I'+str(s/'Robot'),'-I'+str(s/'UserApp'),str(out/'test.cpp'),'-o',str(exe)],check=True)
txt=subprocess.check_output([str(exe)],text=True)
(base/'reports/ref-handler-test.txt').write_text(txt,encoding='utf8')
print(txt)
