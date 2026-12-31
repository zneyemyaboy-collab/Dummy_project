"""Host-only integration test built from current REF source. No hardware I/O."""
from pathlib import Path
import subprocess,tempfile
out=Path(__file__).resolve().parent
ref=out.parents[2]/'K230_Dummy_USB/firmware/dummy-ref-core-fw/Robot/instances'
s=(ref/'dummy_robot.cpp').read_text(encoding='utf-8-sig')
h=(ref/'dummy_robot.h').read_text(encoding='utf-8-sig')
h=h[h.index('class DummyHand\n'):h.index('class DummyRobot\n')]
h=h[:h.index('auto MakeProtocolDefinitions')]+h[h.index('private:'):]
s=s[s.index('DummyHand::DummyHand'):s.index('}',s.index('void DummyHand::SetEnable'))+1]
before=r"""
#include "hand7_rx.hpp"
#include <cassert>
#include <cstdio>
using namespace hand7;
struct CAN_HandleTypeDef {};
struct CAN_TxHeaderTypeDef { uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime; };
constexpr unsigned CAN_ID_STD=0,CAN_RTR_DATA=0,DISABLE=0;
auto get_can_ctx(CAN_HandleTypeDef* x){return x;}
Request last{};
int sends=0;
void CanSendMessage(CAN_HandleTypeDef*,uint8_t *b,CAN_TxHeaderTypeDef *f){
   last=parse(f->StdId,f->IDE,f->RTR,f->DLC,b); ++sends;
}
"""
after=r"""
int main(){
 DummyHand hand(nullptr,7);
 int checks=0;
 auto expect=[&](Kind k,float x){assert(last.kind==k && last.value==x); ++checks;};
 hand.SetEnable(false);expect(Kind::Limit,0);
 hand.SetEnable(true);expect(Kind::Limit,0.7f);
 for(int i=-1;i<=301;i++){hand.SetAngle(float(i)/10);expect(Kind::Angle,i<0?0:i>300?30:float(i)/10);}
 for(int i=-1;i<=101;i++){hand.SetMaxCurrent(float(i)/100);expect(Kind::Limit,i<0?0:i>100?1:float(i)/100);}
 hand.SetAngle(NAN);expect(Kind::Unknown,0);
 assert(sends==checks);
 uint8_t b[]={0,0,0,0,0xab,0xcd,0xef,0xff};
 for(unsigned id=0;id<2048;id++){
   last=parse(id,false,false,8,b);
   expect(id==0x381?Kind::Limit:id==0x382?Kind::Angle:Kind::Unknown,0);
 }
 for(int l=0;l<16;l++)if(l!=8){last=parse(0x382,false,false,l,b);expect(Kind::Unknown,0);}
 last=parse(0x382,true,false,8,b);expect(Kind::Unknown,0);
 last=parse(0x382,false,true,8,b);expect(Kind::Unknown,0);
 last=parse(0x382,false,false,8,nullptr);expect(Kind::Unknown,0);
 float invalid[]={-1.f,31.f,NAN,INFINITY,-INFINITY};
 for(float val:invalid){memcpy(b,&val,4);last=parse(0x382,false,false,8,b);expect(Kind::Unknown,0);}
 printf("PASS %d checks, including %d simulated REF frames. No motor, CAN hardware or ESP32 involved.\n",checks,sends);
}
"""
with tempfile.TemporaryDirectory(dir=out) as d:
 p=Path(d)/'test.cpp'
 p.write_text(before+h+s+after,encoding='utf8')
 subprocess.run(['g++','-std=c++20','-Wall','-Wextra','-Werror','-I',str(out),str(p),'-o',str(p.with_suffix('.exe'))],check=True)
 msg=subprocess.check_output([str(p.with_suffix('.exe'))],text=True)
 print(msg)
 (out/'test_result.txt').write_text(msg,encoding='utf8')
