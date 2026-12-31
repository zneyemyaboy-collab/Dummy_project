// Only compile using guard.py. The injected source age must never enter a commissioning file.
#define main fx_main
#include "control_test.cpp"
#undef main
int main(){
 unsigned untrusted=0,ok=0;
 for(int tail=0;tail<256;tail++){
  Fixture x;auto p=profile();p.model_dlc=6;p.version=0x100;x.a=Axis(p,true);
  T(!x.a.authorized());T(x.a.command(0,Op::Probe)==Result::Accepted);
  x.now=5;auto f=x.a.service(x.now);T(f.d[0]==0x40);
  Frame v;v.dlc=6;v.d[0]=0x40;v.d[1]=0x16;v.d[2]=1;v.d[3]=0;v.d[4]=uint8_t(tail);v=seal(v);
  T(x.a.receive(x.now,v.id,false,false,v.dlc,v.d));x.run(16);
  T(x.a.state()==Mode::Idle&&x.a.status().ok==32766);
  T(x.a.command(x.now,Op::Arm,x.tag(),3300)==Result::Denied);
  T(x.hw.wrote==0);
  T(x.a.details(x.buf,30)==30&&x.buf[3]==6&&x.buf[5]==1&&x.buf[4]==0&&int(x.buf[7])==tail&&!x.buf[28]);
 }
 for(int age=0;age<=1001;age++)for(bool inv:{false,true}){
    Fixture x(true,inv,0xffffff40u);auto p=profile(inv);p.sourceAgeMs=age;x.a=Axis(p,true);
    if(age==0||age>int(MaxAge)){
     T(!x.a.authorized());x.probe();T(x.a.command(x.now,Op::Arm,x.tag(),3300)==Result::Denied);x.run(64);
     T(!x.hw.wrote&&!x.hw.moved);++untrusted;continue;
    }
    T(x.a.authorized());x.arm();x.move(1800,Op::Grasp);
    for(int i=0;i<18&&!x.hw.moved;i++)x.run(1);
    T(x.hw.moved==1);x.hw.ma=380;
    for(int i=0;i<45&&!x.hw.stopped;i++)x.run(1);
    T(x.hw.stopped==1&&x.a.state()==Mode::Touch);
    const uint32_t start=x.now;
    for(int i=0;i<45&&x.a.state()==Mode::Touch;i++)x.run(1);
    T(x.a.state()==Mode::Contact&&x.now-start>uint32_t(age+25)&&x.hw.moved==1);
    while(x.now-start<1495u)x.run(1);
    T(x.a.state()==Mode::Contact&&x.a.error()==Fault::OK);
    x.run(1);T(x.now-start==1500u&&x.a.error()==Fault::ContactTime);
    x.run(5);T(!x.hw.on&&x.a.state()==Mode::Locked);
    ++ok;
 }
 std::printf("age sweep allowed=%u rejected=%u deadline from initial stop ACK checks=%u\n",ok,untrusted,ntest);
}
