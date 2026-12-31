#include <cstdio>
#include <cstdint>
#include <initializer_list>
#include <cstdlib>
#include <cstring>
#include "bcan_controller.hpp"
using namespace bcan;
static unsigned ntest=0;
#define T(t) do{++ntest;if(!(t)){std::printf("FAIL %d: %s\n",__LINE__,#t);std::fflush(stdout);std::abort();}}while(0)
Profile profile(bool inverse=false){
 Profile p;p.approved=true;p.motor_ma=600;p.contact_ma=350;p.cut_ma=520;p.heartbeat=180;p.maxrpm=10;
 p.minmv=15000;p.maxmv=24000;p.model_dlc=7;p.version=0x010009;
 for(int j=0;j<7;j++)p.pts[j]={uint16_t(1100*j),uint16_t(8192+(inverse?-1:1)*(j-3)*2390)};
 return p;
}
Frame response(Code k,int32_t a,int32_t b=0){
 Frame f;f.d[0]=val(k);f.dlc=3;f.d[1]=uint8_t(a);
 auto putBE=[&](int n,int x){for(int i=0;i<n;i++)f.d[n-i]=uint8_t(uint64_t(int64_t(x))>>(i*8));f.dlc=uint8_t(n+2);};
 switch(k){
 case Code::Model:f.dlc=7;f.d[2]=1;f.d[3]=0;f.d[4]=9;f.d[5]=0x20;break;
 case Code::Power:f.dlc=6;f.d[1]=uint8_t(a>>8);f.d[2]=uint8_t(a);f.d[3]=uint8_t(b>>8);f.d[4]=uint8_t(b);break;
 case Code::Angle:putBE(6,a);break;
 case Code::Speed:case Code::Current:case Code::GroupId:case Code::Response:putBE(2,a);break;
 case Code::Error:case Code::Watchdog:putBE(4,a);break;
 case Code::Deviation:f.dlc=7;f.d[3]=100;f.d[5]=128;break;
 default:break;
 }
 return seal(f);
}
struct Model{
 bool on=false,stall=false,ignore=false,respond=true;
 int angle=8192,ma=120,voltage=22160,rpm=0;
 int moved=0,wrote=0,polls=0,off=0,stopped=0,maxstep=0,maxspeed=0;
 int version_byte=0x16,mode=5;
 Frame answer(Frame f){
  T(f.id==Node&&permitted(f.id,false,false,f.dlc,f.d,true));
  Code k=Code(f.d[0]?f.d[0]:f.d[1]);++polls;
  switch(k){
  case Code::Model:return response(k,version_byte);
  case Code::Mode:return response(k,mode);
  case Code::Current:return response(k,600);
  case Code::Rate:return response(k,3);
  case Code::Protect:case Code::Deviation:return response(k,1);
  case Code::Response:return response(k,0x0100);
  case Code::GroupId:return response(k,Group);
  case Code::Watchdog:return response(k,180);
  case Code::Angle:return response(k,angle);
  case Code::Power:return response(k,voltage,ma);
  case Code::Status:return response(k,1);
  case Code::Stall:return response(k,int(stall));
  case Code::Enabled:return response(k,int(on));
  case Code::Speed:return response(k,rpm);
  case Code::Enable:++wrote;on=f.d[1];if(!on)off++;return response(k,1);
  case Code::Relative:{
   ++wrote;T(on||!be(f.d+1));
   int dr=int(sint(f.d+4,3));if(dr==0)++stopped;
   else{++moved;if(mag(dr)>maxstep)maxstep=mag(dr);if(be(f.d+1)>maxspeed)maxspeed=be(f.d+1);if(!ignore)angle+=dr;}return response(k,1);
  }
  default:T(false);return {};
  }
 }
};
struct Fixture{
 Axis a;Model hw;uint32_t now;bool keep=true;uint8_t buf[30]={};
 Fixture(bool writes=true,bool rev=false,uint32_t start=0):a(profile(rev),writes),now(start){}
 uint16_t tag(){T(a.pack(now,Result::Read,buf,30)==30);T(check8(buf,29)==buf[29]);return le(buf+6);}
 void message(const Frame& f,bool drop=false){
  auto r=hw.answer(f);if(!drop)T(a.receive(now,r.id,false,false,r.dlc,r.d)||a.state()==Mode::Stopping||a.state()==Mode::Locked);
 }
 void run(int cycles,bool dropPower=false,bool bus=true,bool awake=true){
  for(int i=0;i<cycles;i++){
   now+=5;
   if(keep&&i%8==0&&a.state()>=Mode::Enabling&&a.state()<=Mode::Contact)
    T(a.command(now,Op::Keep,tag())==Result::Accepted);
   auto f=a.service(now,awake,bus);
   if(f.dlc)message(f,dropPower&&f.d[0]==0x38);
  }
 }
 void probe(){T(a.command(now,Op::Probe)==Result::Accepted);run(16);T(a.state()==Mode::Idle);}
 void arm(){
  probe();
  T(a.status().ok==CompleteMask&&a.status().recent(now));
  uint16_t q=tag();
  T(a.command(now,Op::Arm,q,2400)==Result::Denied);
  T(a.command(now,Op::Arm,q,3300)==Result::Accepted);
  T(a.command(now,Op::Arm,q,3300)==Result::Stale);run(9);
  T(a.state()==Mode::Ready&&hw.on);
 }
 void move(uint16_t goal,Op op=Op::Move){T(a.command(now,op,tag(),goal)==Result::Accepted);}
};
void vectors(){
 uint8_t wire1[]={0x38,0x57,0x83,0,0x0a},wire2[]={0x38,0x57,0x5d,0x01,0x8d};
 T(sum(1,wire1,5)==0x1d);T(sum(1,wire2,5)==0x7b);
 uint8_t pos[]={0xf4,2,0x58,2,0,0x40,0},neg[]={0xf4,2,0x58,2,0xff,0xc0,0};
 T(sum(1,pos,7)==0x91);T(sint(pos+4,3)==16384);
 // P.96 negative example prints 09 although the additive checksum is 10 (hex).
 T(sum(1,neg,7)==0x10);T(sint(neg+4,3)==-16384);
 T(query(Code::Angle).d[1]==0x21&&query(Code::Power).d[1]==0x28);
 T(query(Code::Enable).dlc==0&&relative(1050,2,2).dlc==0);
 for(bool rev:{true,false}){auto p=profile(rev);T(p.valid());
 for(unsigned j=0;j<=6600;j++)T(mag(int(p.map(p.map(j,true)))-int(j))<=1);
 p.pts[2].raw=0;T(!p.valid());}
 uint16_t old[]={0,1,7,0x23,0x323,0x381,0x382,0x3a3,0x3e0,Group,0x7ff};
 Reply q;
 auto a=response(Code::Angle,-16);
 T(parse(a.id,false,false,a.dlc,a.d,q)&&q.value==-16&&q.aux==16368);
 for(uint16_t k:old)T(!parse(k,false,false,a.dlc,a.d,q));
 T(!parse(Node,true,false,a.dlc,a.d,q)&&!parse(Node,false,true,a.dlc,a.d,q));
 for(auto c:{Code::Speed,Code::Angle,Code::Power,Code::Stall,Code::Mode,Code::Watchdog,Code::Model}){
  a=response(c,1,2);
  for(int j=0;j<a.dlc*8;j++){
   auto v=a;v.d[j/8]^=1<<(j%8);T(!parse(Node,false,false,a.dlc,v.d,q));
  }
 }
 auto cur=response(Code::Power,22350,242);
 T(parse(Node,false,false,6,cur.d,q)&&q.value==22350&&q.aux==242);
 cur.dlc=5;cur=seal(cur);T(!parse(Node,false,false,5,cur.d,q));
 for(auto w:{relative(-100,2,2),enable(true),enable(false),stop()}){
  T(!permitted(w.id,false,false,w.dlc,w.d,false));
  T(permitted(w.id,false,false,w.dlc,w.d,true));
 }
}
int main(){
 vectors();
 for(bool rev:{false,true}){
  Fixture a(true,rev,0xffffffb0u);a.arm();
  T(a.a.command(a.now,Op::Move,a.tag(),0)==Result::Denied);
  a.move(4600);a.run(64);T(a.a.state()==Mode::Ready&&a.hw.moved>0);
  T(mag(int(profile(rev).map(a.hw.angle))-4600)<30);
  a.move(1200,Op::Grasp);a.run(6);a.hw.ma=386;a.run(30);
  T(a.a.state()==Mode::Contact&&a.hw.stopped==1&&a.hw.on);
  T(a.a.command(a.now,Op::Grasp,a.tag(),100)==Result::Denied);
  a.hw.ma=130;a.move(5500);a.run(110);T(a.a.state()==Mode::Ready);
  a.a.shutdown();a.run(5);T(!a.hw.on&&a.a.state()==Mode::Cold);
 }
 {Fixture a;a.arm();a.move(3120,Op::Grasp);a.run(80);T(a.a.state()==Mode::Ready);T(a.hw.maxspeed<=2&&a.hw.maxstep<=64&&a.hw.moved>=5);}
 {Fixture a(false);a.probe();T(!a.a.authorized());T(a.a.command(a.now,Op::Arm,a.tag(),3300)==Result::Denied);a.run(500);T(a.hw.wrote==0&&a.hw.polls==15);}
 {Fixture a;a.hw.mode=2;a.probe();T(a.a.command(a.now,Op::Arm,a.tag(),3300)==Result::Denied);}
 {Fixture a;a.hw.version_byte=0x15;a.a.command(0,Op::Probe);a.run(15);T(a.a.state()==Mode::Locked&&a.hw.wrote==0);}
 {Fixture a;a.a.command(0,Op::Probe);a.run(25,true);T(a.a.status().ma==Unknown&&a.a.command(a.now,Op::Arm,a.tag(),3300)==Result::Denied);}
 {Fixture a;a.arm();a.keep=false;a.run(60);T(a.a.error()==Fault::Timeout&&!a.hw.on);}
 {Fixture a;a.arm();a.hw.stall=true;a.run(14);T(a.a.error()==Fault::Stall&&!a.hw.on);}
 {Fixture a;a.arm();a.hw.ma=530;a.run(12);T(a.a.error()==Fault::Overcurrent&&!a.hw.on);}
 {Fixture a;a.arm();a.hw.voltage=24400;a.run(12);T(a.a.error()==Fault::Supply&&!a.hw.on);}
 {Fixture a;a.arm();a.move(2000);a.hw.ignore=true;a.run(300);T(a.a.error()==Fault::NoMove&&!a.hw.on&&a.hw.moved==1);}
 {Fixture a;a.arm();a.run(30,true);T(a.a.error()==Fault::Missing&&!a.hw.on);}
 {Fixture a;a.arm();a.run(2,false,false);T(a.a.error()==Fault::Bus);a.run(5);T(!a.hw.on);}
 {Fixture a;a.arm();a.run(8,false,true,false);T(!a.hw.on&&a.a.state()==Mode::Locked);}
 {Fixture a;a.arm();a.hw.angle=100;a.run(12);T(a.a.error()==Fault::Position&&!a.hw.on);}
 {Fixture a;a.arm();a.move(2000,Op::Grasp);a.hw.ma=380;a.run(360);T(a.a.error()==Fault::ContactTime&&!a.hw.on);}
 {Fixture a;a.arm();a.move(3800);for(int j=0;j<9;j++){a.now+=5;auto f=a.a.service(a.now);if(f.dlc&&f.d[0]==0xf4){a.a.notSent(a.now);break;}if(f.dlc)a.message(f);}a.run(6);T(!a.hw.on&&a.a.error()==Fault::Bus);}
 std::printf("PASS checks=%u\n",ntest);return 0;
}
