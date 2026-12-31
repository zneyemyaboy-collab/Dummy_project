#include <initializer_list>
#include <cstdlib>
#include "control.hpp"
#include <cmath>
#include <cstdio>
#include <cassert>
#include <cstring>
using namespace s62;
static int tests=0;
#define TEST(t) do{tests++;if(!(t)){std::printf("line %d failed: %s\n",__LINE__,#t);std::fflush(stdout);std::abort();}}while(0)
Calibration calibration(Type k){
 Calibration a;a.kind=k;a.released=true;
 for(int i=0;i<=6;i++){
  const double g=i*11.;
  auto r=k==Type::Servo9?(2048+std::asin((g/2.-9.8)/45)*4096/(2.*3.141592654)):(8192-(g-33.)*16384/(24*3.141592654));
  a.map[i]={uint16_t(g*100),uint16_t(round(r))};
 }
 return a;
}
Packet dxReply(uint8_t*payload,unsigned n){
 uint8_t d[40]={};if(n)std::memcpy(d+1,payload,n);
 return dxl(0x55,d,n+1);
}
Packet stepReply(Request r,uint16_t raw){
 uint8_t buf[7]={};Packet q;
 switch(r){
 case Request::Identity:buf[0]=0x15;q=mks(0x40,buf,5);break;
 case Request::Position:buf[4]=uint8_t(raw>>8);buf[5]=uint8_t(raw);q=mks(0x31,buf,6);break;
 case Request::Setup:case Request::Ready:buf[0]=r==Request::Ready;q=mks(0x3a,buf,1);break;
 case Request::Move:buf[0]=1;q=mks(0xf5,buf,1);break;
 default:buf[0]=1;q=mks(0xf3,buf,1);
 }
 q.bytes[0]=0xfb;q.bytes[q.size-1]=sum8(q.bytes,q.size-1);return q;
}
Packet reply(Type k,Request r,uint16_t raw){
 if(k==Type::Step15)return stepReply(r,raw);
 uint8_t data[32]={};switch(r){
  case Request::Identity:put(data,1220);data[7]=1;data[8]=1;data[11]=5;return dxReply(data,12);
  case Request::Position:put(data,0xfff6);put(data+6,raw);put(data+18,91);data[20]=32;return dxReply(data,21);
  case Request::Setup:case Request::Ready:data[4]=2;data[0]=r==Request::Ready;return dxReply(data,7);
  default:return dxReply(data,0);
 }
}
void wiretest(){
 auto f=mks(0x31);
 uint8_t m[]={0xfa,1,0x31,0x2c};
 TEST(f.size==4&&!std::memcmp(f.bytes,m,4));
 f=absMove(16384,600,2);
 uint8_t a[]={0xfa,1,0xf5,2,0x58,2,0,0,0x40,0,0x8c};
 TEST(f.size==11&&!std::memcmp(f.bytes,a,11));
 f=dxl(1,nullptr,0);
 uint8_t ping[]={0xff,0xff,0xfd,0,1,3,0,1,0x19,0x4e};
 TEST(f.size==10&&!std::memcmp(f.bytes,ping,10));
 uint8_t buf[21]={0xff,0xff,0xfd};put(buf+6,1234);put(buf+18,90);
 auto q=dxReply(buf,21);Axis response;
 TEST(q.size==33&&decodeServo(Request::Position,q.bytes,q.size,response)&&response.raw==1234);
 Packet s=stepReply(Request::Position,4095);
 for(int i=3;i<9;i++)s.bytes[i]=0xff;
 s.bytes[9]=sum8(s.bytes,9);
 TEST(decodeStep(Request::Position,s.bytes,10,response)&&response.raw==16383&&response.count==-1);
 for(Type k:{Type::Servo9,Type::Step15})for(Request op:{Request::Identity,Request::Setup,Request::Ready,Request::Position,Request::Move}){
   auto p=reply(k,op,1251);Axis v;
   TEST(parse(k,op,p,v));
   for(unsigned n=0;n<p.size;n++){
    auto corrupted=p;corrupted.bytes[n]^=0x10;TEST(!parse(k,op,corrupted,v));
    auto shortq=p;shortq.size=n;TEST(!parse(k,op,shortq,v));
   }
 }
 auto w=Cmd{Op::Move,12,3300,50}.encode();Cmd recv;
 TEST(Cmd::parse(w.id,false,false,8,w.data,recv));
 TEST(!Cmd::parse(w.id,true,false,8,w.data,recv));
 TEST(!Cmd::parse(0x3d0,false,false,8,w.data,recv));
 TEST(!Cmd::parse(w.id,false,true,8,w.data,recv));
 for(unsigned j=0;j<64;j++){auto c=w;c.data[j/8]^=1u<<(j&7);TEST(!Cmd::parse(c.id,false,false,8,c.data,recv));}
}
void adc(){
 uint16_t a[32];
 for(unsigned j=0;j<8;j++){a[4*j]=100;a[4*j+1]=2023;a[4*j+2]=2000;a[4*j+3]=2296;}
 Input i=readADC(a,Calibration{});
 TEST(i.sampled&&i.ma==199&&i.peak==200&&i.volt>14950&&i.volt<15050);
 a[3]=0;TEST(!readADC(a,Calibration{}).sampled);
}
void cycle(Type k,int failure){
 auto cfg=calibration(k);TEST(cfg.valid());
 const bool b=k==Type::Step15;
 for(int g=0;g<=6600;g+=5){
  auto a=cfg.opening(cfg.goal(uint16_t(g)));
  TEST(a!=Invalid&&magnitude(int(a)-g)<(b?3:16));
 }
 auto bad=cfg;bad.map[1].raw=bad.map[0].raw;TEST(!bad.valid());
 Controller c(cfg,failure!=4);
 Input i;i.bus=i.sampled=true;i.volt=b?15000:9000;i.b=b;
 if(failure==5)i.b=!b;
 for(unsigned t=1;t<=300;t++)c.tick(t,i);
 auto token=c.report(300).ticket;
 auto prepare=Cmd{Op::Prepare,token,3300,45};
 if(failure==4||failure==5){TEST(!c.command(300,prepare));TEST(!c.power());return;}
 TEST(c.command(300,prepare));
 TEST(!c.command(300,prepare));
 c.tick(301,i);token=c.report(301).ticket;
 TEST(!c.command(301,Cmd{Op::Arm,token,3350,45}));
 TEST(c.command(301,Cmd{Op::Arm,token,3300,45}));
 i.permit=i.pg=true;i.rail=i.volt;
 uint16_t feedback=cfg.goal(failure==6?2500:3300);
 for(uint32_t t=302;t<=950;t++){
  c.tick(t,i);
  if(!c.power())break;
  if(t%50==0&&failure!=1)TEST(c.command(t,Cmd{Op::Keep,c.report(t).ticket,0,0}));
  auto p=c.transmit(t);
  if(p.size&&failure!=2){
   auto pending=c.waiting();
   auto q=reply(k,pending,feedback);
   auto r=c.receive(t,q);
   if(failure!=6)TEST(r);
  }
  if(t==850&&failure!=6){
   auto s=c.report(t);TEST(s.state==State::On&&s.device==(b?2:1));
   TEST(!c.command(t,Cmd{Op::Move,s.ticket,3410,55}));
   TEST(c.command(t,Cmd{Op::Move,s.ticket,3410,35}));
   feedback=cfg.goal(3410);
  }
  if(t>871&&failure==3)i.ma=400;
 }
 if(failure==0){
  auto s=c.report(950);TEST(c.enabled()&&s.state==State::On&&magnitude(int(s.gap)-3410)<16);
  Receive r;
  for(int j=0;j<4;j++){auto f=s.part(j);TEST(r.ingest(950+j,f.id,false,false,8,f.data));}
  TEST(r.ready.valid);
  uint8_t packed[30];TEST(r.ready.pack(953,Reply::Read,packed,30)==30&&packed[0]==0x71&&u16(packed+28)==(b?2:1));
  TEST(c.command(950,Cmd{Op::Off,0,0,0}));TEST(!c.power());return;
 }
 TEST(!c.power()&&c.status()==State::Lockout);
 if(failure==1)TEST(c.error()==Fault::Expired);
 if(failure==2)TEST(c.error()==Fault::Sensor);
 if(failure==3)TEST(c.error()==Fault::Overcurrent);
 if(failure==6)TEST(c.error()==Fault::Travel);
}
int main(){
 wiretest();adc();
 for(auto k:{Type::Servo9,Type::Step15})for(int f=0;f<=6;f++)cycle(k,f);
 std::printf("offline checks: %d\n",tests);
}
