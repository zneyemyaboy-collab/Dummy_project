// Entirely simulated. Never accesses board or USB. Synthetic calibration is not deployable.
#include "gv5_control.hpp"
#include <cstdlib>
#include <iostream>
#include <cmath>
#include <array>
#include <cstring>
using namespace gv5;
unsigned tests=0;
#define OK(q) do { ++tests; if(!(q)){ std::cerr<<"line "<<__LINE__<<" "<<#q<<" failed\n";std::exit(1);} }while(0)
Calibration fake(bool reverse=false){
 Calibration cal{};cal.commissioned=true;
 for(int i=0;i<7;i++){
  double theta=std::asin((11.*i-33.)/40.);
  cal.points[i]={uint16_t(i*1100),uint16_t(8192+std::round(theta*16384/(2*3.141592653589793))*(reverse?-1:1)),uint16_t(1500+std::round(theta*540)*(reverse?-1:1))};
 }
 return cal;
}
struct Bench{
 Calibration cal=fake();
 uint32_t t;
 Controller c;
 Inputs in;
 Bench(uint32_t first=0,bool drive=true):t(first),c(cal,drive,99){
  in.enc=in.analog=in.bus=true;in.angle=8192;in.adc=2048;in.raw=6000;
 }
 void step(unsigned n=1){while(n--)c.tick(++t,in);}
 Sample snap(){return c.report(t);}
 void ready(){
  step(260);auto s=snap();
  OK(s.state==State::Off&&!s.pwm&&(s.bits&DriveBuild));
  Cmd q{Op::Prepare,s.ticket,3300,100};
  OK(c.command(t,q));OK(!c.command(t,q));OK(!c.power());step(20);
  q={Op::Arm,snap().ticket,3300,100};
  OK(c.command(t,q));OK(c.power()&&!c.pwm());
 }
 void enabled(){
  ready();in.permit=true;in.pg=true;in.rail=5992;
  step(9);OK(!c.pwm());step();OK(c.pwm()==1500);
 }
};
void codec(){
 Cmd a{Op::Move,4321,3300,100},b;Frame f=a.encode();auto bytes=f.data;
 OK(Cmd::parse(f.id,false,false,8,bytes,b)&&b.op==Op::Move&&b.ticket==4321&&b.gap==3300&&b.lim==100);
 for(unsigned i=0;i<2048;i++)OK(Cmd::parse(i,false,false,8,bytes,b)==(i==RX));
 for(int l=0;l<=15;l++)OK(Cmd::parse(RX,false,false,l,bytes,b)==(l==8));
 for(int i=0;i<64;i++){bytes[i/8]^=1u<<(i%8);OK(!Cmd::parse(RX,false,false,8,bytes,b));bytes[i/8]^=1u<<(i%8);}
 OK(!Cmd::parse(RX,true,false,8,bytes,b));OK(!Cmd::parse(RX,false,true,8,bytes,b));
 OK(!Cmd::parse(RX,false,false,8,nullptr,b));
 for(auto q:{Cmd{Op::Prepare,1,6601,115},Cmd{Op::Arm,0,3300,100},Cmd{Op::Keep,1,2,0},Cmd{Op::Move,2,500,181},Cmd{Op::Clear,0,0,0},Cmd{Op::Off,1,0,0}})OK(!q.valid());
 Sample s;s.ticket=77;s.seq=255;s.angle=8192;s.gap=3100;s.ma=-12;s.peak=617;s.rail=5960;s.adc=2041;s.imon=22;s.raw=6011;s.pwm=1500;
 Receive r;
 auto ingest=[&](uint32_t now,unsigned n){Frame z=s.part(n);return r.ingest(now,z.id,false,false,8,z.data);};
 OK(!ingest(0,2));OK(ingest(1,0));OK(ingest(2,1));OK(!ingest(2,1));OK(!ingest(12,3));OK(!r.ready.valid);
 OK(ingest(100,0));s.seq=1;OK(!ingest(101,1));s.seq=255;
 OK(ingest(101,1));OK(ingest(102,2));OK(!r.ready.valid);OK(ingest(103,3));
 OK(r.ready.valid&&r.ready.at==100);OK(!ingest(104,0));OK(!ingest(105,3));
 uint8_t out[30]={};
 OK(r.ready.pack(109,Reply::Read,out,29)==0);OK(r.ready.pack(109,Reply::Read,out,30)==30);
 OK(out[0]==Wire&&u16(out+2)==9&&out[4]==255&&u16(out+8)==77&&u16(out+12)==8192&&u16(out+14)==3100&&int16_t(u16(out+16))==-12&&u16(out+18)==617&&u16(out+28)==1500);
 s.seq=0;s.ticket=99;for(unsigned i=0;i<4;i++)OK(ingest(0xfffffffeu+i,i));
 OK(r.ready.age(3)==5);r.expire(1002);OK(!r.ready.valid);
}
void sensor(){
 uint16_t raw;
 for(unsigned val=0;val<=65535;++val){
  unsigned c=0;for(unsigned bit=0;bit<16;++bit)c+=(val>>bit)&1;
  bool valid=val!=0&&(val&2)==0&&(c%2==0);
  OK(mt6816(uint16_t(val),raw)==valid);
  if(valid)OK(raw==(val>>2));
 }
 Calibration zero{};OK(!zero.valid());OK(zero.pulse(3300)==0);
 for(bool rev:{false,true}){
  auto cal=fake(rev);OK(cal.valid());
  for(auto x:cal.points){OK(cal.pulse(x.gap)==x.pulse);OK(cal.gap(x.angle)==x.gap);}
  for(unsigned i=0;i<=6600;i++){
   auto a=cal.pulse(i);OK(a>=950&&a<=2050);
   if(i)OK(rev?(a<=cal.pulse(i-1)):(a>=cal.pulse(i-1)));
  }
  OK(cal.gap(1)==Invalid&&cal.gap(16000)==Invalid&&cal.pulse(6601)==0);
  cal.points[4].angle=cal.points[2].angle;OK(!cal.valid());
 }
 ADCBlock sample{};Inputs x{};auto cal=fake();
 for(int adc=0;adc<=4095;adc++){
  for(auto& row:sample.values){row[0]=row[1]=row[2]=row[3]=adc;}
  sample.read(x,cal);
  OK(x.analog==(adc>=45&&adc<=4050));
  OK(x.adc==adc&&mag(x.ma)==x.peak);
  OK(std::abs(x.rail-adc*3300.0*9.2/4095)<.51);
  OK(std::abs(x.imon-adc*3300.0/4095/.47151)<.51);
 }
 Window w;Sample summary;
 for(int i=0;i<20;++i){
  x.analog=true;x.ma=i<10?500:-200;x.peak=i==8?990:500;
  w.push(x);
 }
 w.take(summary);OK(summary.ma==150&&summary.peak==990&&(summary.bits&AnalogOK));
 Sample partial;w.push(x);w.take(partial);OK(!(partial.bits&AnalogOK));
}
void dynamics(){
 Bench off(0,false);off.step(300);
 for(int i=0;i<1000;++i){
  const Sample s=off.snap();OK(!off.c.command(off.t,Cmd{Op::Prepare,s.ticket,3300,100}));
  off.step(20);OK(!off.c.power()&&!off.c.pwm());
 }
 Bench rolling(0xffffff00u);rolling.enabled();rolling.step(140);OK(rolling.c.error()==Fault::Expired&&!rolling.c.power());
 Bench a;a.enabled();auto ticket=a.snap().ticket;
 OK(!a.c.command(a.t,Cmd{Op::Move,ticket,3000,110}));
 OK(a.c.command(a.t,Cmd{Op::Move,ticket,4000,95}));
 OK(!a.c.command(a.t,Cmd{Op::Move,ticket,5000,95}));
 a.step(25);OK(a.c.pwm()==1515);
 a.step(28);OK(!a.c.command(a.t,Cmd{Op::Keep,a.snap().ticket,1,0}));
 auto k=a.snap().ticket;a.step(52);OK(!a.c.command(a.t,Cmd{Op::Keep,k,0,0}));
 OK(a.c.command(a.t,Cmd{Op::Off,0,0,0}));OK(!a.c.power()&&!a.c.pwm());
 a.step(2002);OK(a.c.error()==Fault::SupplyStuck);
 Bench b;b.enabled();b.in.peak=2250;b.step();OK(b.c.error()==Fault::Overcurrent&&!b.c.power());
 b.in.peak=0;b.in.pg=b.in.permit=false;b.in.rail=0;b.step(249);OK(!b.c.command(b.t,Cmd{Op::Clear,b.snap().ticket,0,0}));
 b.step();OK(b.c.command(b.t,Cmd{Op::Clear,b.snap().ticket,0,0}));OK(!b.c.power()&&b.c.status()==State::Off);
 Bench c;c.enabled();c.in.ma=1020;c.step(8);OK(c.c.error()==Fault::Overcurrent&&!c.c.pwm());
 Bench d;d.ready();d.step(4);OK(d.c.error()==Fault::Jumper);
 Bench e;e.ready();e.in.permit=true;e.step(71);OK(e.c.error()==Fault::NoPower);
 for(int i=0;i<8;i++){
  Bench f;f.enabled();
  switch(i){
   case 0:f.in.enc=false;break;
   case 1:f.in.bus=false;break;
   case 2:f.in.analog=false;break;
   case 3:f.in.flt=true;break;
   case 4:f.in.raw=6550;break;
   case 5:f.in.angle+=300;break;
   case 6:f.in.pg=false;break;
   case 7:++f.t;break;
  }
  f.step();OK(!f.c.power()&&f.c.error()!=Fault::None&&!f.c.pwm());
 }
 Bench g;g.enabled();OK(g.c.command(g.t,Cmd{Op::Move,g.snap().ticket,6500,100}));
 for(int i=0;i<15&&g.c.error()==Fault::None;++i){g.step(50);g.c.command(g.t,Cmd{Op::Keep,g.snap().ticket,0,0});}
 OK(g.c.error()==Fault::Stalled);
 Bench h;h.enabled();h.in.imon=950;h.step(82);OK(h.c.error()==Fault::Measure);
 Bench z;z.step(400);OK(z.c.command(z.t,Cmd{Op::Prepare,z.snap().ticket,3300,100}));z.step(501);OK(z.c.status()==State::Off&&!z.c.power());
}
void dummy_load(){
 Calibration k{};Controller fixture(k,false,12,true);Inputs in{};
 in.raw=6001;in.analog=true;in.adc=2048;
 uint32_t t=0;
 auto step=[&](unsigned n){while(n--){fixture.tick(++t,in);OK(!fixture.pwm());}};
 step(300);
 auto ticket=fixture.report(t).ticket;
 OK(!fixture.command(t,{Op::LoadOn,ticket,0x4c44,0xb1}));
 OK(!fixture.command(t,{Op::Prepare,ticket,3300,100}));
 OK(fixture.command(t,{Op::LoadPrepare,ticket,0x4c44,0xb1}));
 step(20);
 OK(fixture.command(t,{Op::LoadOn,fixture.report(t).ticket,0x4c44,0xb1}));
 in.pg=in.permit=true;in.rail=5935;in.ma=790;in.imon=822;in.peak=801;
 for(int i=0;i<99;i++){
  step(50);
  auto s=fixture.report(t);
  OK(!(s.bits&DriveBuild)&&!s.pwm&&fixture.power());
  OK(fixture.command(t,{Op::LoadHold,s.ticket,0x4c44,0xb1}));
 }
 step(50);OK(!fixture.power());OK(fixture.status()==State::Off);
 Controller m(k,false,12,false);
 for(int i=1;i<301;i++)m.tick(i,in);
 OK(!m.command(300,{Op::LoadPrepare,m.report(300).ticket,0x4c44,0xb1}));
 Bench b;b.step(300);
 OK(!b.c.command(b.t,{Op::LoadPrepare,b.snap().ticket,0x4c44,0xb1}));
}
int main(){
 codec();sensor();dynamics();dummy_load();
 std::cout<<"PASS "<<tests<<" assertions on host. 65536 encoder words, 4096 ADC codes, "
 "0..66 mm x 2, frame assembly, timeouts, lockouts, replay. No hardware.\n";
}
