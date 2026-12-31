#pragma once
#include "actuator.hpp"
namespace s62 {
using namespace gv5;
// A single-axis bench profile. Both mechanisms use less than one revolution.
// Force is not part of this interface. Logic permits rail power only with explicit measured calibration.
struct Point{uint16_t g=0,raw=0;};
struct Calibration{
 Type kind=Type::Step15;
 bool released=false;
 uint16_t vdda=3300,zero=2048,counts=1241,maMax=450,torque=110;
 Point map[7]{};
 bool valid()const{
  if(!released||vdda<3160||vdda>3430||zero<1790||zero>2280||maMax<100||maMax>650||
     counts<1100||counts>1370||torque<40||torque>220||map[0].g>600||map[6].g<6000||
     (kind!=Type::Step15&&kind!=Type::Servo9))return false;
  int dir=map[6].raw>map[0].raw?1:-1;
  for(int i=0;i<7;i++){
   if(map[i].raw<64||map[i].raw>(kind==Type::Servo9?4031:16319)||map[i].g>6600)return false;
   if(i){
    int dg=int(map[i].g)-map[i-1].g,da=dir*(int(map[i].raw)-map[i-1].raw);
    if(dg<200||dg>1500||da<=0)return false;
    if(kind==Type::Step15?(da*100<dg*170||da*100>dg*260):(da*100<dg*5||da*100>dg*11))return false;
   }
  }
  return true;
 }
 uint16_t translate(int q,bool rawToGap)const{
  if(!valid())return Invalid;
  for(int i=1;i<7;i++){
   int a=rawToGap?map[i-1].raw:map[i-1].g,b=rawToGap?map[i].raw:map[i].g;
   int x=rawToGap?map[i-1].g:map[i-1].raw,y=rawToGap?map[i].g:map[i].raw;
   if((q>=a&&q<=b)||(q<=a&&q>=b))return uint16_t(x+((q-a)*(y-x))/(b-a));
  }
  return Invalid;
 }
 uint16_t opening(uint16_t raw)const{return translate(raw,true);}
 uint16_t goal(uint16_t g)const{return translate(g,false);}
};
struct Input{
 bool b=false,bus=false,pg=false,permit=false,fl=false,sampled=false;
 uint16_t volt=0,rail=0,peak=0,adc=0,imon=0;
 int16_t ma=0;
};
inline Input readADC(const volatile uint16_t* p,const Calibration& cal){
 Input out;uint32_t sum[4]={};unsigned peak=0;bool valid=true;
 for(int n=0;n<8;n++){
  for(int j=0;j<4;j++){
   uint16_t v=*p++;sum[j]+=v;
   if(v>=4093||(j==3&&v<=2))valid=false;
   if(j==3){
    unsigned m=(magnitude(int(v)-cal.zero)*1000u+cal.counts/2u)/cal.counts;
    if(m>peak)peak=m;
   }
  }
 }
 for(auto& v:sum)v=(v+4u)>>3;
 out.volt=uint16_t((sum[1]*cal.vdda*92u+20475u)/40950u);
 out.rail=uint16_t((sum[2]*cal.vdda*92u+20475u)/40950u);
 out.adc=uint16_t(sum[3]);out.peak=uint16_t(peak);
 out.imon=uint16_t(((sum[0]*cal.vdda+2047u)/4095u)*10000u/6138u);
 out.ma=int16_t((int(out.adc)-cal.zero)*1000/int(cal.counts));
 out.sampled=valid;return out;
}
class Controller{
 const Calibration cal;
 const bool drive;
 Input in{};
 Axis ax{};
 Request pending=Request::None,next=Request::None;
 uint16_t nonce,amp=0,initGap=Invalid,goal=Invalid,maxPeak=0;
 uint32_t commandTime=0,issueTime=0,powerTime=0,lastFrame=0,lastTx=0,lastTick=0,stopAt=0;
 uint8_t seq=0;
 unsigned good=0,excess=0;
 State state=State::Off;
 Fault err=Fault::None;
 Op ack=Op::None;
 bool fresh=false,armed=false,preload=false;
 void consume(){
  fresh=false;nonce=uint16_t(nonce+103u);if(!nonce)nonce=1;
 }
 void down(){
  state=err==Fault::None?State::Off:State::Lockout;
  armed=false;preload=false;pending=next=Request::None;
  ax=Axis{};excess=good=amp=0;goal=initGap=Invalid;consume();
 }
 bool railExpected()const{return cal.kind==Type::Step15?in.volt>=13500&&in.volt<=16300:in.volt>=8150&&in.volt<=9850;}
 bool select()const{return in.b==(cal.kind==Type::Step15);}
 bool clean()const{return select()&&in.sampled&&in.bus&&!in.pg&&!in.permit&&in.rail<350&&railExpected()&&magnitude(in.ma)<70;}
public:
 explicit Controller(const Calibration& c,bool enabled=false,uint16_t seed=1):
  cal(c),drive(enabled&&c.valid()),nonce(seed?seed:1){}
 bool power()const{return state==State::Starting||state==State::On;}
 bool enabled()const{return armed;}
 Fault error()const{return err;}
 State status()const{return state;}
 Request waiting()const{return pending;}
 void trip(Fault f){if(err==Fault::None){err=f;ack=Op::None;down();}}
 bool command(uint32_t now,const Cmd& q){
  if(!q.valid())return false;
  if(q.op==Op::Off){down();ack=q.op;return true;}
  if(!fresh||q.ticket!=nonce||now-issueTime>=NewCmdAge||now-lastTick>1)return false;
  if(q.op==Op::Clear){
   if(state!=State::Lockout||good<250||!clean())return false;
   err=Fault::None;down();ack=q.op;return true;
  }
  if(!drive||err!=Fault::None)return false;
  switch(q.op){
   case Op::Prepare:
    if(state!=State::Off||good<250||!clean()||q.lim*10u>cal.maMax||cal.goal(q.gap)==Invalid)return false;
    initGap=q.gap;amp=q.lim*10u;state=State::Prepared;break;
   case Op::Arm:
    if(state!=State::Prepared||now-commandTime>500||!clean()||q.gap!=initGap||q.lim*10u!=amp)return false;
    state=State::Starting;powerTime=now;next=Request::Identity;break;
   case Op::Keep:if(!power()||now-commandTime>=Lease)return false;break;
   case Op::Move:
    if(!armed||state!=State::On||now-commandTime>=Lease||q.lim*10u>amp||cal.goal(q.gap)==Invalid||
       pending!=Request::None||next!=Request::None||!ax.updated||now-lastFrame>=55)return false;
    amp=q.lim*10u;goal=cal.goal(q.gap);
    // Absolute targets are valid only inside the single measured segment. Do not renew the stall deadline.
    if(!stopAt)stopAt=now;
    next=Request::Move;break;
   default:return false;
  }
  ack=q.op;commandTime=now;consume();return true;
 }
 void tick(uint32_t now,const Input& s){
  in=s;if(s.peak>maxPeak)maxPeak=s.peak;
  if(now-lastTick!=1&&lastTick)trip(Fault::Scheduler);
  lastTick=now;
  if(!power()){
   if(clean()){if(good<999)good++;}else good=0;
   stopAt=0;
   if(state==State::Prepared&&(!clean()||now-commandTime>500))down();
   if((s.permit||s.rail>=650||s.pg)&&good==0){if(++excess>2500)trip(Fault::SupplyStuck);}else excess=0;
   return;
  }
  if(!drive||!select()||!railExpected()||in.rail>(in.b?16800:10350)){trip(Fault::RawSupply);return;}
  if(now-commandTime>=Lease){trip(Fault::Expired);return;}
  if(!in.bus){trip(Fault::Bus);return;}
  if(!in.sampled){trip(Fault::SampleADC);return;}
  if(!in.permit&&now-powerTime>4){trip(Fault::Jumper);return;}
  if((in.fl||!in.pg||s.rail<(in.b?12500:7700))&&now-powerTime>95){trip(Fault::DriverFault);return;}
  if(s.peak>860){trip(Fault::Overcurrent);return;}
  if(magnitude(s.ma)>amp){if(++excess>=7){trip(Fault::Overcurrent);return;}}else excess=0;
  if(pending!=Request::None&&now-lastTx>23){trip(Fault::Sensor);return;}
  if(state==State::Starting&&now-powerTime>1050){trip(Fault::NoPower);return;}
  if(armed&&now-lastFrame>66){trip(Fault::Sensor);return;}
  if(stopAt&&now-stopAt>6200){trip(Fault::Stalled);return;}
 }
 Packet transmit(uint32_t now){
  if(!power()||!drive||pending!=Request::None||now-powerTime<420||now-lastTx<3||!in.pg||in.fl||!in.permit)return {};
  if(next==Request::None&&armed&&now-lastFrame>=18)next=Request::Position;
  if(next==Request::None)return {};
  auto q=request(cal.kind,next,ax,goal,cal.torque);
  if(!q.size){trip(Fault::Travel);return {};}
  pending=next;next=Request::None;lastTx=now;return q;
 }
 bool receive(uint32_t now,const Packet& q){
  if(!power()||pending==Request::None)return false;
  if(now-lastTx>23){trip(Fault::Sensor);return false;}
  const auto r=pending;
  auto v=ax;
  if(cal.kind==Type::Step15&&q.size==5&&q.bytes[0]==0xfb&&q.bytes[1]==1&&q.bytes[2]==0xf5&&
    q.bytes[3]==2&&q.bytes[4]==sum8(q.bytes,4)&&r!=Request::Move)return false;
  if(!parse(cal.kind,r,q,v)){trip(Fault::Sensor);return false;}
  pending=Request::None;
  switch(r){
   case Request::Identity:next=Request::Setup;break;
   case Request::Setup:next=Request::Position;break;
   case Request::Position:{
    if(cal.opening(v.raw)==Invalid||(ax.updated&&magnitude(int(v.raw)-ax.raw)>(in.b?750u:85u))){trip(Fault::Travel);return false;}
    if(ax.updated&&in.b&&(int(v.raw)-ax.raw!=v.count-ax.count)){trip(Fault::Travel);return false;}
    ax=v;lastFrame=now;
    if(!armed){
     if(magnitude(int(cal.opening(v.raw))-initGap)>85){trip(Fault::Travel);return false;}
     goal=v.raw;next=Request::Hold;
    }else if(magnitude(int(cal.opening(v.raw))-cal.opening(goal))<=85)stopAt=0;
    break;
   }
   case Request::Hold:preload=!in.b;next=preload?Request::Rate:Request::Enable;break;
   case Request::Rate:next=Request::Move;break;
   case Request::Move:next=preload?Request::Enable:Request::Position;preload=false;break;
   case Request::Enable:next=Request::Ready;break;
   case Request::Ready:armed=true;state=State::On;next=Request::Position;break;
   default:trip(Fault::Sensor);return false;
  }
  return true;
 }
 Sample report(uint32_t now){
  if(fresh&&now-issueTime>=40)consume();
  if(!fresh){fresh=true;issueTime=now;}
  Sample s{};s.ticket=nonce;s.ack=ack;s.state=state;s.fault=err;s.seq=++seq;
  s.bits=(drive?DriveBuild|Calibrated:0)|(in.sampled?AnalogOK:0)|(in.pg?RailOK:0)|(power()?PowerCommand:0)|(armed?PortActive:0);
  if(ax.updated&&now-lastFrame<66&&power()){
   s.bits|=EncoderOK;s.angle=ax.raw;s.gap=cal.opening(ax.raw);
   if(goal!=Invalid&&magnitude(int(s.gap)-cal.opening(goal))<=85)s.bits|=NearTarget;
  }
  s.ma=in.ma;s.peak=maxPeak;s.raw=in.volt;s.rail=in.rail;s.adc=in.adc;s.imon=in.imon;
  s.device=in.b?2:1;maxPeak=0;
  return s;
 }
};
}
