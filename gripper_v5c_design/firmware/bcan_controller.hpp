#pragma once
#include "bcan_wire.hpp"
// A supervised axis, not a safety controller. The actuator's fast loops run on the 28D.
namespace bcan {
enum class Mode:uint8_t{Cold,Scan,Idle,Enabling,Ready,Moving,Touch,Contact,Stopping,Locked};
enum class Fault:uint8_t{OK,Protocol,Missing,Identity,Profile,Bus,Stale,Position,Overcurrent,Stall,Timeout,Supply,Unexpected,NoMove,ContactTime,Limit,Config};
enum class Op:uint8_t{Read=0,Probe=1,Arm=2,Move=3,Grasp=4,Keep=5,Off=6,Clear=7};
enum class Result:uint8_t{Read,Accepted,Denied,Stale,Invalid};
struct Knot{uint16_t gap=0,raw=0;};
struct Profile {
 bool approved=false;
 uint16_t motor_ma=0,contact_ma=0,cut_ma=0,heartbeat=0;
 uint16_t maxrpm=0,minmv=0,maxmv=0;
 uint32_t version=0;
 uint8_t model_dlc=0;
 Knot pts[7]{};
 bool valid() const{
  if(!approved||motor_ma<100||motor_ma>1500||contact_ma<30||cut_ma<=contact_ma||cut_ma>motor_ma||
     heartbeat<120||heartbeat>250||maxrpm==0||maxrpm>12||minmv<12000||maxmv>24000||maxmv<=minmv||
     !version||(model_dlc!=6&&model_dlc!=7)||(model_dlc==6?version>0xffff:version>0xffffff)||
     pts[0].gap>400||pts[6].gap<6200)return false;
  const int sign=pts[6].raw>pts[0].raw?1:-1;
  for(unsigned i=0;i<7;i++){
   if(pts[i].gap>6600||pts[i].raw<64||pts[i].raw>=16320)return false;
   if(i){
    int g=int(pts[i].gap)-pts[i-1].gap,r=(int(pts[i].raw)-pts[i-1].raw)*sign;
    if(g<300||g>1400||r*100<175*g||r*100>255*g)return false;
   }
  }
  return true;
 }
 uint16_t map(uint16_t x,bool inverse=false)const{
  if(!valid())return Unknown;
  for(unsigned i=1;i<7;i++){
   int a=inverse?pts[i-1].gap:pts[i-1].raw,b=inverse?pts[i].gap:pts[i].raw;
   int c=inverse?pts[i-1].raw:pts[i-1].gap,d=inverse?pts[i].raw:pts[i].gap;
   if((x>=a&&x<=b)||(x<=a&&x>=b))return uint16_t(c+(int(x)-a)*(d-c)/(b-a));
  }
  return Unknown;
 }
};
inline int mag(int n){return n<0?-n:n;}
constexpr uint32_t Lease=150,MaxAge=70,ReplyMs=22;
constexpr uint16_t CompleteMask=0x7fff;
constexpr Code configList[]={Code::Model,Code::Mode,Code::Current,Code::Protect,Code::Rate,
 Code::Response,Code::GroupId,Code::Watchdog,Code::Deviation};
constexpr Code sampleList[]={Code::Angle,Code::Power,Code::Enabled,Code::Stall,Code::Speed,Code::Status};
inline int channel(Code c){
 for(int j=0;j<9;j++)if(configList[j]==c)return j;
 for(int j=0;j<6;j++)if(sampleList[j]==c)return j+9;
 return -1;
}
struct Status{
 uint16_t ok=0,raw=Unknown,mv=Unknown,ma=Unknown,configured=Unknown,model=0,verfmt=0;
 uint32_t version=0;
 uint8_t state=0;
 int32_t count=0;
 int16_t rpm=0;
 bool stall=false,active=false;
 uint16_t group=Unknown,hb=Unknown,devtime=Unknown,devcount=Unknown;
 uint8_t profileMode=255,protect=255,rate=255,devon=255;
 uint16_t response=Unknown;
 uint32_t seen[6]={};
 bool recent(uint32_t now)const{
  if((ok&0x7e00u)!=0x7e00u)return false;
  for(unsigned j=0;j<6;j++)if(now-seen[j]>MaxAge)return false;
  return true;
 }
 uint16_t age(uint32_t now)const{
  uint32_t m=0;
  if((ok&0x7e00u)!=0x7e00u)return Unknown;
  for(unsigned j=0;j<6;j++)if(now-seen[j]>m)m=now-seen[j];
  return m>65534?65534:uint16_t(m);
 }
};
class Axis{
 Profile p;
 bool drive;
 uint16_t expected=Unknown,goal=Unknown,token=1;
 uint32_t issued=0,lastCmd=0,txn=0,lastTx=0,lastPoll=0,started=0,segment=0,contactAt=0,lastTick=0;
 bool tokenValid=false,armed=false,grasp=false,needAck=false,queued=false,hasTick=false;
 bool waitingProgress=false;
 int32_t mark=0;int32_t need=0;
 uint8_t configuration=0,sample=0,contactSamples=0,settled=0,stopStage=0;
 Code pending=Code::None;
 Mode mode=Mode::Cold;
 Fault fault=Fault::OK;
 Status stat;
 uint8_t seq=0,missed=0;
 void invalidate(){token=uint16_t(token+109u);if(!token)token=1;tokenValid=false;}
 bool active()const{return armed||mode==Mode::Enabling||mode==Mode::Touch;}
 bool conditions(uint32_t now)const{
  return stat.ok==CompleteMask&&stat.recent(now)&&stat.mv>=p.minmv&&stat.mv<=p.maxmv&&stat.ma<p.cut_ma&&
     !stat.stall&&stat.state==1&&mag(stat.rpm)<=1&&p.map(stat.raw)!=Unknown;
 }
 void reset(){
  stat=Status{};mode=Mode::Cold;fault=Fault::OK;pending=Code::None;
  goal=expected=Unknown;configuration=sample=contactSamples=settled=stopStage=0;
  armed=waitingProgress=grasp=needAck=queued=false;invalidate();
 }
 void abortMotion(Fault f){
  if(f!=Fault::OK&&fault==Fault::OK)fault=f;
  if(mode==Mode::Stopping)return;
  bool cancel=active()&&drive;
  pending=Code::None;queued=false;stopStage=0;waitingProgress=false;armed=false;
  goal=Unknown;needAck=false;
  mode=cancel?Mode::Stopping:(fault==Fault::OK?Mode::Cold:Mode::Locked);
  invalidate();
 }
 void missing(uint32_t now){
  if(missed!=255)missed++;
  if(mode==Mode::Stopping){
   if(fault==Fault::OK)fault=Fault::Missing;
   if(stopStage>=2){mode=Mode::Locked;}else stopStage++;
   pending=Code::None;return;
  }
  if(active()){abortMotion(Fault::Missing);return;}
  int bit=channel(pending);if(bit>=0)stat.ok&=uint16_t(~(1u<<bit));
  if(pending==Code::Model){fault=Fault::Identity;mode=Mode::Locked;}
  else if(pending==Code::Power){stat.ma=Unknown;stat.mv=Unknown;}
  else if(pending==Code::Angle)stat.raw=Unknown;
  pending=Code::None;lastTx=now;
 }
 void startScan(uint32_t now){
  reset();mode=Mode::Scan;missed=0;lastTx=now-6;lastPoll=now;
 }
 void assess(uint32_t now){
  if(!active())return;
  if(stat.stall){abortMotion(Fault::Stall);return;}
  if(stat.mv<p.minmv||stat.mv>p.maxmv){abortMotion(Fault::Supply);return;}
  if(stat.ma>=p.cut_ma){abortMotion(Fault::Overcurrent);return;}
  if(p.map(stat.raw)==Unknown){abortMotion(Fault::Position);return;}
  if(armed&&(!stat.active||stat.state==0||stat.state>4)){abortMotion(Fault::Unexpected);return;}
  if(mode==Mode::Moving&&now-started>14000){abortMotion(Fault::Timeout);return;}
  if(mode==Mode::Contact&&now-contactAt>=1500){abortMotion(Fault::ContactTime);return;}
 }
 Frame nextRead(){Code k=sampleList[sample];sample=uint8_t((sample+1u)%6u);return query(k);}
 Frame plan(uint32_t now){
  if(mode==Mode::Stopping){
   if(!stopStage)return stop();
   if(stopStage==1)return enable(false);
   return query(Code::Enabled);
  }
  if(mode==Mode::Touch)return stop();
  if(mode==Mode::Enabling)return needAck?query(Code::Enabled):enable(true);
  if(mode==Mode::Scan){
   if(configuration<9)return query(configList[configuration++]);
   if(configuration<15){configuration++;return nextRead();}
   mode=Mode::Idle;
   // Explicit scans only. No idle traffic to defeat a board heartbeat timeout.
   return {};
  }
  if(!armed)return {};
  if(mode!=Mode::Moving||sample!=0)return nextRead();
  if(!stat.recent(now)){abortMotion(Fault::Stale);return {};}
  if(waitingProgress){
   const int32_t done=stat.count-mark;
   if((need>0&&done< -26)||(need<0&&done>26)||mag(done)>mag(need)+75){abortMotion(Fault::Position);return {};}
   if(stat.state!=1||mag(stat.rpm)>1||mag(done-need)>38){
    if(now-segment>1250)abortMotion(Fault::NoMove);
    return nextRead();
   }
   waitingProgress=false;
  }
  const int32_t delta=int(p.map(goal,true))-int(stat.raw);
  if(mag(delta)<=38){
   if(++settled>=2){mode=Mode::Ready;grasp=false;goal=Unknown;}
   return nextRead();
  }
  if(stat.state!=1||mag(stat.rpm)>1)return nextRead();
  settled=0;
  // Last ~2.2 mm of a supervised grip: cap each advance to ~0.295 mm
  // of aperture. This is a step bound, not an accuracy claim.
  const bool finish=grasp&&mag(delta)<=480;
  int span=finish?64:(grasp?240:896);
  if(grasp&&stat.ma>=p.contact_ma)return nextRead();
  int32_t step=delta>span?span:(delta< -span?-span:delta);
  mark=stat.count;need=step;segment=now;
  const uint16_t speedCap=finish?2u:(grasp?5u:12u);
  return relative(step,p.maxrpm>speedCap?speedCap:p.maxrpm,2);
 }
public:
 explicit Axis(const Profile& c=Profile{},bool writes=false):p(c),drive(c.valid()&&writes){}
 const Status& status()const{return stat;}
 Mode state()const{return mode;}
 Fault error()const{return fault;}
 bool authorized()const{return drive;}
 Code awaiting()const{return pending;}
 void shutdown(){if(mode!=Mode::Stopping)abortMotion(Fault::OK);}
 void failBus(){if(mode!=Mode::Cold&&mode!=Mode::Locked)abortMotion(Fault::Bus);}
 Result command(uint32_t now,Op op,uint16_t ticket=0,uint16_t position=0,bool awake=true){
  if(op==Op::Read)return !ticket&&!position?Result::Read:Result::Invalid;
  if(op==Op::Off){
   if(ticket||position)return Result::Invalid;
   shutdown();return Result::Accepted;
  }
  if(!awake)return Result::Denied;
  if(op==Op::Probe){
   if(ticket||position)return Result::Invalid;
   if(mode!=Mode::Idle&&mode!=Mode::Cold)return Result::Denied;
   startScan(now);return Result::Accepted;
  }
  if(!tokenValid||now-issued>=55||ticket!=token)return Result::Stale;
  if(op==Op::Clear){
   if(position||mode!=Mode::Locked||armed)return Result::Denied;
   reset();return Result::Accepted; // No remote reset, calibration or stall clear.
  }
  if(!drive||fault!=Fault::OK)return Result::Denied;
  if(op==Op::Arm){
   if(mode!=Mode::Idle||stat.active||!conditions(now)||p.map(position,true)==Unknown||
      mag(int(p.map(stat.raw))-position)>55||stat.ma>=p.contact_ma)return Result::Denied;
   expected=position;mode=Mode::Enabling;needAck=false;
  }else if(op==Op::Keep){
   if(position||!active()||now-lastCmd>=Lease)return Result::Denied;
  }else if(op==Op::Move||op==Op::Grasp){
   if(!armed||!stat.active||now-lastCmd>=Lease||!stat.recent(now)||stat.stall||stat.ma>=p.cut_ma||
      position<100||position>6500||p.map(position,true)==Unknown)return Result::Denied;
   if(mode!=Mode::Ready&&mode!=Mode::Contact)return Result::Denied;
   if(mode==Mode::Contact&&(op!=Op::Move||int(position)<int(p.map(stat.raw))+100))return Result::Denied;
   if(op==Op::Grasp&&position>=p.map(stat.raw))return Result::Denied;
   goal=position;started=now;grasp=op==Op::Grasp;mode=Mode::Moving;
   waitingProgress=false;settled=contactSamples=0;
  }else return Result::Invalid;
  lastCmd=now;invalidate();return Result::Accepted;
 }
 // One outstanding request. service() is called in the control task, never in the CAN ISR.
 Frame service(uint32_t now,bool awake=true,bool bus=true){
  if(hasTick&&now-lastTick>26&&active())abortMotion(Fault::Stale);
  hasTick=true;lastTick=now;
  if(!awake||!bus){
   if(mode==Mode::Scan){fault=Fault::Bus;mode=Mode::Locked;pending=Code::None;}
   else if(active())abortMotion(Fault::Bus);
  }
  if(active()&&now-lastCmd>=Lease)abortMotion(Fault::Timeout);
  if(armed&&!stat.recent(now))abortMotion(Fault::Stale);
  if(pending!=Code::None&&now-txn>=ReplyMs)missing(now);
  if(!bus||pending!=Code::None||now-lastTx<5)return {};
  if(mode==Mode::Scan&&now-lastPoll>440){abortMotion(Fault::Timeout);return {};}
  assess(now);
  Frame f=plan(now);
  if(!f.dlc)return {};
  if(!permitted(f.id,false,false,f.dlc,f.d,drive)){abortMotion(Fault::Protocol);return {};}
  pending=Code(f.d[0]?f.d[0]:f.d[1]);lastTx=txn=now;queued=true;return f;
 }
 void notSent(uint32_t now){
  if(!queued)return;
  queued=false;
  if(mode==Mode::Stopping){
   if(now-txn>=ReplyMs)missing(now); // frame was never queued; do not advance a move
   else{pending=Code::None;if(fault==Fault::OK)fault=Fault::Bus;}
  }else abortMotion(Fault::Bus);
 }
 bool receive(uint32_t now,uint32_t id,bool ext,bool rtr,unsigned dlc,const uint8_t*d){
  if(id!=Node||!d||!dlc||pending==Code::None||d[0]!=val(pending)||now-txn>=ReplyMs)return false;
  Reply q;
  if(!parse(id,ext,rtr,dlc,d,q)){
   if(active())abortMotion(Fault::Protocol);
   return false;
  }
  pending=Code::None;queued=false;++seq;
  if(mode==Mode::Stopping){
   if((stopStage<2&&q.value!=1&&!(stopStage==0&&q.value==2))||(stopStage==2&&q.value!=0)){
    if(fault==Fault::OK)fault=Fault::Unexpected;
   }
   if(stopStage==2){
    stat.active=q.value!=0;mode=fault==Fault::OK?Mode::Cold:Mode::Locked;
   }else stopStage++;
   return true;
  }
  if(q.code==Code::Enable){
   if(mode!=Mode::Enabling||q.value!=1){abortMotion(Fault::Unexpected);return false;}
   needAck=true;return true;
  }
  if(q.code==Code::Relative){
   if(q.value!=1&&q.value!=2){abortMotion(Fault::Limit);return false;}
   if(mode==Mode::Touch){mode=Mode::Contact;contactAt=now;waitingProgress=false;sample=0;}
   else if(mode==Mode::Moving){waitingProgress=true;sample=0;}
   else{abortMotion(Fault::Unexpected);return false;}
   return true;
  }
  const int k=channel(q.code);if(k<0)return false;
  bool accept=true;
  switch(q.code){
   case Code::Model:
    stat.model=uint16_t(q.value);stat.version=uint32_t(q.aux);stat.verfmt=q.fmt;
    if((q.value&15)!=6){abortMotion(Fault::Identity);return false;}
    accept=q.value==0x16 && (q.fmt&255)==0x20 && (!drive||(stat.version==p.version&&(q.fmt>>8)==p.model_dlc));break;
   case Code::Mode:stat.profileMode=uint8_t(q.value);accept=q.value==5;break;
   case Code::Current:stat.configured=uint16_t(q.value);accept=q.value>0&&q.value<=3000&&(!drive||q.value==p.motor_ma);break;
   case Code::Protect:stat.protect=uint8_t(q.value);accept=q.value==1;break;
   case Code::Rate:stat.rate=uint8_t(q.value);accept=q.value==3;break;
   case Code::Response:stat.response=uint16_t(q.value);accept=q.value==0x0100;break;
   case Code::GroupId:stat.group=uint16_t(q.value);accept=q.value==Group;break;
   case Code::Watchdog:stat.hb=q.value>=65535?Unknown:uint16_t(q.value);accept=q.value>=120&&q.value<=250&&(!drive||q.value==p.heartbeat);break;
   case Code::Deviation:stat.devtime=uint16_t(q.aux);stat.devcount=q.fmt;stat.devon=uint8_t(q.value);accept=q.value==1&&q.aux>0&&q.fmt>0;break;
   case Code::Angle:
    if(active()&&stat.raw!=Unknown&&(mag(q.value-stat.count)>1050||q.value-stat.count!=q.aux-stat.raw)){abortMotion(Fault::Position);return false;}
    stat.count=q.value;stat.raw=uint16_t(q.aux);break;
   case Code::Speed:stat.rpm=int16_t(q.value);break;
   case Code::Power:
    stat.mv=uint16_t(q.value);stat.ma=uint16_t(q.aux);
    if(mode==Mode::Moving&&grasp){
     if(stat.ma>=p.contact_ma&&mag(stat.rpm)<=2){if(++contactSamples>=3)mode=Mode::Touch;}else contactSamples=0;
    }
    break;
   case Code::Enabled:
    stat.active=q.value!=0;
    if(mode==Mode::Enabling){
     if(!needAck||!stat.active||!conditions(now)||mag(int(p.map(stat.raw))-expected)>55){
      abortMotion(Fault::Unexpected);return false;
     }
     mode=Mode::Ready;armed=true;sample=0;
    }
    break;
   case Code::Stall:stat.stall=q.value!=0;break;
   case Code::Status:stat.state=uint8_t(q.value);break;
   default:return false;
  }
  if(accept)stat.ok|=uint16_t(1u<<k);else stat.ok&=uint16_t(~(1u<<k));
  if(k>=9)stat.seen[k-9]=now;
  assess(now);
  return true;
 }
 size_t details(uint8_t*o,size_t room)const{
  if(!o||room<30)return 0;
  o[0]=Wire;o[1]=0x88;o[2]=uint8_t(stat.model);o[3]=uint8_t(stat.verfmt>>8);
  o[4]=uint8_t(stat.version);o[5]=uint8_t(stat.version>>8);o[6]=uint8_t(stat.version>>16);
  o[7]=uint8_t(stat.verfmt);
  put(o+8,stat.group);put(o+10,stat.hb);put(o+12,stat.configured);put(o+14,stat.response);
  o[16]=stat.profileMode;o[17]=stat.protect;o[18]=stat.rate;o[19]=stat.devon;
  put(o+20,stat.devtime);put(o+22,stat.devcount);put(o+24,stat.ok);put(o+26,Node);
  o[28]=uint8_t(drive);o[29]=check8(o,29);return 30;
 }
 size_t pack(uint32_t now,Result result,uint8_t*o,size_t room){
  if(!o||room<30)return 0;
  if(!tokenValid||now-issued>=45){if(tokenValid)invalidate();tokenValid=true;issued=now;}
  o[0]=Wire;o[1]=uint8_t(result);o[2]=uint8_t(mode);o[3]=uint8_t(fault);
  put(o+4,stat.ok);put(o+6,token);put(o+8,stat.age(now));put(o+10,stat.raw);
  put(o+12,p.map(stat.raw));put(o+14,stat.ma);put(o+16,stat.mv);put(o+18,uint16_t(stat.rpm));
  put(o+20,stat.configured);put(o+22,goal);o[24]=uint8_t(stat.model);o[25]=uint8_t((stat.active?1:0)|(stat.stall?2:0)|(drive?4:0)|(stat.recent(now)?8:0));
  o[26]=stat.state;o[27]=missed;o[28]=seq;o[29]=check8(o,29);return 30;
 }
};
}
