#pragma once
#include "gv5_sensor.hpp"
namespace gv5 {
// Empty-jaw bench controller. Loss of power may drop a workpiece. Not a safety function.
class Controller {
 const Calibration& cal;
 const bool commissioned,loadOnly;
 State state=State::Off;
 Fault fault=Fault::None;
 Op ack=Op::None;
 Window window;
 Inputs in;
 uint32_t last=0,issued=0,until=0,prepared=0,powered=0;
 unsigned good=0,settling=0,over=0,stuck=0,mismatch=0,atTarget=0;
 uint16_t ticket=1,pulse_=0,wanted=0,requested=Invalid,hold=Invalid,limit=0;
 uint8_t seq=0;
 bool issuedValid=false,seen=false;
 void invalidate(){
  // One-use ticket plus rolling age, for stale transport messages; not authentication.
  issuedValid=false;
  ticket=uint16_t(ticket+103u);
  if(!ticket)ticket=1;
 }
 void off(){
  pulse_=wanted=0;hold=requested=Invalid;limit=0;atTarget=over=stuck=mismatch=0;
  settling=good=0;
  state=fault==Fault::None?State::Off:State::Lockout;
  invalidate();
 }
 bool rawOK()const{return in.raw>=5500&&in.raw<=6310;}
 bool unpowered()const{return !in.pg&&!in.permit&&in.rail<=350;}
 bool stable()const{
  return in.bus&&rawOK()&&in.analog&&(loadOnly||in.enc)&&unpowered()&&mag(in.ma)<70;
 }
 bool fresh(uint32_t now,const Cmd& q)const{
  return issuedValid&&now-issued<NewCmdAge&&q.ticket==ticket;
 }
public:
 explicit Controller(const Calibration& cfg,bool drive,uint16_t seed=1,bool dummyLoad=false):
     cal(cfg),commissioned(drive&&!dummyLoad&&cfg.valid()),loadOnly(dummyLoad&&!drive&&!cfg.commissioned),ticket(seed?seed:1){}
 bool power()const{return state==State::Starting||state==State::On;}
 uint16_t pwm()const{return !loadOnly&&state==State::On?pulse_:0;}
 Fault error()const{return fault;}
 State status()const{return state;}
 void trip(Fault f){
  if(fault==Fault::None){fault=f;ack=Op::None;off();}
 }
 // Safe ingress: one command for each new observed ticket. No blind refresh by REF.
 bool command(uint32_t now,const Cmd& q){
  if(!q.valid())return false;
  if(q.op==Op::Off){
   off();ack=Op::Off;return true;
  }
  if(!fresh(now,q)||!seen||now-last>2)return false;
  if(q.op==Op::Clear){
   if(state!=State::Lockout||good<250||!stable())return false;
   fault=Fault::None;off();ack=Op::Clear;return true;
  }
  if(loadOnly&&fault==Fault::None){
   if(q.op==Op::LoadPrepare){
    if(state!=State::Off||good<250||!stable())return false;
    state=State::Prepared;prepared=now;
   }else if(q.op==Op::LoadOn){
    if(state!=State::Prepared||now-prepared>500||!stable())return false;
    state=State::Starting;powered=until=now;limit=1500;settling=0;
   }else if(q.op==Op::LoadHold){
    if(!power()||now-until>=Lease||now-powered>=5000)return false;
    until=now;
   }else return false;
   ack=q.op;invalidate();return true;
  }
  if(!commissioned || fault!=Fault::None)return false;
  if(q.op==Op::Prepare){
   uint16_t pos=cal.gap(in.angle);
   if(state!=State::Off||good<250||!stable()||pos==Invalid||
      mag(int(pos)-q.gap)>80||q.lim*10>cal.maMax||!cal.pulse(q.gap))return false;
   state=State::Prepared;prepared=now;hold=q.gap;limit=q.lim*10;
  }else if(q.op==Op::Arm){
   if(state!=State::Prepared||now-prepared>500||!stable()||q.gap!=hold||
      q.lim*10!=limit||mag(int(cal.gap(in.angle))-hold)>80)return false;
   state=State::Starting;powered=until=now;requested=hold;
   wanted=cal.pulse(hold);pulse_=0;settling=0;
  }else if(q.op==Op::Keep){
   if(!power()||now-until>=Lease)return false;
   until=now;
  }else if(q.op==Op::Move){
   const uint16_t target=cal.pulse(q.gap);
   if(state!=State::On||now-until>=Lease||!target||q.lim*10>limit)return false;
   if(requested!=q.gap)atTarget=0;
   limit=q.lim*10;requested=q.gap;wanted=target;until=now;
  }else return false;
  ack=q.op;invalidate();return true;
 }
 void tick(uint32_t now,const Inputs& sample){
  window.push(sample);
  if(seen&&now-last!=1)trip(Fault::Scheduler);
  if(!loadOnly&&in.enc&&sample.enc&&mag(delta(sample.angle,in.angle))>160&&power())trip(Fault::Sensor);
  seen=true;last=now;in=sample;
  if(state==State::Lockout||state==State::Off||state==State::Prepared){
   if(stable()){if(good<1000)++good;}else good=0;
   if(in.analog&&(in.rail>600||in.pg||in.permit)){
    if(++settling>2000)trip(Fault::SupplyStuck);
   }else settling=0;
   if(state==State::Prepared&&(!stable()||now-prepared>500))off();
   return;
  }
  if(now-until>=Lease){trip(Fault::Expired);return;}
  if(!in.bus){trip(Fault::Bus);return;}
  if(loadOnly && now-powered>=5000){off();ack=Op::Off;return;}
  if(!loadOnly&&!in.enc){trip(Fault::Sensor);return;}
  if(!in.analog){trip(Fault::SampleADC);return;}
  if(!rawOK()||in.rail>6370){trip(Fault::RawSupply);return;}
  uint16_t measured=cal.gap(in.angle);
  if(!loadOnly&&measured==Invalid){trip(Fault::Travel);return;}
  if(!in.permit&&now-powered>3){trip(Fault::Jumper);return;}
  if(in.peak>2050){trip(Fault::Overcurrent);return;}
  if(mag(in.ma)>limit){if(++over>=8){trip(Fault::Overcurrent);return;}}
  else if(over) --over;
  if(state==State::Starting){
   if(now-powered>70){trip(Fault::NoPower);return;}
   if(!in.flt&&in.pg&&in.permit&&in.rail>=5000){
    if(++settling>=10){
     if(!loadOnly&&mag(int(measured)-hold)>100){trip(Fault::Travel);return;}
     pulse_=wanted;state=State::On;
    }
   }else settling=0;
   return;
  }
  if(in.flt){trip(Fault::DriverFault);return;}
  if(!in.pg||in.rail<4750){trip(Fault::NoPower);return;}
  if(!in.permit){trip(Fault::Jumper);return;}
  // Large sustained mismatch with the independent protection channel, after startup.
  if(in.imon>=600&&mag(in.ma-int(in.imon))>int(in.imon/2)+180){
   if(++mismatch>=80){trip(Fault::Measure);return;}
  }else mismatch=0;
  if(loadOnly)return;
  // Limit pulse rate to 600 us/s without closing a second high-gain loop around a servo.
  if(now%5==0){
   if(wanted>pulse_)pulse_+=(wanted-pulse_>3?3:wanted-pulse_);
   else if(wanted<pulse_)pulse_-=(pulse_-wanted>3?3:pulse_-wanted);
  }
  if(mag(int(measured)-requested)<=100&&pulse_==wanted){
   if(atTarget<500)++atTarget;
  }else atTarget=0;
  // A jam or a clamped workpiece requires a controlled test; no unattended load holding.
  if(mag(int(cal.pulse(measured))-pulse_)>100){
   if(++stuck>350)trip(Fault::Stalled);
  }else stuck=0;
 }
 Sample report(uint32_t now){
  invalidate();issuedValid=true;issued=now;
  Sample s;s.seq=++seq;s.ack=ack;s.fault=fault;s.ticket=ticket;s.state=state;
  if(in.enc){s.bits|=EncoderOK;s.angle=in.angle;if(cal.valid())s.gap=cal.gap(s.angle);}
  if(cal.valid())s.bits|=Calibrated;
  if(commissioned)s.bits|=DriveBuild;
  if(in.pg&&in.rail>=4750&&in.rail<=6370)s.bits|=RailOK;
  if(power())s.bits|=PowerCommand;
  if(pwm())s.bits|=PWMActive;
  if(atTarget>=100)s.bits|=NearTarget;
  s.pwm=pwm();window.take(s);return s;
 }
};
}
