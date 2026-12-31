// Host-only integration with the actual reference controller. No device handles.
#include <algorithm>
#include <cmath>
#include <fstream>
#include <string>
#include <vector>
#define main bcan_regression_main
#include "../firmware/test/control_test.cpp"
#undef main

static const char* why(Fault f) {
 const char* s[]={"OK","Protocol","Missing","Identity","Profile","Bus","Stale","Position","Overcurrent","Stall","Timeout","Supply","Unexpected","NoMove","ContactTime","Limit","Config"};
 return s[(int)f];
}
static void faults() {
 std::ofstream out("results/faults.csv");
 out<<"case,offset_ms,trip_ms,disable_ack_ms,fault,off,frames_after,burst_ms\n";
 const char* labels[]={"over_voltage","under_voltage","over_current","stall","lost_38","no_keep","short_spike","bus_down","contact","invalid_encoder"};
 for(int kind=0;kind<10;kind++)for(int phase=0;phase<6;phase++){
  Fixture x;x.arm();x.run(phase);int before=x.hw.polls;
  if(kind==8)x.move(1800,Op::Grasp);
  int t=-1,off=-1;
  for(int k=1;k<=400;k++){
    x.hw.voltage=kind==0?24500:kind==1?14500:kind==6&&k==1?25500:22160;
    x.hw.ma=kind==2?530:kind==8?380:100;
    x.hw.stall=kind==3;if(kind==9)x.hw.angle=0;
    if(kind==5)x.keep=false;
    x.run(1,kind==4,kind!=7);
    if((x.a.error()!=Fault::OK || (kind==8&&x.a.state()==Mode::Contact))&&t<0)t=k*5;
    if(!x.hw.on){off=k*5;break;}
    if(kind==8 && x.a.state()==Mode::Contact)break;
    if(k==45 && (kind==6||kind==7))break;
  }
  if(kind==7)T(x.a.error()==Fault::Bus&&x.hw.on);
  else if(kind==8)T(x.a.state()==Mode::Contact);
  else if(kind!=6)T(off>0 && t>0);
  out<<labels[kind]<<","<<phase*5<<","<<t<<","<<off<<","<<why(x.a.error())<<","<<(!x.hw.on)<<","<<x.hw.polls-before<<","<<(kind==6?5:0)<<"\n";
 }
}
// Speed bound from Makerbase v1.0.9 p.79. We interpolate a continuous symmetric ramp,
// updated at 1 ms. This ideal trajectory omits mechanical compliance, missed steps and backlash.
struct Plant{
 double origin=0,goal=0,acc=0,peak=0,rt=0,flat=0,dur=0,sign=1,start=0;
 bool moving=false;
 void accept(int now,double x,int delta,int rpm,int code,bool instant){
  origin=x;goal=x+delta;start=now;sign=delta<0?-1:1;
  if(!rpm||!delta){moving=false;return;}
  moving=true;
  double n=std::abs(delta);double v=rpm*16384./60.;
  acc=instant?1e12:(16384./60.)/((256-code)*50e-6);
  peak=std::min(v,std::sqrt(acc*n));rt=peak/acc;
  flat=std::max(0.,(n-peak*rt)/peak);dur=2*rt+flat;
 }
 void update(int now,Model& hw){
  if(!moving)return;
  double t=(now-start)/1000.,x=0,r=0;
  if(t>=dur){hw.angle=std::lround(goal);hw.rpm=0;moving=false;return;}
  if(t<rt){r=acc*t;x=0.5*r*t;}
  else if(t<rt+flat){r=peak;x=peak*(t-rt*.5);}
  else{r=acc*(dur-t);x=std::abs(goal-origin)-.5*r*(dur-t);}
  hw.angle=std::lround(origin+sign*x);
  hw.rpm=std::lround(sign*r*60./16384.);
 }
};
static void sweep(){
 std::ofstream out("results/motion.csv");
 out<<"type,start_mm,end_mm,period_ms,ramp,elapsed_ms,goal_gap_mm,error_mm,executed_steps,largest_step_counts,completed,fault,max_power_query_interval_ms\n";
 const int pairs[][2]={{6500,100},{6500,3300},{3300,100},{3300,3000},{3300,3200},{3300,6500},{100,6500},{6500,4500},{4500,2500},{2500,100}};
 for(auto& pair:pairs)for(int kind:{0,1})for(int tick:{5,6,8,10})for(bool instant:{false,true}){
  if(kind && pair[0]<pair[1])continue;
  auto prof=profile();Fixture x;
  x.hw.angle=prof.map(pair[0],true);x.probe();
  T(x.a.command(x.now,Op::Arm,x.tag(),pair[0])==Result::Accepted);x.run(9);
  T(x.a.state()==Mode::Ready);
  x.move(pair[1],kind?Op::Grasp:Op::Move);
  x.hw.ignore=true;
  Plant plant;
  int t0=x.now,elapsed=0,steps=0,age=0,lastPower=t0;
  for(int t=1;t<=17000;t++){
    x.now=t0+t;plant.update(x.now,x.hw);
    if(t%40==0&&x.a.state()==Mode::Moving)T(x.a.command(x.now,Op::Keep,x.tag())==Result::Accepted);
    if(t%tick!=0)continue;
    auto f=x.a.service(x.now,true,true);
    if(f.dlc){
      auto k=Code(f.d[0]);Frame r=x.hw.answer(f);
      if(k==Code::Relative){
        int n=sint(f.d+4,3);if(n)steps++;
        plant.accept(x.now,x.hw.angle,n,be(f.d+1),f.d[3],instant);
      }else if(k==Code::Status)r=response(k,plant.moving?3:1);
      else if(k==Code::Power){age=std::max(age,int(x.now)-lastPower);lastPower=x.now;}
      x.a.receive(x.now,r.id,false,false,r.dlc,r.d);
    }
    elapsed=t;
    if(x.a.error()!=Fault::OK||x.a.state()==Mode::Ready)break;
  }
  double gap=prof.map(x.hw.angle)/100.;
  out<<(kind?"grasp":"move")<<","<<pair[0]/100.<<","<<pair[1]/100.<<","<<tick<<","<<(instant?"instant_speed":"acc2")<<","<<elapsed<<","<<gap<<","<<gap-pair[1]/100.<<","<<steps<<","<<x.hw.maxstep<<","<<(x.a.state()==Mode::Ready)<<","<<why(x.a.error())<<","<<age<<"\n";
 }
}
// Separate human-confirmed commands only. A failed/contact segment never falls through.
static void split_test(){
 std::ofstream out("results/confirmed_segments.csv");
 out<<"period_ms,ramp,scenario,first_ms,gap1_mm,second_authorized,second_ms,gap2_mm,completed,fault,mode\n";
 for(int tick:{5,6,8,10})for(bool instant:{false,true})for(int test=0;test<6;test++){
  const char* cases[]={"independent_confirmation","not_confirmed","first_contact","first_over_current","bus_failure","first_stall"};
  auto prof=profile();Fixture x;
  x.hw.angle=prof.map(6500,true);x.probe();
  T(x.a.command(x.now,Op::Arm,x.tag(),6500)==Result::Accepted);x.run(9);
  T(x.a.state()==Mode::Ready);x.hw.ignore=true;Plant plant;
  auto step=[&](int target,int cycle){
   x.move(target,Op::Grasp);int t0=x.now;
   for(int t=1;t<=16000;t++){
    x.now=t0+t;plant.update(x.now,x.hw);
    if(t%40==0&&x.a.state()==Mode::Moving)T(x.a.command(x.now,Op::Keep,x.tag())==Result::Accepted);
    if(t%tick)continue;
    if(cycle==1&&t>525){
      if(test==2){x.hw.ma=380;plant.moving=false;x.hw.rpm=0;}
      if(test==3)x.hw.ma=530;
      if(test==5)x.hw.stall=true;
    }
    auto f=x.a.service(x.now,true,!(test==4&&cycle==1&&t>525));
    if(f.dlc){
      auto k=Code(f.d[0]);Frame r=x.hw.answer(f);
      if(k==Code::Relative)plant.accept(x.now,x.hw.angle,sint(f.d+4,3),be(f.d+1),f.d[3],instant);
      else if(k==Code::Status)r=response(k,plant.moving?3:1);
      x.a.receive(x.now,r.id,false,false,r.dlc,r.d);
    }
    if(x.a.error()!=Fault::OK||x.a.state()==Mode::Ready||x.a.state()==Mode::Contact)return t;
   }
   return 16000;
  };
  int t1=step(3300,1);
  int first=prof.map(x.hw.angle);int t2=0;
  bool op_confirms=test!=1;
  bool authorized=op_confirms && x.a.state()==Mode::Ready && x.a.error()==Fault::OK && std::abs(first-3300)<=20 && x.a.status().recent(x.now) && x.a.status().ma<prof.contact_ma;
  // Simulate an operator pausing 0.5 s with supervision and fresh feedback, then a distinct new request.
  if(authorized){
    x.run(100);
    authorized=x.a.state()==Mode::Ready&&x.a.error()==Fault::OK&&x.a.status().recent(x.now);
    if(authorized)t2=step(100,2);
  }
  if(test>0)T(!authorized&&t2==0);
  if(test==0&&tick==5)T(t1<14000&&t2>0&&t2<14000&&x.a.state()==Mode::Ready);
  out<<tick<<","<<(instant?"instant_speed":"acc2")<<","<<cases[test]<<","<<t1<<","<<first/100.<<","<<authorized<<","<<t2<<","<<prof.map(x.hw.angle)/100.<<","<<(t2>0&&x.a.state()==Mode::Ready)<<","<<why(x.a.error())<<","<<int(x.a.state())<<"\n";
 }
}
int main(){
 faults();sweep();split_test();std::printf("offline time-domain tests complete. checks %u\n",ntest);return 0;
}
