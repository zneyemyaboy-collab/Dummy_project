// Offline twin of CAN observations; no drivers, hardware interfaces or motion image.
#include <algorithm>
#include <fstream>
#include <cmath>
#include <string>
#include <vector>
#include <sstream>
#include <iomanip>
#define main original_tests_unused
#include "../firmware/test/control_test.cpp"
#undef main
// All values in this fixture are injections; 350/520 mA are not a hardware profile.
static const char* names[]={"true_contact","moving_rpm_frozen_zero","moving_truthful_speed","quiet_no_progress",
    "contact_rpm_frozen_high","fully_frozen_after_progress","normal_finish","false_high_at_start",
    "shock_one_sample","over_current","stall_bit","out_of_range_voltage","power_reply_lost","encoder_reply_lost",
    "bus_lost","status_wrong","stale_current_before_step","low_rpm_moving","power_unsupported","encoder_motion_then_stuck",
    "post_ack_travel","post_ack_speed","post_ack_state","post_ack_lost_position","post_ack_drop_current",
    "post_ack_cutcurrent","post_ack_stall","post_ack_disabled","post_ack_bus_loss","ack_completed"};
static const char* faults[]={"OK","Protocol","Missing","Identity","Profile","Bus","Stale","Position","Overcurrent","Stall","Timeout","Supply","Unexpected","NoMove","ContactTime","Limit","Config"};
static void printframe(std::ostream&o, const Frame&f){
 for(unsigned i=0;i<f.dlc;i++){if(i)o<<" ";o<<std::uppercase<<std::hex<<std::setw(2)<<std::setfill('0')<<int(f.d[i]);}
 o<<std::dec;
}
static void test(std::ofstream&out,std::ofstream&trace,int type,bool rev,int period,int lag,int phase){
 Fixture x(true,rev);x.arm();x.run(5+phase);
 const int sign=rev?1:-1;
 x.hw.ignore=true;
 x.move(2000,Op::Grasp);
 const int begin=x.now;
 int firstMove=-1,trip=-1,ack=-1,stopSent=-1,offConfirmed=-1,peak=0,firstHigh=-1,oldMove=0;
 int progressed=0,lastStamp=-1,interval=0;
 std::string verdict="inconclusive";
 for(int tick=period;tick<=1800;tick+=period){
  x.now=begin+tick;
  const bool faultOn=tick>=65;
  const int t=firstMove<0?0:std::max(0,tick-firstMove);
  int pos=std::min(240,t);
  int rpm=(pos<240?4:0);
  int ma=120;
  if(type==0||type==4||type==5||type>=19){
    pos=std::min(36,t);rpm=t>=36?0:4;
    if(t>=36&&type!=19)ma=380;
    if(type==4&&t>=36)rpm=5;
    // type 0: a real stop; type 5: encoder/current/speed last-value hold
    // after the first 36 ticks of travel. The three reported channels are identical.
  }
  if(type==1||type==2||type==17){
    if(type==17){pos=std::min(240,t/2);rpm=2;}
    if(type==1)rpm=0;
    if(t>=30&&t<225)ma=380;
  }
  if(type==3||type==7){pos=0;rpm=0;if(type==7)ma=380;}
  if(type==6||type==8) {pos=t>=120?240:std::min(239,2*t);rpm=t>=120?0:5;}
  if(type==8&&firstHigh<0&&faultOn)ma=380;
  if(type==9&&faultOn)ma=560;
  if(type==16){pos=0;rpm=0;ma=380;}
  if(firstMove<0){
    // Before any physical segment starts the virtual rotor is at rest.
    pos=0;rpm=0;if(type!=16)ma=120;
  }
  x.hw.angle=8192+sign*pos;
  x.hw.ma=ma;x.hw.rpm=sign*rpm;x.hw.stall=type==10&&faultOn;
  const bool afterStop=stopSent>=0;
  if(afterStop){
   if(type==20)x.hw.angle+=sign*18;
   if(type==21)x.hw.rpm=sign*4;
   if(type==24)x.hw.ma=120;
   if(type==25)x.hw.ma=560;
   if(type==26)x.hw.stall=true;
   if(type==27)x.hw.on=false;
  }
  x.hw.voltage=type==11&&faultOn?24600:22160;
  if(tick>=40 && tick%period==0 && tick/period%(40/period)==0 && x.a.state()==Mode::Moving) {
   auto r=x.a.command(x.now,Op::Keep,x.tag());T(r==Result::Accepted);
  }
  bool bus=(type!=14||!faultOn)&&!(type==28&&afterStop);
  auto frame=x.a.service(x.now,true,bus);
  if(frame.dlc){
   auto k=Code(frame.d[0]);auto r=x.hw.answer(frame);bool deliver=true;
   if(k==Code::Relative){
     int delta=sint(frame.d+4,3);
     if(delta!=0&&firstMove<0){firstMove=tick;oldMove=delta;T(mag(delta)<=240);}
     if(!delta&&stopSent<0)stopSent=tick;
     if(!delta&&type==29)r=response(k,2);
     if(delta!=0&&x.hw.moved>=2){verdict="advanced";break;}
   }
   if(k==Code::Power){
    if(lastStamp>=0)interval=std::max(interval,tick-lastStamp);
    lastStamp=tick;
    if(ma>=350&&firstHigh<0)firstHigh=tick+lag;
    if(type==12&&faultOn)deliver=false;
    if(type==18&&faultOn){r.dlc=4;r.d[1]=255;r.d[2]=255;r=seal(r);}
   }
   if(k==Code::Angle){
    if((type==13&&faultOn)||(type==23&&afterStop))deliver=false;
    if(deliver)progressed=pos;
   }
   if(k==Code::Status){
    if(type==15&&faultOn)r=response(k,0);
    else if(type==22&&afterStop)r=response(k,3);
    else r=response(k,(rpm&&!x.hw.stall)?3:1);
   }
   if(deliver){
    bool accepted=x.a.receive(x.now+lag,r.id,false,false,r.dlc,r.d);
    if(!accepted && type!=18 && x.a.state()!=Mode::Stopping && x.a.error()==Fault::OK)T(false);
   }
   if(!rev&&lag==0&&period==5&&phase==0&&tick<=250){
     trace<<names[type]<<","<<tick<<",";
     printframe(trace,frame);trace<<",";if(deliver)printframe(trace,r);
     trace<<","<<x.a.status().raw<<","<<x.a.status().ma<<","<<x.a.status().rpm<<","<<int(x.a.state())<<","<<faults[int(x.a.error())]<<"\n";
   }
  }
  peak=std::max(peak,int(x.a.status().ma==65535?0:x.a.status().ma));
  if(x.a.error()!=Fault::OK&&trip<0)trip=tick+(frame.dlc?lag:0);
  if(x.a.state()==Mode::Contact){ack=tick+lag;verdict="candidate";break;}
  if(!x.hw.on&&offConfirmed<0)offConfirmed=tick+lag;
  if(x.a.state()==Mode::Locked){verdict="locked";break;}
  if(!bus&&tick>290){verdict="bus_off_unconfirmed";break;}
 }
 out<<names[type]<<","<<(rev?-1:1)<<","<<period<<","<<lag<<","<<phase<<","<<verdict<<","<<faults[int(x.a.error())]
    <<","<<firstMove<<","<<firstHigh<<","<<trip<<","<<stopSent<<","<<ack<<","<<offConfirmed<<","<<x.hw.moved<<","<<x.hw.on
    <<","<<progressed<<","<<interval<<","<<peak<<","<<oldMove<<"\n";
}
int main(int argc,char**argv){
 T(argc==3);std::ofstream out(argv[1]),trace(argv[2]);
 out<<"case,direction,period_ms,lag_ms,phase,result,fault,move_start_ms,first_high_ms,fault_seen_ms,stop_sent_ms,contact_state_ms,mock_disable_ms,steps,driver_on,encoder_delta,max_power_poll_ms,peak_feedback_mA,first_step_ticks\n";
 trace<<"case,t_ms,request_bytes,reply_bytes,position,drive_ma,rpm,mode,fault\n";
 int count=0;
 for(int x=0;x<int(sizeof(names)/sizeof(*names));++x)
 for(bool rev:{false,true})for(int period:{5,6,8,10})for(int lag:{0,2,4})for(int phase=0;phase<6;phase++){
  test(out,trace,x,rev,period,lag,phase);++count;
 }
 std::printf("replays=%d checks=%u\n",count,ntest);
}
