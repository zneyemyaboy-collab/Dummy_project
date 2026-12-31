// Firmware interface tests under synthetic packet delivery only. Never opens a device.
#include <fstream>
#include <algorithm>
#include <string>
#include <cmath>
#define main bcan_unit_test_unused
#include "../firmware/test/control_test.cpp"
#undef main
static const char* scenario[]={"valid_109_fixture","109_no_38","109_38_unimplemented","109_38_truncated","109_same_bytes_bad_sum",
 "109_current_sentinel","109_set_current_only","109_zero_volts","109_power_below_floor","109_power_over_ceiling","109_hw42D",
 "109_hw57D","109_hw28_RS485","109_uncalibrated","109_wrong_boot","108_valid_38","109_DLC6_not_commissioned",
 "109_heartbeat_missing","109_group_mismatch","109_heartbeat_disabled","109_wrong_mode","109_stall","109_enabled_on_boot",
 "109_wrong_id","109_38_constant_repeats","109_missing_31","109_gain_current_equals_setting","109_old_parameter_format"};
static void probe(std::ofstream&o,int k,bool motionProfile){
 Fixture x(motionProfile);int writesBefore=x.hw.wrote;bool seen38=false;
 T(x.a.command(0,Op::Probe)==Result::Accepted);
 for(int i=1;i<=80;i++){
   x.now=i*5;
   auto f=x.a.service(x.now);
   if(!f.dlc)continue;
   T(permitted(f.id,false,false,f.dlc,f.d,false));
   auto m=x.hw.answer(f);
   auto op=Code(m.d[0]);
   bool validSum=true;
   if(op==Code::Model){
    if(k==10)m.d[1]=0x12;
    if(k==11)m.d[1]=0x14;
    if(k==12)m.d[1]=0x15;
    if(k==13)m.d[1]=0x06;
    if(k==14)m.d[5]=0x10;
    if(k==15)m.d[4]=8;
    if(k==16){m.dlc=6;m.d[2]=1;m.d[3]=9;m.d[4]=0x20;}
   }
   if(op==Code::Power){
    if(k==1)continue;
    if(k==2){m.dlc=4;m.d[1]=m.d[2]=0xff;}
    if(k==3)m.dlc=5;
    if(k==4)validSum=false;
    if(k==5)m.d[3]=m.d[4]=0xff;
    if(k==6)m=response(Code::Current,600);
    if(k==7)m=response(Code::Power,0,120);
    if(k==8)m=response(Code::Power,14500,120);
    if(k==9)m=response(Code::Power,24300,120);
    if(k==24)m=response(Code::Power,22160,120);
    if(k==26)m=response(Code::Power,22160,600);
   }
   if(op==Code::Watchdog){
    if(k==17)continue;
    if(k==19)m=response(Code::Watchdog,0);
    if(k==27){m.dlc=4;m.d[1]=m.d[2]=0xff;}
   }
   if(k==18&&op==Code::GroupId)m=response(Code::GroupId,5);
   if(k==20&&op==Code::Mode)m=response(Code::Mode,2);
   if(k==21&&op==Code::Stall)m=response(Code::Stall,1);
   if(k==22&&op==Code::Enabled)m=response(Code::Enabled,1);
   if(k==25&&op==Code::Angle)continue;
   m=seal(m);if(!validSum)m.d[m.dlc-1]^=1;
   if(k==23&&op==Code::Power){m.id=1;m.d[m.dlc-1]=sum(1,m.d,m.dlc-1);}
   bool ok=x.a.receive(x.now,m.id,false,false,m.dlc,m.d);
   if(ok&&op==Code::Power)seen38=true;
   if(x.a.state()==Mode::Locked)break;
   if(x.hw.polls>=15&&x.a.awaiting()==Code::None){x.now+=5;x.a.service(x.now);break;}
 }
 T(writesBefore==x.hw.wrote);
 bool allowed=x.a.command(x.now,Op::Arm,x.tag(),3300)==Result::Accepted;
 // No writes for any probe. Even for the positive case do not call service() after admission.
 bool expected=motionProfile&&(k==0||k==24);
 T(allowed==expected);
 o<<scenario[k]<<","<<(motionProfile?"test_profile":"write_locked")<<","<<x.hw.polls<<","<<seen38<<","<<x.a.status().ok<<","<<x.hw.wrote<<","<<allowed<<","<<expected<<"\n";
}
int main(int argc,char**argv){
 T(argc==2);std::ofstream o(argv[1]);o<<"case,profile,queries,valid_38_packet,status_mask,writes_during_probe,virtual_arm_request_accepted,expected\n";
 for(bool enable:{false,true})for(unsigned k=0;k<sizeof(scenario)/sizeof(*scenario);++k)probe(o,k,enable);
 std::printf("PASS protocol cases=%u checks=%u\n",unsigned(2*sizeof(scenario)/sizeof(*scenario)),ntest);return 0;
}