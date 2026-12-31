// No CAN/USB interfaces. The real Axis sees CAN replies with configurable internal refresh.
// Fixed virtual speed before impact 1 count/ms (about 3.66 rpm), state and rpm are rounded.
#include <algorithm>
#include <fstream>
#include <string>
#include <iomanip>
#define main old_model
#include "../firmware/test/control_test.cpp"
#undef main
struct Physical{int x,ma,rpm,state;};
static Physical at(int t,bool persistent,int stop){
 if(t<0)return {0,120,0,1};
 const int effective=(stop>=0?std::min(t,stop):t);
 const bool loaded=t>=72&&(persistent||t<87);
 const int x=std::min(240,effective<=72?effective:(persistent?72:std::max(72,effective-15)));
 const bool running=x<240&&!loaded&&(stop<0||t<stop);
 return {x,loaded?380:120,running?4:0,running?3:1};
}
static const char*what[]={"all","current","speed","position","run_state"};
static const char*af[]={"OK","Protocol","Missing","Identity","Profile","Bus","Stale","Position","Overcurrent","Stall","Timeout","Supply","Unexpected","NoMove","ContactTime","Limit","Config"};
static void bytes(std::ostream&o,const Frame&f){
 for(unsigned j=0;j<f.dlc;j++){
  if(j)o<<" ";
  o<<std::uppercase<<std::hex<<std::setw(2)<<std::setfill('0')<<int(f.d[j]);
 }
 o<<std::dec;
}
struct Outcome{int status,stop,ack;Fault fault;};
static Outcome sample(bool held,int channel,int refresh,int phase,int dt,std::ostream*log=nullptr){
 Fixture x;x.arm();x.run(5);x.hw.ignore=true;x.move(2000,Op::Grasp);
 const int begin=x.now;int first=-1,stop=-1;
 for(int time=dt;time<1900;time+=dt){
  x.now=begin+time;
  int t=first<0?-1:time-first;
  int frozen=t<0?-1:t-(t+phase)%refresh;
  auto real=at(t,held,stop);auto stale=at(frozen,held,stop);
  auto choose=[&](int ch,int v,int alt){return channel==0||channel==ch?alt:v;};
  x.hw.angle=8192-choose(3,real.x,stale.x);x.hw.ma=choose(1,real.ma,stale.ma);
  x.hw.rpm=-choose(2,real.rpm,stale.rpm);
  if(time%40==0 && (x.a.state()==Mode::Moving||x.a.state()==Mode::Touch)) T(x.a.command(x.now,Op::Keep,x.tag())==Result::Accepted);
  auto f=x.a.service(x.now,true,true);
  if(f.dlc){
   auto k=Code(f.d[0]);auto r=x.hw.answer(f);
   if(k==Code::Relative){
    int delta=sint(f.d+4,3);
    if(delta){
     if(first>=0)return {2,stop,-1,x.a.error()}; // next step, no inference beyond this point
     first=time;T(delta==-240);
    }else if(stop<0)stop=t;
   }
   if(k==Code::Status)r=response(k,choose(4,real.state,stale.state));
   bool ok=x.a.receive(x.now,r.id,false,false,r.dlc,r.d);
   T(ok||x.a.error()!=Fault::OK);
   if(log&&t>=0){
    *log<<t<<","<<frozen<<","<<real.x<<","<<real.ma<<","<<real.rpm<<","<<real.state<<",";
    bytes(*log,f);*log<<",";bytes(*log,r);*log<<","<<int(x.a.state())<<","<<af[int(x.a.error())]<<"\n";
   }
  }
  if(x.a.state()==Mode::Contact)return {0,stop,t,x.a.error()};
  if(x.a.state()==Mode::Locked)return {1,stop,-1,x.a.error()};
 }
 return {3,stop,-1,x.a.error()};
}
int main(int argc,char**argv){
 T(argc==3);
 std::ofstream o(argv[1]);std::ofstream log(argv[2]);T(o&&log);
 log<<"time_after_move_ms,source_time_ms,true_progress_counts,true_ma,true_rpm_abs,true_state,tx,rx,mode,fault\n";
 o<<"event,delayed_field,tick_ms,refresh_ms,phases,contact,locked,advanced,unfinished,min_stop_delay_ms,max_stop_delay_ms,min_contact_delay_ms,max_contact_delay_ms,example_phase\n";
 int n=0,shown=0;
 for(bool held:{true,false})for(int channel=0;channel<5;channel++)for(int tick:{5,10})
 for(int refresh:{1,5,10,20,30,50,80,100,120,150,200,250,500,1000}){
  int a[4]={};int shortest=99999,longest=-1,early=99999,late=-1,example=-1;
  for(int ph=0;ph<refresh;ph++){
   auto z=sample(held,channel,refresh,ph,tick);++n;++a[z.status];
   T(z.status!=3);if(held)T(z.status!=2);
   if(z.status==0){
    T(z.fault==Fault::OK&&z.ack>=z.stop+6*tick&&z.stop>=72);
    shortest=std::min(shortest,z.stop-72);longest=std::max(longest,z.stop-72);
    early=std::min(early,z.ack-72);late=std::max(late,z.ack-72);
    if(example<0)example=ph;
    if(!held&&channel==0&&refresh==150&&tick==5&&!shown){
     T(z.ack>=87);
     sample(held,channel,refresh,ph,tick,&log);shown++;std::printf("held-register false contact: dt=%d T=%d ph=%d stop=%d ack=%d\n",tick,refresh,ph,z.stop,z.ack);
    }
   }
  }
  if(refresh==1)T(held?a[0]==1:a[0]==0);
  o<<(held?"sustained":"temporary_15ms")<<","<<what[channel]<<","<<tick<<","<<refresh<<","<<refresh<<","<<a[0]<<","<<a[1]<<","<<a[2]<<","<<a[3]<<","<<(a[0]?shortest:-1)<<","<<longest<<","<<(a[0]?early:-1)<<","<<late<<","<<example<<"\n";
 }
 T(shown==1);
 std::printf("offline hold scenarios=%d checks=%u\n",n,ntest);
}
