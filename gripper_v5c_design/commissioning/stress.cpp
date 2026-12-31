// Exercising the real candidate header against virtual CAN replies, without hardware.
#include "stress_model.hpp"
int main(){
 std::ofstream out("results/stress.csv");
 out<<"rpm,tick_ms,reply_delay_ms,encoder_direction,tested,accepted,completed,denied,faults,moved_on_denial,longest_elapsed_ms\n";
 for(unsigned rpm=1;rpm<=12;rpm++){
   unsigned prev=0;
   for(unsigned dist=0;dist<16384;dist++){
     auto u=grasp_budget::estimate(dist,rpm);
     T(u>=prev);prev=u;
   }
 }
 T(!grasp_budget::fits(5,0)&&!grasp_budget::fits(16384,12));
 for(bool rev:{false,true})for(int rpm:{1,2,3,4,5,10,12})for(int cycle:{5,6,8,10})for(int latency:{0,2,4}){
  int n=0,ok=0,completed=0,denied=0,failed=0,onreject=0,longest=0;
  for(int from:{6500,6000,5200,4450,3800,3300,2200,1200,500,320})for(int to:{100,215,800,1500,2500,2800,3300,4490,5200,6100}){
   if(from<=to)continue;
   auto p=profile(rev);p.maxrpm=static_cast<uint16_t>(rpm);
   Fixture x(true,rev);x.a=Axis(p,true);x.hw.angle=p.map(from,true);x.probe();
   T(x.a.command(x.now,Op::Arm,x.tag(),from)==Result::Accepted);
   x.run(9);T(x.a.state()==Mode::Ready);x.hw.ignore=true;
   auto token=x.tag();
   auto result=x.a.command(x.now,Op::Grasp,token,to);
   ++n;
   if(result!=Result::Accepted){
     ++denied;
     T(result==Result::Denied);
     T(x.a.command(x.now,Op::Grasp,token,to)==Result::Stale);
     x.run(15);
     if(x.hw.moved||x.a.state()!=Mode::Ready||x.a.error()!=Fault::OK)++onreject;
     continue;
   }
   ++ok;
   Plant plant;
   int origin=x.now;
   for(int t=1;t<=15000;t++){
     x.now=origin+t;plant.update(x.now,x.hw);
     if(t%40==0 && x.a.state()==Mode::Moving)T(x.a.command(x.now,Op::Keep,x.tag())==Result::Accepted);
     if(t%cycle)continue;
     auto f=x.a.service(x.now,true,true);
     if(f.dlc){
       auto k=Code(f.d[0]);Frame r=x.hw.answer(f);
       if(k==Code::Relative){
         int delta=sint(f.d+4,3);
         T(mag(delta)<=240&&be(f.d+1)<=5);
         plant.accept(x.now,x.hw.angle,delta,be(f.d+1),f.d[3],false);
       }else if(k==Code::Status)r=response(k,plant.moving?3:1);
       // One simulated response delivered before the following service tick.
       T(x.a.receive(x.now+latency,r.id,false,false,r.dlc,r.d));
     }
     if(x.a.state()==Mode::Ready){
       T(mag(int(p.map(x.hw.angle))-to)<=20);
       ++completed;longest=std::max(longest,t+latency);break;
     }
     if(x.a.error()!=Fault::OK){++failed;break;}
   }
  }
  out<<rpm<<","<<cycle<<","<<latency<<","<<(rev?-1:1)<<","<<n<<","<<ok<<","<<completed<<","<<denied<<","<<failed<<","<<onreject<<","<<longest<<"\n";
 }
 auto p=profile();
 for(int from:{6500,3300})for(int to:{3300,100})if(from>to){
   int delta=mag(int(p.map(from,true))-int(p.map(to,true)));
   std::printf("%d -> %d: %u ms budget, %d counts\n",from,to,grasp_budget::estimate(delta,10),delta);
 }
 return 0;
}
