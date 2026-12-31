// Standalone offline regression. Nothing is linked except the pure controller and the C++ runtime.
#include "return_planner.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>
using namespace ref_lab;
namespace {
void check(bool b,int line){if(!b){std::fprintf(stderr,"offline replay mismatch at line %d\n",line);std::exit(2);}}
#define REQUIRE(q) check((q),__LINE__)
void read_pose(float (&q)[axes]){for(unsigned i=0;i<axes;i++) REQUIRE(std::scanf("%f",&q[i])==1);}
struct Tick {
    float q[axes]{},ref[axes]{};
    unsigned t=0,phase=0,finished=0,confirmed=0;
};
void refresh(Sample& s,u32 step=control_us){
    s.now+=step;
    for(int j=0;j<6;j++){++s.replies[j];s.age[j]=1000;}
}
bool request(Controller& c, Sample& s, const float (&q)[axes]){
    s=Sample{};
    s.awake=s.idle=s.telemetryOK=true;
    s.now=1000000;
    s.finished=all_finished;
    for(unsigned j=0;j<axes;j++){
        s.measured[j]=q[j];s.target[j]=rest[j];
        s.gearing[j]=ratio[j];s.speed[j]=j<=2?.5f:1.5f;
    }
    for(unsigned k=0;k<48;++k){
        Output o{};
        refresh(s);c.tick(s,o);
        REQUIRE(!o.valid&&!o.settled);
    }
    refresh(s);
    return c.request(s);
}
}
int main(){
    unsigned n=0,m=0;
    REQUIRE(std::scanf("%u %u",&n,&m)==2&&n==141&&m==369);
    for(unsigned k=0;k<n;k++){
        float q[axes]{};read_pose(q);
        Sample s;Controller c;
        REQUIRE(!request(c,s,q));
        REQUIRE(c.lastRequest()==Reason::Position&&!c.active());
        Output o{};
        for(int i=0;i<12;i++){
            refresh(s);c.tick(s,o);REQUIRE(!o.valid&&!o.settled);
        }
    }
    std::printf("archive %u\n",n);
    std::vector<Tick> recorded(m);
    for(auto& t:recorded){
        REQUIRE(std::scanf("%u %u %u %u",&t.t,&t.phase,&t.finished,&t.confirmed)==4);
        read_pose(t.q);read_pose(t.ref);
    }
    for(unsigned scenario=0;scenario<=6;scenario++){
        Controller c;Sample s;Output out{};
        REQUIRE(request(c,s,recorded.front().q));
        const u32 start=s.now;
        float max_delta=0.f;
        unsigned valid=0;
        for(unsigned i=0;i<(scenario==0?m:600u);++i){
            const auto& t=recorded[i<m?i:m-1];
            refresh(s);
            s.finished=t.finished?all_finished:0;
            for(unsigned j=0;j<axes;j++)s.measured[j]=t.q[j];
            if(scenario==1&&i==39)s.age[3]=max_age_us;
            if(scenario==2&&i==99)++s.busErrors;
            if(scenario==3&&i==119)s.now+=max_age_us;
            if(scenario==4)for(unsigned j=0;j<axes;j++)s.measured[j]=recorded[0].q[j];
            if(scenario==5&&i==250)s.episodes[0]++;
            if(scenario==6&&i==370)s.finished=0;
            c.tick(s,out);
            if(out.phase==Phase::Fault)break;
            REQUIRE(out.valid);
            if(scenario==0){
                REQUIRE(t.t==s.now-start&&t.phase==unsigned(out.phase)&&bool(t.confirmed)==out.settled);
                for(unsigned j=0;j<axes;j++){
                    float d=std::abs(out.reference[j]-t.ref[j]);
                    if(d>max_delta)max_delta=d;
                    REQUIRE(d<.00005f);
                }
            }
            ++valid;
        }
        if(scenario==0){
            REQUIRE(out.settled&&out.phase==Phase::Hold&&valid==m);
            std::printf("verified %u %.9g\n",valid,double(max_delta));
        }else{
            REQUIRE(!out.valid&&!out.settled&&c.phase()==Phase::Fault);
            const unsigned reason=unsigned(c.fault()),elapsed=s.now-start;
            for(int j=0;j<12;j++){
                refresh(s);c.tick(s,out);
                REQUIRE(!out.valid&&!out.settled&&out.phase==Phase::Fault);
            }
            REQUIRE(!c.request(s));
            std::printf("fault %u %u %u %u\n",scenario,reason,elapsed,valid);
        }
    }
}
