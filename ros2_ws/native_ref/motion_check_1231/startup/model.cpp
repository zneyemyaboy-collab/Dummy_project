// Host-only motor-reference model. Reads a case on stdin and writes observations.
// No CAN, USB, serial, reset, power, enable or trajectory interfaces.
#include "motion_planner.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
constexpr int axes=6, turns=200*256, frequency=20000;
struct Joint {
    MotionPlanner planner;
    MotionPlanner::Config_t cfg{};
    float degrees=0, gear=0, sense=0, unit=0;
    int initial=0, target=0;

    void init(float angle, float rest, int reduction, int sign, float cap,
              float acceleration, int bootAcc) {
        degrees=rest; gear=(float) reduction; sense=(float) sign;
        unit=360.f/(gear*turns);
        cfg.ratedVelocity=30*turns;
        cfg.ratedVelocityAcc=bootAcc*turns;
        cfg.ratedCurrentAcc=2000;
        planner.AttachConfig(&cfg);
        cfg.ratedVelocityAcc=(int)(acceleration*turns);
        planner.positionTracker.SetVelocityAcc(cfg.ratedVelocityAcc);
        initial=(int)std::lround((angle-degrees)*sense/unit);
        set(rest,cap);
        planner.positionTracker.NewTask(initial,0);
    }

    void set(float pos, float cap) {
        cfg.ratedVelocity=(int)(cap*turns);
        target=(int)(((pos-degrees)*sense/360.f)*gear*turns);
    }

    void step() { planner.positionTracker.CalcSoftGoal(target); }
    double angle() const { return degrees+(double)planner.positionTracker.go_location*unit*sense; }
    double velocity() const { return (double)planner.positionTracker.go_velocity*unit*sense; }
    bool settled() const {
        return planner.positionTracker.go_location==target && planner.positionTracker.go_velocity==0;
    }
};
struct Result {
    double v=0, excursion=0, error=0, first=0;
    int end=0;
};
}

int main() {
    int count=0, bootAcc=0;
    while(std::scanf("%d %d",&count,&bootAcc)==2) {
        if(count<0 || count>5000 || bootAcc<1 || bootAcc>1000) return 2;
        Joint j[axes];
        Result r[axes]{};
        float start[axes],rest[axes],cap[axes];
        for(int a=0;a<axes;++a) {
            int gear,sign; float acc;
            if(std::scanf("%f%f%d%d%f%f",&start[a],&rest[a],&gear,&sign,&cap[a],&acc)!=6) return 3;
            if(!(gear==50 || gear==1) || std::abs(sign)!=1 || !(acc>0 && acc<=200) ||
               !(cap[a]>0 && cap[a]<=1.5f) || !(std::fabs(start[a]-rest[a])<15)) return 4;
            j[a].init(start[a],rest[a],gear,sign,cap[a],acc,bootAcc);
            if(j[a].planner.CONTROL_FREQUENCY!=frequency) return 5;
        }
        int next=0;
        if(count && std::scanf("%d",&next)!=1) return 6;
        int pending=count;
        int last=-1;
        // A zero-row case replays only the saved Resting target.
        const int limit=frequency*25;
        for(int k=0;k<limit;++k){
            if(pending && k==next) {
                if(next<=last) return 7;
                last=next;
                for(int a=0;a<axes;++a) {
                    float pos,speed;
                    if(std::scanf("%f%f",&pos,&speed)!=2 || !(std::fabs(pos-rest[a])<15) ||
                       !(speed>0 && speed<=cap[a])) return 8;
                    j[a].set(pos,speed);
                }
                if(--pending && std::scanf("%d",&next)!=1) return 9;
            }
            bool settled=true;
            for(int a=0;a<axes;++a){
                j[a].step();
                double q=j[a].angle(), v=j[a].velocity();
                auto &s=r[a];
                s.v=std::max(s.v,std::abs(v));
                s.error=std::max(s.error,std::abs(j[a].target-j[a].planner.positionTracker.go_location)*double(j[a].unit));
                s.excursion=std::max({s.excursion,q-std::max(start[a],rest[a]),std::min(start[a],rest[a])-q});
                if(s.first==0 && j[a].planner.positionTracker.go_location!=j[a].initial)
                    s.first=(k+1)/double(frequency);
                if(!j[a].settled()) {
                    s.end=k+2;
                    settled=false;
                }
            }
            if(k%200==199) {
                std::printf("t %d",k+1);
                for(const auto &a:j)std::printf(" %.8f",a.angle());
                for(const auto &a:j)std::printf(" %.8f",a.velocity());
                std::putchar('\n');
            }
            if(settled && !pending && k>std::max(frequency, last+frequency/5) && k%200==199) break;
        }
        if(pending) return 10;
        for(int a=0;a<axes;++a){
            auto &s=r[a];
            std::printf("j %d %.8f %.8f %.8f %.8f %.8f %.8f %d\n",a+1,s.v,
                        s.end/double(frequency),s.first,s.error,s.excursion,j[a].angle(),int(j[a].settled()));
        }
        std::puts("end");
    }
    return 0;
}
