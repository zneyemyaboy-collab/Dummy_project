// Isolated desktop experiment, takes no hardware commands or device handles.
// "Joint" comes from the planner-only model.cpp; CAN is not part of this program.
#include <cstring>
#include <string>
#include <random>
#include <limits>
#include <deque>
static constexpr double dt=.005;
static constexpr int samples=100, freq=20000, stride=100;
static const double rest[6]={0,-75,180,0,0,0};
static const int gear[6]={50,50,50,50,50,1},sgn[6]={1,-1,1,-1,-1,1};
static const double accel[6]={7.5,5,10,10,10,10};
static const double speedCap[6]={1.,3.6,3.6,1.,1.,1.};
static const double lo[6]={-170,-75,35,-180,-120,-720},hi[6]={170,90,180,180,120,720};
static const double width[6]={.1,3.2,3.1,.15,.15,.5};
static const int axis[5]={-1,0,3,4,5};
using Angles=std::array<double,6>;
struct Observation { Angles values; int tick; };
struct Run {
    Angles q0{};
    std::array<Angles,samples> log{};
    int id=0, lag=0, jitter=0, fault=0;
    double speed=.8;
    bool keep=false, coupled=false;
};
struct Leg {
    int i; double t0, length, duration, blend, rate;
    explicit Leg(int j,double start,double distance,double maxSpeed)
        : i(j), t0(start), length(distance) {
        constexpr double ramp=.25;
        if (j==-1) { duration=0; rate=blend=0; return; }
        blend=std::max(.1,std::min(ramp,std::sqrt(distance*ramp/maxSpeed)));
        rate=std::min(maxSpeed,distance/blend);
        duration=rate>0 ? distance/rate + blend : 0;
    }
    double eased(double seconds) const {
        double u=seconds/blend;
        return rate*blend*u*u*u*(1.-u*.5);
    }
    double amount(double t) const {
        double s=t-t0;
        if(s<=0) return 0;
        if(s>=duration)return length;
        if(s<blend)return eased(s);
        if(s>duration-blend)return length-eased(duration-s);
        return rate*(s-blend*.5);
    }
};
void simulate(const Run &p){
    std::mt19937 gen(p.id+417);
    std::uniform_int_distribution<int> d(0,p.jitter);
    Joint drivers[6];
    Angles dest=p.q0, seen=p.q0, pos=p.q0, peak{}, residual{}, maxExcursion{}, last=dest;
    std::deque<Observation> history;
    std::array<double,5> arrival{};
    std::string outcome="DEADLINE";
    double now=0,maxCmdRate=0;
    int n=0,stable=0, simultaneous=0;
    // The two passive sag axes get nearest legal endpoints, never a target past the stop.
    dest[1]=rest[1]; dest[2]=rest[2];
    last=dest;
    Leg current(-1,0,0,p.speed);
    double span=0;
    for(int j: {0,3,4,5})span+=std::pow(p.q0[j]-rest[j],2);
    span=std::sqrt(span);
    for(int a=0;a<axes;++a) {
        const double limit=speedCap[a]*gear[a]/360.;
        drivers[a].init(p.q0[a],rest[a],gear[a],sgn[a],limit,accel[a],1000);
    }
    int lastObservation=0;
    for(int tick=0;tick<4800;++tick){
        now=tick*dt;
        history.push_back({pos,tick});
        if(history.size()>12)history.pop_front();
        int delay=std::min(tick,p.lag+d(gen));
        delay=std::min(delay,tick-lastObservation);
        const auto &obs=history.at(history.size()-1-delay);
        lastObservation=obs.tick;
        if((tick-obs.tick)*5>=25 || (p.fault==1 && tick>=75)){outcome="STALE";break;}
        if(p.fault==2 && tick>=80){outcome="DISCONNECTED";break;}
        if(p.fault==3 && tick>=90){outcome="DRIVE_FAULT";break;}
        if(p.fault==4 && tick>=130){outcome="STOP_SIGNAL";break;}
        if(p.fault==9 && tick>=55){outcome="MODE_CHANGED";break;}
        bool corridor=true,finite=true;
        for(int a=0;a<axes;++a){
            seen[a]=obs.values[a];
            if(p.id!=0)seen[a]+=p.log[(tick/20+p.id)%samples][a];
            if(p.fault==5 && tick>=40 && a==5)seen[a]+=7.2;
            if(p.fault==6 && tick>=40 && a==3)seen[a]=std::numeric_limits<double>::quiet_NaN();
            if(p.fault==7 && tick>=1 && a==0)seen[a]=p.q0[a];
            if(p.fault==8 && a==1)seen[a]=p.q0[a];
            if(p.fault==10 && tick>=40 && a==4)seen[a]=-1;
            if(p.fault==11 && tick>=40 && a==0)seen[a]=p.q0[a]+.15;
            if(p.fault==12 && tick>=40 && a==5)seen[a]+=1;
            if(p.fault==13 && tick>=40 && a==5)seen[a]-=7.2;
            // Replay the persistent wrist residual measured at first "arrived"
            // in the last field log as a conservative stress condition.
            if(p.fault==14 && (n==4 || (p.coupled && n==1)) && a==5 && std::abs(dest[a])<.12)seen[a]+=.1688;
            static_assert(sizeof(double)==sizeof(uint64_t),"host IEEE-754 binary64 required");
            uint64_t bits;
            std::memcpy(&bits,&seen[a],sizeof(bits));
            if((bits&0x7ff0000000000000ULL)==0x7ff0000000000000ULL)finite=false;
            if(seen[a]<std::min(p.q0[a],rest[a])-.25 ||
               seen[a]>std::max(p.q0[a],rest[a])+.25) corridor=false;
        }
        if(!finite){outcome="INVALID";break;}
        if(!corridor){outcome="CORRIDOR";break;}
        bool tracking=true,near=true;
        for(int a=0;a<axes;++a) {
            const double e=std::abs(seen[a]-dest[a]);
            residual[a]=std::max(residual[a],e);
            const double tube=(a==1||a==2) ? (n==0?width[a]:.10) : width[a];
            if(e>tube)tracking=false;
            if(e>.045)near=false;
        }
        if(!tracking){outcome="TRACKING";break;}
        // A model evaluation stops at the first invalid observation. It never
        // extrapolates past a fault, generates a recovery command or retries.
        const double age=now-current.t0;
        if(age>current.duration+2.5){outcome="NO_PROGRESS";break;}
        if(age>=current.duration && near)++stable; else stable=0;
        if(stable>=50){
            arrival[n]=now;
            if(n==4 || (p.coupled && n==1)){outcome="MODEL_COMPLETE";break;}
            ++n; stable=0;
            const int a=axis[n];
            current=Leg(a,now,p.coupled?span:std::abs(p.q0[a]-rest[a]),p.speed);
        }
        if(n>0 && p.coupled){
            // Counterfactual synchronized path: the four remaining joint
            // references share a single normalized rate budget. No hardware.
            double part=span>0 ? current.amount(now)/span : 1.;
            if(now-current.t0>=current.duration)part=1.;
            for(int a: {0,3,4,5})dest[a]=p.q0[a]+part*(rest[a]-p.q0[a]);
        } else if(n>0){
            const int a=axis[n];
            dest[a]=p.q0[a]+std::copysign(current.amount(now),rest[a]-p.q0[a]);
            if(now-current.t0>=current.duration)dest[a]=rest[a];
        }
        int moving=0; double speedSq=0.;
        bool valid=true;
        for(int a=0;a<axes;++a){
            if(!std::isfinite(dest[a]) || dest[a]<lo[a] || dest[a]>hi[a])valid=false;
            if(std::abs(dest[a]-last[a])>1.e-10)++moving;
            speedSq+=std::pow((dest[a]-last[a])/dt,2);
            drivers[a].set(dest[a],speedCap[a]*gear[a]/360.);
        }
        maxCmdRate=std::max(maxCmdRate,std::sqrt(speedSq));
        if(!valid || moving>(p.coupled?4:1) || maxCmdRate>p.speed+1e-6){outcome="PLAN_INVALID";break;}
        last=dest;
        for(int k=0;k<stride;++k){
            int movingNow=0;
            for(int a=0;a<axes;++a){
                drivers[a].step();
                const double v=std::abs(drivers[a].velocity());
                if(v>0.0001)++movingNow;
                peak[a]=std::max(peak[a],v);
                pos[a]=drivers[a].angle();
                maxExcursion[a]=std::max({maxExcursion[a], pos[a]-std::max(p.q0[a],rest[a]),
                                         std::min(p.q0[a],rest[a])-pos[a]});
            }
            if(n>0)simultaneous=std::max(simultaneous,movingNow);
        }
        if(p.keep && tick%4==0){
            std::printf("s %.5f %d",now+dt,n);
            for(double v:pos)std::printf(" %.8f",v);
            for(const auto &j:drivers)std::printf(" %.8f",j.velocity());
            std::printf("\n");
        }
    }
    std::printf("r %d %d %s %.5f %d %.8f",p.id,p.fault,outcome.c_str(),now,simultaneous,maxCmdRate);
    for(double v:arrival)std::printf(" %.5f",v);
    for(auto row:{peak,residual,maxExcursion,pos})for(double v:row)std::printf(" %.8f",v);
    std::puts("");
}
int main(){
    Run r;
    for(auto &v:r.q0)if(std::scanf("%lf",&v)!=1)return 2;
    for(auto &row:r.log)for(auto &v:row)if(std::scanf("%lf",&v)!=1)return 3;
    int keep=0;
    while(std::scanf("%d%d%d%d%lf%d",&r.id,&r.lag,&r.jitter,&r.fault,&r.speed,&keep)==6){
        if(r.id<0||r.lag<0||r.jitter<0||r.lag+r.jitter>10||r.speed<=0||r.speed>1)return 4;
        r.keep=(keep&1)!=0;
        r.coupled=(keep&2)!=0;
        simulate(r);
    }
    return 0;
}
