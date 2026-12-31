#include "return_planner.hpp"
#include "rest_start.h"
#include <cmath>

namespace ref_lab {
namespace {
inline bool finite(float x) { return rest_hold::finite32(x); }
inline float absf(float x) { return x<0?-x:x; }
inline bool support(unsigned i) { return i==1 || i==2; }
inline bool legal(unsigned i, float x) { return finite(x) && x>=lower[i] && x<=upper[i]; }
inline bool hasAll(const Sample& s) { return (s.finished & all_finished)==all_finished; }
inline bool forward(u32 delta) { return delta!=0 && delta<0x80000000u; }
inline bool at(const float (&q)[axes],const float (&ref)[axes],float tol) {
    for(unsigned i=0;i<axes;++i)
        if(!finite(q[i]) || absf(q[i]-ref[i])>=tol) return false;
    return true;
}
inline void copy(const float (&from)[axes],float (&to)[axes]) {
    for(unsigned i=0;i<axes;++i) to[i]=from[i];
}
inline float blendDistance(float t,float span,float speed) {
    const float x=t/span;
    return speed*span*x*x*x*(1.f-.5f*x);
}
}

void Curve::prepare(const float (&start)[axes], const float (&caps)[axes]) {
    span=ramp=rate=seconds=0;
    for(unsigned i=0;i<axes;++i) if(!support(i)){
        const float e=start[i]-rest[i];
        span+=e*e;
    }
    span=std::sqrt(span);
    if(!(span>0.f))return;
    // Keep a small numeric reserve for subtracting rounded float setpoints.
    // The independent step check below still uses the 0.8 deg/s hard ceiling.
    float top=velocity_norm-.0005f;
    for(unsigned i=0;i<axes;++i) if(!support(i)){
        const float e=absf(start[i]-rest[i]);
        // Respect a smaller motor setting as well as the shared angular rate.
        if(e>0.f){
            const float v=.8f*(caps[i]*360.f/float(ratio[i]))*span/e;
            if(v<top)top=v;
        }
    }
    if(!(top>0.f)) {seconds=25.f;return;}
    ramp=std::sqrt(span*.25f/top);
    if(ramp>.25f) ramp=.25f;
    if(ramp<.10f) ramp=.10f;
    rate=span/ramp<top?span/ramp:top;
    seconds=span/rate+ramp;
}

float Curve::fraction(u32 elapsed) const {
    const float t=float(elapsed)*.000001f;
    if(!(span>0.f) || t>=seconds) return 1.f;
    if(!elapsed)return 0.f;
    float x=rate*(t-ramp*.5f);
    if(t<ramp) x=blendDistance(t,ramp,rate);
    else if(t>seconds-ramp)x=span-blendDistance(seconds-t,ramp,rate);
    const float f=x/span;
    return f>1.f?1.f:(f<0.f?0.f:f);
}

void Curve::point(const float (&start)[axes], u32 elapsed, float (&q)[axes]) const {
    const float f=fraction(elapsed);
    for(unsigned i=0;i<axes;i++)
        q[i]=support(i)||f>=1.f ? rest[i] : start[i]+(rest[i]-start[i])*f;
}

void Controller::clearVotes() { votes_=0; firstVote_=lastVote_=0; }

void Controller::moveTo(Phase phase,u32 now) {
    phase_=phase;
    phaseStart_=now;
    if(phase!=Phase::Hold)clearVotes();
}

void Controller::stop(Reason r) {
    if(phase_==Phase::Fault)return;
    fault_=r==Reason::None?Reason::Stop:r;
    moveTo(Phase::Fault,lastTick_);
}

void Controller::cancel() {
    if(phase_==Phase::Fault)return;
    moveTo(Phase::Off,0);
    request_=Reason::Warming;
    sampled_=false;
    frames_=0;
}

Reason Controller::basic(const Sample& s) const {
    if(!s.awake)return Reason::Standby;
    if(!s.idle)return Reason::Mode;
    if(!s.telemetryOK)return Reason::Telemetry;
    for(unsigned i=0;i<axes;i++){
        if(s.gearing[i]!=ratio[i])return Reason::Ratio;
        if(s.age[i]>=max_age_us)return Reason::Age;
        if(!finite(s.measured[i])||!finite(s.target[i])||!finite(s.speed[i]))return Reason::NotFinite;
        if(!legal(i,s.target[i])||absf(s.target[i]-rest[i])>.01f)return Reason::Target;
        if(s.speed[i]<1.f/51200.f || s.speed[i]>(i<3?.5f:1.5f))return Reason::Speed;
    }
    return Reason::None;
}

Reason Controller::entry(const Sample& s,float (&limit)[axes]) const {
    Reason r=basic(s);
    if(r!=Reason::None)return r;
    copy(s.speed,limit);
    if(!rest_start::checkAndReduce(s.measured,rest,s.target,s.age,limit))return Reason::Position;
    return Reason::None;
}

Reason Controller::successive(const Sample& s) const {
    if(!sampled_)return Reason::Warming;
    if(s.now-lastTick_>=max_age_us)return Reason::Timing;
    if(s.bad!=rollBad_ || s.busErrors!=rollBus_)return Reason::Telemetry;
    for(unsigned i=0;i<axes;i++){
        if(s.episodes[i]!=baselineEpisodes_[i])return Reason::Missing;
        const u32 delta=s.replies[i]-lastRX_[i];
        const u32 stamp=s.now-s.age[i];
        if(delta==0){
            if(stamp!=receiptAt_[i] || s.now-receiptAt_[i]>=max_age_us)return Reason::Sequence;
        }else if(!forward(delta) || !forward(stamp-receiptAt_[i]))return Reason::Sequence;
    }
    return Reason::None;
}

void Controller::remember(const Sample& s) {
    rollBad_=s.bad;
    rollBus_=s.busErrors;
    for(unsigned i=0;i<axes;i++){
        lastRX_[i]=s.replies[i];
        receiptAt_[i]=s.now-s.age[i];
        baselineEpisodes_[i]=s.episodes[i];
    }
    lastTick_=s.now;
    sampled_=true;
}

bool Controller::vote(const Sample& s,float tolerance) {
    if(votes_ && !at(s.measured,anchor_,tolerance)) clearVotes();
    if(votes_ && s.now-lastVote_<vote_us)return false;
    if(votes_)for(unsigned i=0;i<axes;i++)
        if(!forward(s.replies[i]-voteRX_[i]))return false;
    if(!votes_){firstVote_=s.now;copy(s.measured,anchor_);}
    lastVote_=s.now;
    for(unsigned i=0;i<axes;i++)voteRX_[i]=s.replies[i];
    if(votes_<6)++votes_;
    return true;
}

bool Controller::request(const Sample& s) {
    if(active()){++duplicates_;request_=Reason::Duplicated;return false;}
    if(phase_==Phase::Fault){++denied_;request_=fault_;return false;}
    float limit[axes]{};
    Reason r=entry(s,limit);
    if(r==Reason::None)r=successive(s);
    if(r==Reason::None && votes_<6)r=Reason::Warming;
    if(r==Reason::None && !at(s.measured,anchor_,.02f))r=Reason::Unsteady;
    if(r==Reason::None) {
        shape_.prepare(s.measured,limit);
        if(!finite(shape_.seconds) || shape_.seconds>18.9f)r=Reason::Budget;
        // An unusually low stored speed must never be silently raised.
        for(unsigned i=1;i<=2;i++)
            if(absf(s.measured[i]-rest[i])>2.f*(limit[i]*360.f/float(ratio[i])))r=Reason::Budget;
    }
    request_=r;
    if(r!=Reason::None){
        clearVotes();sampled_=false;++denied_;
        return false;
    }
    copy(s.measured,initial_);
    copy(s.target,goal_);
    copy(s.speed,startingSpeeds_);
    copy(limit,caps_);
    frames_=0;
    start_=s.now;
    remember(s);
    moveTo(Phase::Pending,s.now);
    return true;
}

Reason Controller::track(const Sample& s) const {
    for(unsigned i=0;i<axes;i++){
        if(s.target[i]!=goal_[i] || s.speed[i]!=startingSpeeds_[i])return Reason::Changed;
        const float from=initial_[i],to=rest[i],actual=s.measured[i];
        if(actual<(from<to?from:to)-.25f || actual>(from>to?from:to)+.25f)return Reason::Corridor;
        if(phase_==Phase::Pending)continue;
        const float tolerance=support(i) && phase_!=Phase::TakeUp ? .10f : tube[i];
        if(absf(actual-priorReference_[i])>tolerance)return Reason::Tracking;
    }
    return Reason::None;
}

Reason Controller::advance(const Sample& s, Output& out) {
    const Reason r=track(s);
    if(r!=Reason::None)return r;
    if(phase_==Phase::Pending){
        // Re-check on the effective first tick. No wake, home or reset in this path.
        float checked[axes]{};
        const Reason check=entry(s,checked);
        if(check!=Reason::None)return check;
        if(!at(s.measured,initial_,.02f))return Reason::Unsteady;
        copy(s.measured,initial_);
        shape_.prepare(initial_,caps_);
        if(!finite(shape_.seconds)||shape_.seconds>18.9f)return Reason::Budget;
        for(unsigned i=0;i<axes;i++)
            priorReference_[i]=support(i)?rest[i]:initial_[i];
        moveTo(Phase::TakeUp,s.now);
    }

    copy(priorReference_,out.reference);
    if(phase_==Phase::TakeUp){
        if(s.now-phaseStart_>=progress_us)return Reason::NoProgress;
        // Do not count a stale "finished" bit from before the first output.
        if(frames_ && hasAll(s) && at(s.measured,priorReference_,.045f)){
            vote(s,.03f);
            if(votes_>=6 && s.now-firstVote_>=support_dwell_us)
                moveTo(Phase::Blend,s.now);
        }else clearVotes();
    }
    if(phase_==Phase::Blend){
        const u32 delta=s.now-phaseStart_;
        shape_.point(initial_,delta,out.reference);
        if(shape_.fraction(delta)>=1.f)moveTo(Phase::Verify,s.now);
    }else if(phase_==Phase::Verify){
        if(s.now-phaseStart_>=progress_us)return Reason::NoProgress;
        if(hasAll(s) && at(s.measured,rest,.1f)){
            vote(s,.03f);
            if(votes_>=6 && s.now-start_>=minimum_total_us)moveTo(Phase::Hold,s.now);
        }else clearVotes();
    }else if(phase_==Phase::Hold){
        if(!hasAll(s) || !at(s.measured,rest,.1f) || !at(s.measured,anchor_,.03f))return Reason::HoldLost;
    }

    float square=0;
    for(unsigned i=0;i<axes;i++){
        const float q=out.reference[i], cap=caps_[i];
        if(!legal(i,q)||!finite(cap)||!(cap>0.f)||cap>startingSpeeds_[i])return Reason::Limit;
        const float d=q-priorReference_[i];
        if(support(i) && q!=rest[i])return Reason::Limit;
        if(!support(i) && absf(q-rest[i])>absf(priorReference_[i]-rest[i])+.000001f)
            return Reason::Limit;
        square+=d*d;
        out.motorRps[i]=cap;
    }
    const float step=velocity_norm*float(s.now-lastTick_)*.000001f;
    if(!finite(square)||square>step*step)return Reason::Limit;
    copy(out.reference,priorReference_);
    out.first=frames_==0;
    out.valid=true;
    out.settled=phase_==Phase::Hold;
    ++frames_;
    return Reason::None;
}

void Controller::tick(const Sample& s, Output& out) {
    out=Output{};
    if(phase_==Phase::Off){
        float checked[axes]{};
        Reason r=entry(s,checked);
        if(r==Reason::None && sampled_){
            r=successive(s);
            if(s.now==lastTick_)r=Reason::Timing;
        }
        if(r!=Reason::None){
            clearVotes();sampled_=false;
        }else{
            vote(s,.02f);
            remember(s);
        }
        out.reason=r!=Reason::None?r:(votes_>=6?Reason::None:Reason::Warming);
    }else if(phase_!=Phase::Fault){
        Reason r=basic(s);
        const u32 held=s.now-start_;
        if(r==Reason::None && phase_!=Phase::Hold && held>=deadline_us && held<0x80000000u)
            r=Reason::Deadline;
        if(r==Reason::None)r=successive(s);
        if(r==Reason::None && s.now==lastTick_)r=Reason::Timing;
        if(r==Reason::None)r=advance(s,out);
        if(r!=Reason::None){
            stop(r);
            out=Output{};
        }else{
            remember(s);
            out.reason=Reason::None;
        }
    }
    if(phase_==Phase::Fault)out.reason=fault_;
    out.time=s.now;
    out.elapsed=phase_==Phase::Off?0U:s.now-start_;
    out.phase=phase_;
    out.frames=frames_;
}
} // namespace ref_lab
