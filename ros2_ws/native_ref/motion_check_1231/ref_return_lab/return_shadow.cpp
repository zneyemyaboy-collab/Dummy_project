#include "return_shadow.hpp"

#ifdef REF_RETURN_LAB
extern "C" const char ref_return_lab_marker[] =
    "REF_RETURN_LAB_1231 | SHADOW ONLY | NO MOTOR CAN TX | NOT A LIVE RELEASE";
#endif

namespace ref_lab {
volatile Trace shadowTrace{};
Shadow shadow;

void Shadow::heartbeat(u32 now) {
    if(seen_ && now-beat_>=peerTimeoutUs && control_.active()){
        control_.stop(now-beat_>=0x80000000u ? Reason::Timing : Reason::Missing);
        clear();
    }
    seen_=true;
    beat_=now;
}

Sample Shadow::observed(const Sample& s) {
    Sample x=s;
    if(seen_ && s.now-beat_>=peerTimeoutUs){
        if(active())control_.stop(s.now-beat_>=0x80000000u ? Reason::Timing : Reason::Missing);
        seen_=false;
    }
    if(!seen_)x.telemetryOK=false;
    return x;
}

void Shadow::request(const Sample& s,bool on){
    if(!on){cancel();return;}
    const auto x=observed(s);
    const bool running=active();
    control_.request(x);
    if(!running)clear(); // No action in a request handler, even if it was accepted.
    // A duplicate never republishes a first frame. Its count appears on the next tick.
}

void Shadow::tick(const Sample& s) {
    const auto x=observed(s);
    control_.tick(x,output_);
    publish();
}

void Shadow::clear(){
    output_=Output{};
    output_.phase=control_.phase();
    output_.reason=control_.fault()!=Reason::None?control_.fault():control_.lastRequest();
    publish();
}

void Shadow::cancel(){
    seen_=false;
    control_.cancel();
    clear();
}
void Shadow::stop(){
    seen_=false;
    control_.stop();
    clear();
}
void Shadow::conflict(){
    if(active()){
        control_.stop(Reason::Conflict);
        clear();
    }
}

void Shadow::publish(){
    auto &t=shadowTrace;
    ++t.generation;
    __asm__ volatile ("":::"memory");
    t.identity=magic;
    t.now=output_.time; t.elapsed=output_.elapsed; t.frames=output_.frames;
    t.hostAge=seen_ && (output_.valid || output_.time) ? output_.time-beat_:UINT32_MAX;
    t.denied=control_.denied(); t.duplicates=control_.duplicates();
    t.phase=uint8_t(control_.phase()); t.reason=uint8_t(output_.reason);
    t.request=uint8_t(control_.lastRequest()); t.votes=uint8_t(control_.votes());
    t.valid=output_.valid; t.first=output_.first; t.settled=output_.settled;
    for(unsigned i=0;i<axes;++i){
        t.reference[i]=output_.reference[i];
        t.motorRps[i]=output_.motorRps[i];
    }
    __asm__ volatile ("":::"memory");
    ++t.generation;
}
} // namespace ref_lab
