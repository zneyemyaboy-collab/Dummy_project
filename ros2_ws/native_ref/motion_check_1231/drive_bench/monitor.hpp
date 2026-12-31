#pragma once
// For the CPU-only fault bench. There is no boot image, CAN controller or
// power pin. An inhibit is an analytic signal, not a claim of physical stop.
#if !defined(CPU_FIXTURE_ONLY)
#error Restricted to the no-I/O test fixture
#endif
#include <cstdint>
#include <cstring>
namespace isolation {
enum class Fault:uint32_t {None, UnknownBaseline, LateEnable, UnexpectedPosition,
    DuplicateEnable, Deadline, BadPayload, OutOfOrder, InputLost, DriveFault, PermissionRemoved};
enum class Phase:uint32_t {Off, AwaitFirst, Observing, Closed, Reject};
struct Monitor {
    Phase phase=Phase::Off;
    Fault latched=Fault::None;
    uint32_t last=0;
    uint32_t expiry=500;  // model hypothesis: 25 ms x 20 software ticks/ms
    uint32_t blocked=0;
    bool permitInFixture=false;
    // Freshness and tests reset only when the whole independent fixture is rebuilt.
    bool reject(Fault reason) {
        if(latched==Fault::None)latched=reason;
        ++blocked;
        phase=Phase::Reject;
        return false;
    }
    bool watching()const{return phase==Phase::AwaitFirst||phase==Phase::Observing;}
    void checkTime(uint32_t now) {
        if(!watching())return;
        if(now-last>=0x80000000u)reject(Fault::OutOfOrder);
        else if(now-last>=expiry)reject(Fault::Deadline);
    }
    void close(){
        if(phase!=Phase::Reject)phase=Phase::Closed;
        permitInFixture=false;
    }
    bool begin(uint32_t now,bool knownNeutral){
        checkTime(now);
        if(watching())return reject(Fault::DuplicateEnable);
        if(phase!=Phase::Off)return reject(Fault::LateEnable);
        if(!permitInFixture||!knownNeutral)return reject(Fault::UnknownBaseline);
        phase=Phase::AwaitFirst;last=now;
        return true;
    }
    static bool finite(float f){
        uint32_t x;
        std::memcpy(&x,&f,sizeof(x));
        return (x&0x7f800000u)!=0x7f800000u;
    }
    bool observeReference(uint32_t now,float value,float cap,float ceiling) {
        checkTime(now);
        if(!watching())return reject(Fault::UnexpectedPosition);
        if(!permitInFixture)return reject(Fault::PermissionRemoved);
        if(!finite(value)||!finite(cap)||!finite(ceiling)||!(cap>=1.f/51200.f)||
           !(ceiling>0.f)||cap>ceiling)return reject(Fault::BadPayload);
        last=now;phase=Phase::Observing;
        return true;
    }
    bool valid()const{return watching()&&latched==Fault::None;}
};
}
