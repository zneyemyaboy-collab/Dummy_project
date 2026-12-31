#pragma once
// Bench candidate only. Additional veto and speed reduction for rising Resting
// edges. This has no transport, no commands, and no alternate enable path.
#include <cstdint>
#include "rest_hold.h"

namespace rest_start {

inline bool checkAndReduce(const float (&actual)[6], const float (&rest)[6],
                           const float (&target)[6], const uint32_t (&ageUs)[6],
                           float (&rps)[6]) {
    // These are the existing Resting-only entry conditions. Do not expand
    // any window to admit a pose that the independent host refuses.
    constexpr float lo[6]={-.1f,-78.2f,179.95f,-.15f,-.15f,-.5f};
    constexpr float hi[6]={ .1f,-74.95f,183.1f,.15f,.15f,.5f};
    constexpr float zero[6]={0.f,-75.f,180.f,0.f,0.f,0.f};
    constexpr float limit[6]={.1f,3.2f,3.1f,.15f,.15f,.5f};
    constexpr float first[6]={.5f,.5f,.5f,1.5f,1.5f,1.5f};
    // One output degree/second on J1 and J4..J6. Keep the existing,
    // previously exercised J2/J3 load take-up limits. Never increase a cap.
    constexpr float reduced[6]={50.f/360.f,.5f,.5f,50.f/360.f,50.f/360.f,1.f/360.f};
    if (target[1] < -75.f || target[2] > 180.f) return false;
    for(unsigned i=0;i<6;++i){
        if (!rest_hold::finite32(actual[i]) || !rest_hold::finite32(rest[i]) ||
            !rest_hold::finite32(target[i]) || !rest_hold::finite32(rps[i]) ||
            ageUs[i]>=25000u || rest[i]!=zero[i] || !(rps[i]>=1.f/51200.f) ||
            rps[i]>first[i] || actual[i]<lo[i] || actual[i]>hi[i]) return false;
        const float err=actual[i]-rest[i];
        const float goalDelta=target[i]-rest[i];
        if (err < -limit[i] || err > limit[i] ||
            goalDelta < -.01f || goalDelta > .01f) return false;
    }
    for(unsigned i=0;i<6;++i)
        if(rps[i]>reduced[i]) rps[i]=reduced[i];
    return true;
}
} // namespace rest_start
