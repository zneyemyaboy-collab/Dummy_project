#pragma once
// Additional veto for the shadow image only. No state, I/O or permission path.
// 14-bit nominal encoder resolution is a fixture assumption, not a calibration.
#ifndef REF_RETURN_LAB
#error This file may only be used by the transport-inhibited bench image
#endif
#include "return_planner.hpp"
#include "rest_hold.h"

namespace ref_lab {
inline bool progressObserved(const float (&initial)[axes],const float (&actual)[axes]) {
    for(unsigned i=0;i<axes;++i) {
        if(!rest_hold::finite32(initial[i])||!rest_hold::finite32(actual[i]))return false;
        const float grid=360.f/(16384.f*float(ratio[i]));
        float d0=initial[i]-rest[i], d1=actual[i]-rest[i];
        if(d0<0.f)d0=-d0;
        if(d1<0.f)d1=-d1;
        // A sub-resolution request cannot prove mobility. Do not invent motion.
        // The original angle, stability, age and timeout tests still all apply.
        if(d0<3.f*grid)continue;
        const float half=.5f*(d0-grid);
        const float required=half>2.f*grid?half:2.f*grid;
        if(d0-d1<required)return false;
    }
    return true;
}
} // namespace ref_lab
