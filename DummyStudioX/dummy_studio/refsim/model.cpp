// Link the unmodified REF stream controller into a small offline fixture.
// Joint feedback follows the computed reference with a finite lag.
// This target has no platform drivers, USB access, CAN, or motor routines.
#include "stream_controller.h"
#include <cmath>
#include <algorithm>
#include <cstring>

#if defined(_WIN32)
#define EXPOSE extern "C" __declspec(dllexport)
#else
#define EXPOSE extern "C"
#endif

namespace {
struct Model {
    stream::Controller ctrl;
    float q[6], out[6];
    uint32_t clock = 0;
    bool frozen = false;
    uint32_t age = 3000;

    explicit Model(const float *initial) {
        const float low[6] = {-170,-75,35,-180,-120,-720};
        const float high[6]= {170,90,180,180,120,720};
        ctrl.SetLimits(low, high);
        std::copy(initial,initial+6,q);
        std::copy(q,q+6,out);
    }

    void advance(uint32_t now) {
        float cap[6]{};
        uint32_t ages[6];
        std::fill(ages,ages+6,age);
        while (now-clock >= 5000u) {
            clock += 5000u;
            if (ctrl.GetState()!=stream::STATE_IDLE)
                ctrl.Tick(clock,q,ages,out,cap);
            if (!frozen)
                for (int j=0; j<6; ++j) q[j] += (out[j]-q[j]) * .40f;
        }
    }
};
}
EXPOSE Model* ref_create(const float *q) { return new Model(q); }
EXPOSE void ref_destroy(Model *m) { delete m; }
EXPOSE void ref_advance(Model *m, uint32_t now, uint32_t age, int frozen) {
    m->age=age; m->frozen=frozen!=0; m->advance(now);
}
EXPOSE int ref_begin(Model *m, uint32_t now, uint32_t watchdog, float v, float a) {
    stream::Config cfg;
    cfg.timeoutUs = watchdog*1000;
    cfg.maxVel = v;
    cfg.maxAcc = a;
    return m->ctrl.Begin(m->q,now,cfg);
}
EXPOSE int ref_submit(Model *m, uint32_t now, uint8_t *payload) {
    stream::Command c{};
    return stream::ParseCommand(payload,32,&c) && m->ctrl.Submit(c,now);
}
EXPOSE void ref_stop(Model *m) { m->ctrl.RequestStop(); }
EXPOSE uint32_t ref_count(Model *m,int which) {
    const auto& s=m->ctrl.GetStats();
    return which==349?s.watchdog:s.clamped;
}
EXPOSE int ref_snapshot(Model *m, uint32_t now, uint8_t *bytes) {
    stream::StateSnapshot s{};
    s.timestampUs=now;
    s.seq=m->ctrl.LastSeq();
    s.flags=m->ctrl.Flags() | stream::FLAG_ENABLED;
    for(int j=0;j<6;++j) {
        s.measured[j]=m->q[j];
        if(std::fabs(m->q[j]-m->out[j])<.01f && std::fabs(m->ctrl.Velocity()[j])<.05f)
            s.flags |= 1u << (stream::kFinishedShift+j);
    }
    s.maxReplyAgeUs=m->age;
    s.trackingError=m->ctrl.TrackingError();
    s.state=m->ctrl.GetState();
    s.fault=m->ctrl.GetFault();
    return int(stream::PackState(s,bytes,30));
}
