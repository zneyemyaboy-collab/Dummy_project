// Host-only. No serial port, HAL, or robot needed.
#include "../Robot/instances/idle_can_poll.h"
#include "../Robot/instances/stream_controller.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstdint>
#include <vector>

using namespace idle_can;
constexpr uint32_t limit = stream::Config{}.staleUs;
static_assert(limit == 25000, "Do not change the motor feedback safety threshold");
static_assert(stream::kStateBytes == 30, "USB wire size changed");

static void checkSchedule() {
    Poller p;
    Diagnostics d;
    std::vector<unsigned> nodes;
    auto send = [&](uint8_t n){ nodes.push_back(n); return true; };
    p.service(false, false, 0, d, send);
    assert(nodes.empty() && !p.pending());
    // A real notification replaces pending idle work. Timeouts never trigger motion.
    p.service(true, false, 1000, d, send);
    p.service(false, false, 3100, d, send);
    assert(p.pending() && d.periodic);
    p.service(false, true, 5000, d, send);
    assert(!p.pending() && !d.periodic && nodes.size() == 2);
    for (unsigned i=0; i<40; ++i) p.service(true, true, 6000+5000*i, d, send);
    assert(nodes.size() == 2);
    p.service(true, false, 210000, d, send);
    p.service(false, false, 212000, d, send);
    p.service(false, false, 214900, d, send);
    p.service(true, false, 215000, d, send);
    assert(d.crowdedSlots == 1 && nodes.size() == 5);
    p.service(false, false, 217000, d, [](uint8_t n){assert(n==6); return false;});
    assert(d.axis[5].skipped==1 && d.axis[5].sent==0);
    p.service(false, false, 219000, d, send);
    assert(!p.pending());
    p.service(false, false, 221000, d, send);
    assert((nodes==std::vector<unsigned>{1,2,3,4,5,6}));
    assert(d.axis[5].sent==1);
    // No timer notifications: never free-run, even after a long stall.
    p.service(true,false,300000,d,send);
    assert(nodes.size()==7 && nodes.back()==1);
}

static void checkExpiry() {
    Axis a;
    a.sample(10,0,limit);
    assert(a.ageUs==UINT32_MAX && a.stale);
    a.onReply();
    uint32_t last=UINT32_MAX-9000;
    a.sample(last+25000,last,limit);
    assert(a.ageUs==25000 && !a.stale);
    a.sample(last+25001,last,limit);
    assert(a.stale && a.staleEpisodes==2);
    a.sample(last+255001,last,limit);
    assert(!a.seen && a.staleEpisodes==2);
    assert(a.age(last+10,last)==UINT32_MAX); // old clock value reached again
    a.onReply();
    a.sample(last+30,last+15,limit);
    assert(a.ageUs==15 && !a.stale && a.replies==2);
}

// A 200 Hz control timer, 1 kHz kernel tick and 0.4 ms response time.
// The task wait for two ticks expires after one to two milliseconds.
// Drop 0/1/2 consecutive replies on J4. Packet loss must not hold up J5/J6.
static void runBus(unsigned phase, unsigned losses) {
    Poller poll;
    Diagnostics d;
    uint32_t base=UINT32_MAX-20000;
    uint32_t last[6]{}, peak[6]{};
    unsigned count=0;
    for (unsigned cycle=0; cycle<2000; ++cycle) {
        for (unsigned slot=0; slot<3; ++slot) {
            const uint32_t t=base + cycle*5000 + (slot ? 2000*slot-phase : 0);
            for (unsigned i=0;i<6;i++) {
                d.axis[i].sample(t,last[i],limit);
                if(cycle>3) peak[i]=std::max(peak[i],d.axis[i].age(t,last[i]));
            }
            poll.service(slot==0,false,t,d,[&](uint8_t n) {
                assert(n==1+(count++%6));
                if (n!=4 || cycle<100 || cycle>=100+2*losses) {
                    last[n-1]=t+400;
                    d.axis[n-1].onReply();
                }
                return true;
            });
        }
    }
    assert(count==6000 && !poll.pending());
    for (unsigned i=0;i<6;i++) {
        assert(d.axis[i].sent==1000);
        assert(d.axis[i].replies==1000-(i==3 ? losses : 0));
        if (i==3 && losses==2) assert(peak[i]>limit);
        else assert(peak[i]<limit);
    }
}

int main() {
    checkSchedule();
    checkExpiry();
    for (unsigned phase=0; phase<1000; ++phase)
        for (unsigned losses=0; losses<3; ++losses)
            runBus(phase,losses);
    std::puts("PASS idle CAN: 3000 phase/loss cases, busy, mode transitions, wrap, disconnection");
}
