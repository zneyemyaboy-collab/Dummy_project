#pragma once
#include "return_planner.hpp"

namespace ref_lab {
constexpr u32 peerTimeoutUs = 120000;
constexpr u32 magic = 0x52544c31u;

// Debugger observation only. An even unchanged generation means a complete
// snapshot. "valid" is a mathematical reference, never a hardware enable bit.
struct Trace {
    u32 generation, identity, now, elapsed, frames, hostAge, denied, duplicates;
    uint8_t phase, reason, request, votes, valid, first, settled, reserved;
    float reference[axes], motorRps[axes];
};
extern volatile Trace shadowTrace;

class Shadow {
public:
    void heartbeat(u32 now);
    void request(const Sample& s, bool on);
    void tick(const Sample& s);
    void cancel();
    void stop();
    void conflict();
    bool active() const { return control_.active(); }
    const Controller& inspect() const { return control_; }
    const Output& latest() const { return output_; }
private:
    Controller control_{};
    Output output_{};
    u32 beat_=0;
    bool seen_=false;
    void publish();
    void clear();
    Sample observed(const Sample& s);
};
extern Shadow shadow;
} // namespace ref_lab
