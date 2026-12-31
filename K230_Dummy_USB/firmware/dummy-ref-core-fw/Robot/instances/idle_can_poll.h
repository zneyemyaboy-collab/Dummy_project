#pragma once

#include <cstdint>

// Idle-only scheduling. No timer ISR sends, and no task delay in the motion path.
namespace idle_can {
constexpr unsigned kJoints = 6;
constexpr uint32_t kTimeoutMs = 2;
constexpr uint32_t kMinSpacingUs = 600;
constexpr uint32_t kExpiredUs = 255000;  // already saturated in the 30-byte stream snapshot

struct Axis {
    volatile uint32_t sent = 0;           // accepted by the CAN peripheral, not an ACK
    volatile uint32_t skipped = 0;        // busy or submission failure
    volatile uint32_t replies = 0;        // all valid 0x23 reports, including enabled mode
    volatile uint32_t ageUs = UINT32_MAX;
    volatile uint32_t staleEpisodes = 0;  // transitions, not missing-frame counts
    volatile bool seen = false;
    bool stale = false;

    // Called exclusively from the CAN1 receive callback after updating lastReplyUs.
    void onReply() { ++replies; seen = true; }

    // Caller holds the same critical section as the timestamp/angle snapshot.
    uint32_t age(uint32_t now, uint32_t lastReply) const {
        return seen ? now - lastReply : UINT32_MAX;
    }

    void sample(uint32_t now, uint32_t lastReply, uint32_t staleLimitUs) {
        ageUs = age(now, lastReply);
        if (ageUs > staleLimitUs && !stale) ++staleEpisodes;
        stale = ageUs > staleLimitUs;
        // Do not let a never-seen or long-disconnected node appear fresh at wrap.
        if (ageUs >= kExpiredUs) seen = false;
    }
};

struct Diagnostics {
    Axis axis[kJoints];                 // index 0..5 corresponds to J1..J6
    volatile uint32_t invalidRx = 0;
    volatile uint32_t crowdedSlots = 0;
    volatile uint32_t mergedRefreshes = 0;
    volatile bool periodic = false;
};
extern Diagnostics diag;

// A real 200 Hz notification admits one request and at most two timeout slots.
// With a 1 kHz kernel tick this gives about 10 ms per sweep. A notification
// supersedes any unused slots; no catch-up bursts and no extra control cycles.
class Poller {
    unsigned slots = 0;
    unsigned next = 0;
    uint32_t previous = 0;
    bool started = false;
public:
    bool pending() const { return slots != 0; }

    template<typename Submit>
    void service(bool tick, bool enabled, uint32_t now, Diagnostics& d, Submit submit) {
        if (enabled) {
            slots = 0;
            d.periodic = false;
            return;
        }
        if (tick) slots = 2;
        else if (slots) --slots;
        else return;
        d.periodic = true;
        if (started && now - previous < kMinSpacingUs) {
            ++d.crowdedSlots;
            return;
        }
        // A busy mailbox costs this slot. Retry at the next slot. A missing
        // reply never holds up the rest of the joints.
        if (!submit(static_cast<uint8_t>(next + 1))) {
            ++d.axis[next].skipped;
            return;
        }
        previous = now;
        started = true;
        ++d.axis[next].sent;
        next = (next + 1) % kJoints;
    }
};
} // namespace idle_can
