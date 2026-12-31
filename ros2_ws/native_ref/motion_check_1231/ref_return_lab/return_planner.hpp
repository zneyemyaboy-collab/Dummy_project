#pragma once
// REF test build only. Pure planner: no hardware, no transport, no actuator callbacks.
#include <cstdint>
#include <cstddef>

namespace ref_lab {
using u32 = uint32_t;
constexpr unsigned axes = 6;
constexpr u32 max_age_us = 25000u;
constexpr u32 control_us = 5000u;
constexpr u32 vote_us = 40000u;
constexpr u32 deadline_us = 24000000u;
constexpr u32 progress_us = 2500000u;
constexpr u32 support_dwell_us = 250000u;
constexpr u32 minimum_total_us = 1500000u;
constexpr float rest[axes] = {0,-75,180,0,0,0};
constexpr float velocity_norm = .8f;
constexpr float lower[axes] = {-170,-75,35,-180,-120,-720};
constexpr float upper[axes] = {170,90,180,180,120,720};
constexpr float tube[axes] = {.1f,3.2f,3.1f,.15f,.15f,.5f};
constexpr uint8_t ratio[axes] = {50,50,50,50,50,1};
constexpr uint8_t all_finished = 0x7e;

enum class Phase : uint8_t { Off, Pending, TakeUp, Blend, Verify, Hold, Fault };
enum class Reason : uint8_t {
    None, Warming, Standby, Mode, Telemetry, Age, Sequence, Timing, NotFinite,
    Target, Ratio, Speed, Position, Unsteady, Duplicated, Deadline, Lag,
    Tracking, Corridor, NoProgress, Limit, Stop, Conflict, HoldLost, Changed,
    Missing, Budget, Refused
};

struct Sample {
    u32 now = 0, bad = 0, busErrors = 0;
    u32 age[axes]{}, replies[axes]{}, episodes[axes]{};
    float measured[axes]{}, target[axes]{}, speed[axes]{};
    uint8_t gearing[axes]{};
    uint8_t finished = 0;
    bool awake=false, idle=false, telemetryOK=false;
};

struct Output {
    float reference[axes]{}, motorRps[axes]{};
    bool valid=false, first=false, settled=false;
    Phase phase=Phase::Off;
    Reason reason=Reason::Warming;
    u32 time=0, elapsed=0, frames=0;
};

// Stateless four-axis geometry with a normalized smooth velocity ramp.
// The shape alone never admits a request. Admission is internal to Controller.
struct Curve {
    float span=0, ramp=0, rate=0, seconds=0;
    void prepare(const float (&start)[axes], const float (&caps)[axes]);
    float fraction(u32 elapsed) const;
    void point(const float (&start)[axes], u32 elapsed, float (&q)[axes]) const;
};

class Controller {
public:
    // A rejected request is consumed synchronously. There is no queued retry.
    bool request(const Sample& s);
    void cancel();
    void stop(Reason r=Reason::Stop);
    void tick(const Sample& s, Output& out);
    Phase phase() const { return phase_; }
    Reason fault() const { return fault_; }
    Reason lastRequest() const { return request_; }
    u32 denied() const { return denied_; }
    u32 duplicates() const { return duplicates_; }
    unsigned votes() const { return votes_; }
    bool active() const { return phase_!=Phase::Off && phase_!=Phase::Fault; }
private:
    Phase phase_=Phase::Off;
    Reason fault_=Reason::None, request_=Reason::Warming;
    u32 frames_=0, denied_=0, duplicates_=0;
    u32 start_=0, lastTick_=0, phaseStart_=0, lastVote_=0, firstVote_=0;
    u32 lastRX_[axes]{}, receiptAt_[axes]{}, voteRX_[axes]{}, baselineEpisodes_[axes]{};
    u32 rollBad_=0, rollBus_=0;
    bool sampled_=false;
    unsigned votes_=0;
    float anchor_[axes]{}, initial_[axes]{}, goal_[axes]{}, caps_[axes]{};
    float priorReference_[axes]{}, startingSpeeds_[axes]{};
    Curve shape_{};

    void clearVotes();
    void moveTo(Phase phase, u32 now);
    bool vote(const Sample& s, float tolerance);
    Reason basic(const Sample& s) const;
    Reason entry(const Sample& s, float (&limit)[axes]) const;
    Reason successive(const Sample& s) const;
    void remember(const Sample& s);
    Reason track(const Sample& s) const;
    Reason advance(const Sample& s, Output& out);
};
} // namespace ref_lab
