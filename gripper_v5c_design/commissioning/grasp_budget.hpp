#pragma once
// Offline integration candidate. This function cannot emit frames, arm, retry, or advance a segment.
// Its argument is the remaining angular distance from the measured raw angle to the calibrated target.
#include <stdint.h>
namespace bcan {
namespace grasp_budget {
constexpr uint32_t DeadlineMs=14000;
constexpr unsigned Pitch=240, FinePitch=64, FineAt=480, CloseRpm=5, FineRpm=2;
constexpr unsigned Tolerance=38;
constexpr unsigned TickBoundMs=10;  // Evaluation envelope: 5..10 ms; one valid reply before the next service.
constexpr unsigned PollLen=6;
constexpr unsigned FeedbackMs=2*PollLen*TickBoundMs;
constexpr unsigned StartAndSettleMs=3*PollLen*TickBoundMs;
inline uint32_t ceilRatio(uint32_t x,uint32_t y){return x/y+(x%y!=0);}
inline uint32_t leg(unsigned counts,unsigned rpm) {
 // Trapezoidal upper estimate under acc=2: d/v + v/a. Also bounds a shorter triangular move.
 // One incomplete polling cycle and one full feedback scan after each step.
 return ceilRatio(60000u*counts,16384u*rpm)+ceilRatio(127u*rpm,10u)+FeedbackMs;
}
inline uint32_t estimate(unsigned distance,unsigned allowedRpm) {
 if(!allowedRpm||allowedRpm>12||distance>=16384)return UINT32_MAX;
 const unsigned fast=allowedRpm<CloseRpm?allowedRpm:CloseRpm;
 const unsigned slow=allowedRpm<FineRpm?allowedRpm:FineRpm;
 const unsigned full=distance>FineAt?ceilRatio(distance-FineAt,Pitch):0u;
 // Reserve the longest fine approach when there is any coarse travel. A transition
 // from 480 to 481 counts must not make the admission budget smaller.
 const unsigned rem=full?FineAt:distance;
 const unsigned fine=rem>Tolerance?ceilRatio(rem-Tolerance,FinePitch):0u;
 uint32_t ms=StartAndSettleMs+full*leg(Pitch,fast);
 if(fine) {
   const unsigned last=rem-(fine-1u)*FinePitch;
   ms+=(fine-1u)*leg(FinePitch,slow)+leg(last>FinePitch?FinePitch:last,slow);
 }
 return ms;
}
inline bool fits(unsigned distance,unsigned allowedRpm) {
 return estimate(distance,allowedRpm)<=DeadlineMs;
}
} // namespace grasp_budget
} // namespace bcan
