#include "stream_controller.h"

#include <cmath>

namespace stream
{

namespace
{

float Clamp(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

// now − then；then 比 now 还晚（另一线程刚取的时刻）时按 0 算，不能回绕成约 71 分钟
uint32_t Since(uint32_t now, uint32_t then)
{
    int32_t d = (int32_t) (now - then);
    return d > 0 ? (uint32_t) d : 0;
}

void PutU16(uint8_t* p, uint16_t v)
{
    p[0] = v & 0xFF;
    p[1] = (v >> 8) & 0xFF;
}

void PutU32(uint8_t* p, uint32_t v)
{
    for (int i = 0; i < 4; i++)
        p[i] = (v >> (8 * i)) & 0xFF;
}

void PutI16(uint8_t* p, float value)
{
    int32_t v = (int32_t) lroundf(Clamp(value, -32768.0f, 32767.0f));
    PutU16(p, (uint16_t) (int16_t) v);
}

void PutI24(uint8_t* p, float value)
{
    int32_t v = (int32_t) lroundf(Clamp(value, -8388608.0f, 8388607.0f));
    uint32_t u = (uint32_t) v;
    p[0] = u & 0xFF;
    p[1] = (u >> 8) & 0xFF;
    p[2] = (u >> 16) & 0xFF;
}

uint16_t GetU16(const uint8_t* p)
{
    return (uint16_t) (p[0] | (p[1] << 8));
}

int32_t GetI24(const uint8_t* p)
{
    int32_t v = p[0] | (p[1] << 8) | (p[2] << 16);
    if (v & 0x800000)
        v -= 0x1000000;
    return v;
}

int16_t GetI16(const uint8_t* p)
{
    return (int16_t) GetU16(p);
}

} // namespace


bool ParseCommand(const uint8_t* data, size_t length, Command* out)
{
    if (data == nullptr || out == nullptr || length < kCommandBytes)
        return false;

    out->seq = GetU16(data);
    for (int j = 0; j < kJoints; j++)
    {
        out->q[j] = (float) GetI24(data + 2 + 3 * j) / kAngleScale;
        out->v[j] = (float) GetI16(data + 20 + 2 * j) / kVelocityScale;
    }
    return true;
}


size_t PackCommand(const Command& command, uint8_t* out, size_t capacity)
{
    if (capacity < kCommandBytes)
        return 0;

    PutU16(out, command.seq);
    for (int j = 0; j < kJoints; j++)
    {
        PutI24(out + 2 + 3 * j, command.q[j] * kAngleScale);
        PutI16(out + 20 + 2 * j, command.v[j] * kVelocityScale);
    }
    return kCommandBytes;
}


size_t PackState(const StateSnapshot& snapshot, uint8_t* out, size_t capacity)
{
    if (capacity < kStateBytes)
        return 0;

    PutU32(out, snapshot.timestampUs);
    PutU16(out + 4, snapshot.seq);
    PutU16(out + 6, snapshot.flags);
    for (int j = 0; j < kJoints; j++)
        PutI24(out + 8 + 3 * j, snapshot.measured[j] * kAngleScale);

    uint32_t ageMs = snapshot.maxReplyAgeUs / 1000;
    out[26] = (uint8_t) (ageMs > 255 ? 255 : ageMs);
    float error = snapshot.trackingError * 10.0f;
    out[27] = (uint8_t) (error > 255.0f ? 255 : (error < 0 ? 0 : (int) lroundf(error)));
    out[28] = snapshot.state;
    out[29] = snapshot.fault;
    return kStateBytes;
}


void Controller::SetLimits(const float minDeg[kJoints], const float maxDeg[kJoints])
{
    for (int j = 0; j < kJoints; j++)
    {
        lo_[j] = minDeg[j];
        hi_[j] = maxDeg[j];
    }
}


bool Controller::Begin(const float measured[kJoints], uint32_t nowUs, const Config& config)
{
    if (state_ == STATE_RUNNING || state_ == STATE_STOPPING)
        return false;
    // 故障锁存后要等参考减速停稳才能重新开始，否则参考速度会被直接清零
    if (state_ == STATE_HALTED)
        for (float v : vel_)
            if (v != 0)
                return false;
    if (!(config.maxVel > 0) || !(config.maxAcc > 0) || config.timeoutUs == 0)
        return false;

    config_ = config;
    for (int j = 0; j < kJoints; j++)
    {
        if (!std::isfinite(measured[j]))
            return false;
        ref_[j] = measured[j];
        vel_[j] = 0;
        // 软限位 = 硬限位往里收 softMargin；起点本来就在边上（休息位 J2=−75、J3=180）时放宽到起点，
        // 否则一开始就会被“拉回”软限位内，产生上位机没要求的动作。
        softLo_[j] = fminf(lo_[j] + config_.softMargin, measured[j]);
        softHi_[j] = fmaxf(hi_[j] - config_.softMargin, measured[j]);
    }
    hasCommand_ = false;
    beginUs_ = nowUs;
    ticked_ = false;
    lastRejected_ = false;
    clamped_ = false;
    trackingError_ = 0;
    fault_ = FAULT_NONE;
    state_ = STATE_RUNNING;
    return true;
}


void Controller::RequestStop()
{
    if (state_ == STATE_RUNNING)
        state_ = STATE_STOPPING;
    else if (state_ == STATE_HALTED)
    {
        // 故障锁存时结束 = 先确认已停，再回 IDLE
        bool still = true;
        for (float v : vel_)
            if (fabsf(v) > 1e-4f)
                still = false;
        state_ = still ? STATE_IDLE : STATE_STOPPING;
    }
}


void Controller::Abort()
{
    state_ = STATE_IDLE;
    hasCommand_ = false;
    for (float& v : vel_)
        v = 0;
}


void Controller::Halt(Fault fault)
{
    fault_ = fault;
    state_ = STATE_HALTED;
    if (fault == FAULT_WATCHDOG)
        stats_.watchdog++;
}


bool Controller::Submit(const Command& command, uint32_t nowUs)
{
    if (state_ != STATE_RUNNING)
    {
        lastRejected_ = true;
        stats_.rejected++;
        return false;
    }
    if (hasCommand_ && (int16_t) (command.seq - lastSeq_) <= 0)
    {
        stats_.outOfOrder++;
        return false;
    }
    for (int j = 0; j < kJoints; j++)
    {
        if (!std::isfinite(command.q[j]) || !std::isfinite(command.v[j]) ||
            fabsf(command.q[j] - ref_[j]) > config_.jumpReject)
        {
            lastRejected_ = true;
            stats_.rejected++;
            return false;
        }
    }

    command_ = command;
    for (float& v : command_.v)
        v = Clamp(v, -config_.maxVel, config_.maxVel);
    commandUs_ = nowUs;
    hasCommand_ = true;
    lastSeq_ = command.seq;
    lastRejected_ = false;
    stats_.accepted++;
    return true;
}


bool Controller::Tick(uint32_t nowUs, const float measured[kJoints], const uint32_t replyAgeUs[kJoints],
                      float target[kJoints], float velCap[kJoints])
{
    if (state_ == STATE_IDLE)
        return false;

    float dt = 0.005f;
    if (ticked_)
    {
        uint32_t elapsed = Since(nowUs, lastTickUs_);
        dt = Clamp((float) elapsed * 1e-6f, 0.001f, 0.02f);
    }
    ticked_ = true;
    lastTickUs_ = nowUs;

    // 各关节按自己的上限判停机；上报的跟踪偏差只取 J1～J5（K230 据此把目标留在拒收门限内，
    // J6 被甩开不该让它把 J1～J5 的步长收紧）
    trackingError_ = 0;
    bool overLimit = false;
    for (int j = 0; j < kJoints; j++)
    {
        float error = fabsf(ref_[j] - measured[j]);
        float limit = j == kJoints - 1 ? config_.trackingLimitJ6 : config_.trackingLimit;
        if (error > limit)
            overLimit = true;
        if (j < kJoints - 1 && error > trackingError_)
            trackingError_ = error;
    }

    if (state_ == STATE_RUNNING)
    {
        uint32_t sinceCommand = Since(nowUs, hasCommand_ ? commandUs_ : beginUs_);
        bool stale = false;
        for (int j = 0; j < kJoints; j++)
            if (replyAgeUs[j] > config_.staleUs)
                stale = true;

        if (sinceCommand > config_.timeoutUs)
            Halt(FAULT_WATCHDOG);
        else if (stale)
            Halt(FAULT_MOTOR_STALE);
        else if (overLimit)
            Halt(FAULT_TRACKING);
    }

    // 积分前的参考对应上一拍（nowUs − dt），误差要和那一刻的目标比；
    // 积分 v·dt 之后参考正好落在本拍目标上，否则稳态会超前一拍
    uint32_t age = hasCommand_ ? Since(nowUs, commandUs_) : 0;
    bool extrapolating = hasCommand_ && age <= config_.extrapolateUs;
    float ageS = (float) (age < config_.extrapolateUs ? age : config_.extrapolateUs) * 1e-6f - dt;

    bool clamped = false;
    bool moving = false;
    for (int j = 0; j < kJoints; j++)
    {
        float lo = softLo_[j];
        float hi = softHi_[j];
        float desired = 0;

        if (state_ == STATE_RUNNING && hasCommand_)
        {
            float feedForward = extrapolating ? command_.v[j] : 0.0f;
            float goal = command_.q[j] + command_.v[j] * ageS;
            if (goal < lo || goal > hi)
            {
                goal = Clamp(goal, lo, hi);
                clamped = true;
            }
            float error = goal - ref_[j];
            // 能在目标处停下：相对速度不超过 sqrt(2·a·|e|)
            float brake = sqrtf(2.0f * config_.maxAcc * fabsf(error));
            float correction = Clamp(config_.trackGain * error, -brake, brake);
            desired = feedForward + correction;
        }

        desired = Clamp(desired, -config_.maxVel, config_.maxVel);

        // 软限位刹车距离：朝限位方向的速度不超过能在限位前停下的速度
        if (desired > 0)
            desired = fminf(desired, sqrtf(2.0f * config_.maxAcc * fmaxf(hi - ref_[j], 0.0f)));
        else if (desired < 0)
            desired = fmaxf(desired, -sqrtf(2.0f * config_.maxAcc * fmaxf(ref_[j] - lo, 0.0f)));

        float step = config_.maxAcc * dt;
        vel_[j] += Clamp(desired - vel_[j], -step, step);
        if (fabsf(vel_[j]) < 1e-4f && desired == 0)
            vel_[j] = 0;
        ref_[j] += vel_[j] * dt;

        if (ref_[j] < lo || ref_[j] > hi)
        {
            ref_[j] = Clamp(ref_[j], lo, hi);
            vel_[j] = 0;
        }

        if (vel_[j] != 0)
            moving = true;

        target[j] = ref_[j] + vel_[j] * config_.leadS;
        velCap[j] = fabsf(vel_[j]) * 1.3f + config_.catchUp;
    }

    clamped_ = clamped;
    if (clamped)
        stats_.clamped++;

    if (state_ == STATE_STOPPING && !moving)
        state_ = STATE_IDLE;

    return true;
}


uint16_t Controller::Flags() const
{
    uint16_t flags = 0;
    if (state_ == STATE_RUNNING || state_ == STATE_STOPPING || state_ == STATE_HALTED)
        flags |= FLAG_STREAMING;
    if (fault_ == FAULT_WATCHDOG)
        flags |= FLAG_WATCHDOG;
    if (clamped_)
        flags |= FLAG_CLAMPED;
    if (lastRejected_)
        flags |= FLAG_REJECTED;
    if (fault_ == FAULT_MOTOR_STALE)
        flags |= FLAG_MOTOR_STALE;
    if (fault_ == FAULT_TRACKING)
        flags |= FLAG_TRACKING;
    if (state_ == STATE_STOPPING)
        flags |= FLAG_STOPPING;
    if (state_ == STATE_HALTED)
        flags |= FLAG_HALTED;
    return flags;
}

} // namespace stream
