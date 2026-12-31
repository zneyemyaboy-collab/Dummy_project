#ifndef DUMMY_STREAM_CONTROLLER_H
#define DUMMY_STREAM_CONTROLLER_H

/*
 * 流式伺服：参考轨迹发生器 + 看门狗（纯逻辑，不依赖 HAL，可在电脑上单元测试）。
 *
 * 上位机以任意频率发来 (q, v)，控制线程每 5 ms 调一次 Tick()：
 * 外推 → 限位/刹车距离 → 限速、限加速度 → 输出给电机的目标角与限速。
 * 设计说明见 K230_Dummy_USB/docs/FIRMWARE_STREAMING_SERVO_DESIGN.md。
 */

#include <cstddef>
#include <cstdint>

namespace stream
{

constexpr int kJoints = 6;
constexpr size_t kCommandBytes = 32;
constexpr size_t kStateBytes = 30;            // Fibre 单次回包上限
constexpr float kAngleScale = 10000.0f;       // int24，单位 0.0001°
constexpr float kVelocityScale = 100.0f;      // int16，单位 0.01°/s

enum State : uint8_t
{
    STATE_IDLE = 0,       // 不在流式模式
    STATE_RUNNING = 1,    // 正常跟随指令
    STATE_STOPPING = 2,   // 收到结束请求，减速到停后回 IDLE
    STATE_HALTED = 3      // 故障锁存：减速到停并保持，须重新 Begin
};

enum Fault : uint8_t
{
    FAULT_NONE = 0,
    FAULT_WATCHDOG = 1,       // 指令超时
    FAULT_MOTOR_STALE = 2,    // 电机回包过旧（掉线）
    FAULT_TRACKING = 3        // 参考与实测偏差过大（堵转、碰撞）
};

enum Flag : uint16_t
{
    FLAG_ENABLED = 1u << 0,
    FLAG_STREAMING = 1u << 1,
    FLAG_WATCHDOG = 1u << 2,
    FLAG_CLAMPED = 1u << 3,       // 最近一拍有关节被软限位钳制
    FLAG_REJECTED = 1u << 4,      // 最近一条指令被拒
    FLAG_MOTOR_STALE = 1u << 5,
    FLAG_TRACKING = 1u << 6,
    FLAG_STOPPING = 1u << 7,
    FLAG_HALTED = 1u << 8
};
constexpr int kFinishedShift = 9;   // 第 9～14 位：J1～J6 电机到位标志

struct Config
{
    uint32_t timeoutUs = 100000;     // 指令超时
    float maxVel = 20.0f;            // °/s
    float maxAcc = 60.0f;            // °/s²
    float softMargin = 2.0f;         // 软限位距硬限位
    float jumpReject = 5.0f;         // 指令离当前参考超过此值即拒绝
    uint32_t extrapolateUs = 50000;  // 最多按速度外推这么久
    float trackingLimit = 8.0f;      // 参考与实测偏差上限（J1～J5）
    // J6 直驱（减速比 1）、只转夹爪：J1 / J5 快速动作时会被甩开 9～24°（10-24 模式 B 实机 7 次保护停机全是它），
    // 单独放宽；仍保留上限，堵转 / 卡住时照样停
    float trackingLimitJ6 = 40.0f;
    uint32_t staleUs = 25000;        // 电机回包最大年龄
    float leadS = 0.0f;              // 给电机的目标超前量
    float catchUp = 5.0f;            // 限速余量，°/s
    float trackGain = 20.0f;         // 位置误差 → 速度，1/s
};

struct Command
{
    uint16_t seq;
    float q[kJoints];
    float v[kJoints];
};

struct Stats
{
    uint32_t accepted;
    uint32_t rejected;
    uint32_t outOfOrder;
    uint32_t watchdog;
    uint32_t clamped;
};

bool ParseCommand(const uint8_t* data, size_t length, Command* out);
size_t PackCommand(const Command& command, uint8_t* out, size_t capacity);

struct StateSnapshot
{
    uint32_t timestampUs;
    uint16_t seq;
    uint16_t flags;
    float measured[kJoints];
    uint32_t maxReplyAgeUs;
    float trackingError;
    uint8_t state;
    uint8_t fault;
};

size_t PackState(const StateSnapshot& snapshot, uint8_t* out, size_t capacity);

class Controller
{
public:
    void SetLimits(const float minDeg[kJoints], const float maxDeg[kJoints]);

    // 从实测角开始流式模式；HALTED 且参考已停稳时可直接重新 Begin。
    bool Begin(const float measured[kJoints], uint32_t nowUs, const Config& config);
    void RequestStop();
    void Abort();

    // 返回 true 表示指令被采纳
    bool Submit(const Command& command, uint32_t nowUs);

    // 每个控制周期调用；返回 false 表示不在流式模式、无需下发
    bool Tick(uint32_t nowUs, const float measured[kJoints], const uint32_t replyAgeUs[kJoints],
              float target[kJoints], float velCap[kJoints]);

    State GetState() const { return state_; }
    Fault GetFault() const { return fault_; }
    uint16_t LastSeq() const { return lastSeq_; }
    uint16_t Flags() const;
    float TrackingError() const { return trackingError_; }
    const float* Reference() const { return ref_; }
    const float* Velocity() const { return vel_; }
    const Stats& GetStats() const { return stats_; }
    const Config& GetConfig() const { return config_; }

private:
    void Halt(Fault fault);

    Config config_{};
    float lo_[kJoints]{};
    float hi_[kJoints]{};
    float softLo_[kJoints]{};
    float softHi_[kJoints]{};
    float ref_[kJoints]{};
    float vel_[kJoints]{};
    Command command_{};
    bool hasCommand_ = false;
    uint32_t commandUs_ = 0;
    uint32_t beginUs_ = 0;
    uint32_t lastTickUs_ = 0;
    bool ticked_ = false;
    uint16_t lastSeq_ = 0;
    bool lastRejected_ = false;
    bool clamped_ = false;
    float trackingError_ = 0;
    State state_ = STATE_IDLE;
    Fault fault_ = FAULT_NONE;
    Stats stats_{};
};

} // namespace stream

#endif // DUMMY_STREAM_CONTROLLER_H
