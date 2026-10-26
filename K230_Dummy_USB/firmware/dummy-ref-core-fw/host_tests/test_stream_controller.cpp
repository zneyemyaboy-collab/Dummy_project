// 流式伺服参考发生器的电脑端单元测试（不进固件，CMake 的 GLOB 不包含 host_tests/）。
// 编译运行：g++ -std=c++17 -O1 -I../Robot/instances test_stream_controller.cpp ../Robot/instances/stream_controller.cpp -o t && ./t

#include "stream_controller.h"

#include <cmath>
#include <cstdio>
#include <cstring>

using namespace stream;

static int failures = 0;
static int checks = 0;

#define CHECK(cond)                                                                 \
    do {                                                                            \
        checks++;                                                                   \
        if (!(cond)) {                                                              \
            failures++;                                                             \
            std::printf("  失败 %s:%d  %s\n", __FILE__, __LINE__, #cond);           \
        }                                                                           \
    } while (0)

#define CHECK_NEAR(a, b, tol) CHECK(std::fabs((double) (a) - (double) (b)) <= (tol))

static const float kMin[kJoints] = {-170, -75, 35, -180, -120, -720};
static const float kMax[kJoints] = {170, 90, 180, 180, 120, 720};
static const float kRest[kJoints] = {0, -75, 180, 0, -7.2f, 0};
static const float kMid[kJoints] = {0, -40, 120, 0, 20, 0};
static const uint32_t kFresh[kJoints] = {3000, 3000, 3000, 3000, 3000, 3000};
static const uint32_t kTick = 5000;

struct Sim
{
    Controller c;
    float meas[kJoints];
    float target[kJoints];
    float cap[kJoints];
    uint32_t now = 1000000;

    explicit Sim(const float start[kJoints], Config cfg = Config())
    {
        c.SetLimits(kMin, kMax);
        std::memcpy(meas, start, sizeof(meas));
        c.Begin(meas, now, cfg);
    }

    // 理想电机：实测 = 上一拍参考
    void Tick(bool followRef = true)
    {
        now += kTick;
        c.Tick(now, meas, kFresh, target, cap);
        if (followRef)
            std::memcpy(meas, c.Reference(), sizeof(meas));
    }

    bool Send(uint16_t seq, const float q[kJoints], const float v[kJoints])
    {
        Command cmd{};
        cmd.seq = seq;
        std::memcpy(cmd.q, q, sizeof(cmd.q));
        std::memcpy(cmd.v, v, sizeof(cmd.v));
        return c.Submit(cmd, now);
    }
};

static void TestPacking()
{
    std::printf("打包与解析\n");
    Command cmd{};
    cmd.seq = 65534;
    float q[kJoints] = {12.3456f, -75.0f, 180.0f, -0.0001f, 119.9999f, -719.5f};
    float v[kJoints] = {10.5f, -20.25f, 0, 327.0f, -327.0f, 0.01f};
    std::memcpy(cmd.q, q, sizeof(q));
    std::memcpy(cmd.v, v, sizeof(v));
    uint8_t buf[kCommandBytes];
    CHECK(PackCommand(cmd, buf, sizeof(buf)) == kCommandBytes);
    Command back{};
    CHECK(ParseCommand(buf, sizeof(buf), &back));
    CHECK(back.seq == 65534);
    for (int j = 0; j < kJoints; j++)
    {
        CHECK_NEAR(back.q[j], q[j], 0.00006);
        CHECK_NEAR(back.v[j], v[j], 0.006);
    }
    CHECK(!ParseCommand(buf, kCommandBytes - 1, &back));

    StateSnapshot s{};
    s.timestampUs = 0x01020304;
    s.seq = 0x0506;
    s.flags = 0x0708;
    s.measured[0] = -0.0001f;
    s.measured[5] = 720.0f;
    s.maxReplyAgeUs = 3999;
    s.trackingError = 1.26f;
    s.state = STATE_HALTED;
    s.fault = FAULT_WATCHDOG;
    uint8_t out[kStateBytes];
    CHECK(PackState(s, out, sizeof(out)) == kStateBytes);
    CHECK(out[0] == 0x04 && out[3] == 0x01);
    CHECK(out[4] == 0x06 && out[5] == 0x05);
    CHECK(out[6] == 0x08 && out[7] == 0x07);
    CHECK(out[8] == 0xFF && out[9] == 0xFF && out[10] == 0xFF);   // −1 → 0xFFFFFF
    int32_t j6 = out[23] | (out[24] << 8) | (out[25] << 16);
    CHECK(j6 == 7200000);
    CHECK(out[26] == 3);
    CHECK(out[27] == 13);
    CHECK(out[28] == STATE_HALTED && out[29] == FAULT_WATCHDOG);
    CHECK(PackState(s, out, kStateBytes - 1) == 0);
}

static void TestHoldAndWatchdog()
{
    std::printf("无指令保持 → 看门狗\n");
    Sim sim(kMid);
    for (int i = 0; i < 19; i++)
        sim.Tick();
    CHECK(sim.c.GetState() == STATE_RUNNING);
    for (int j = 0; j < kJoints; j++)
        CHECK_NEAR(sim.c.Reference()[j], kMid[j], 1e-6);
    for (int i = 0; i < 3; i++)
        sim.Tick();
    CHECK(sim.c.GetState() == STATE_HALTED);
    CHECK(sim.c.GetFault() == FAULT_WATCHDOG);
    CHECK(sim.c.Flags() & FLAG_WATCHDOG);
    CHECK(sim.c.Flags() & FLAG_HALTED);
    CHECK(sim.c.GetStats().watchdog == 1);

    float v[kJoints] = {};
    CHECK(!sim.Send(1, kMid, v));   // 锁存后拒绝
    Config cfg;
    CHECK(sim.c.Begin(sim.meas, sim.now, cfg));   // 可重新开始
    CHECK(sim.c.GetState() == STATE_RUNNING);
    CHECK(sim.c.GetFault() == FAULT_NONE);
}

static void TestStepLimits()
{
    std::printf("阶跃：限速、限加速度、不超调\n");
    Config cfg;
    cfg.maxVel = 20;
    cfg.maxAcc = 60;
    Sim sim(kMid, cfg);
    float goal[kJoints];
    std::memcpy(goal, kMid, sizeof(goal));
    goal[0] += 4.0f;
    float zero[kJoints] = {};
    float lastV = 0, maxV = 0, maxA = 0, maxPos = -1e9f;
    uint16_t seq = 1;
    for (int i = 0; i < 400; i++)
    {
        if (i % 6 == 0)
            CHECK(sim.Send(seq++, goal, zero));
        sim.Tick();
        float v = sim.c.Velocity()[0];
        maxV = std::fmax(maxV, std::fabs(v));
        maxA = std::fmax(maxA, std::fabs(v - lastV) / 0.005f);
        lastV = v;
        maxPos = std::fmax(maxPos, sim.c.Reference()[0]);
        for (int j = 1; j < kJoints; j++)
            CHECK_NEAR(sim.c.Reference()[j], kMid[j], 1e-6);
    }
    CHECK_NEAR(sim.c.Reference()[0], goal[0], 1e-3);
    CHECK(maxV <= 20.0f + 1e-3f);
    CHECK(maxA <= 60.0f + 1e-2f);
    CHECK(maxPos <= goal[0] + 0.05f);
    CHECK(sim.c.GetState() == STATE_RUNNING);
}

static void TestRampFeedForward()
{
    std::printf("匀速跟随：速度前馈，稳态滞后小\n");
    Config cfg;
    cfg.maxVel = 30;
    cfg.maxAcc = 120;
    Sim sim(kMid, cfg);
    float q[kJoints], v[kJoints] = {};
    std::memcpy(q, kMid, sizeof(q));
    v[0] = 10.0f;
    uint16_t seq = 1;
    float worstLag = 0;
    uint32_t start = sim.now;
    for (int i = 0; i < 600; i++)
    {
        if (i % 7 == 0)   // 约 28.6 Hz 发指令
        {
            float t = (float) (sim.now - start) * 1e-6f;
            q[0] = kMid[0] + 10.0f * t;
            sim.Send(seq++, q, v);
        }
        sim.Tick();
        if (i > 200)
        {
            float t = (float) (sim.now - start) * 1e-6f;
            worstLag = std::fmax(worstLag, std::fabs(sim.c.Reference()[0] - (kMid[0] + 10.0f * t)));
        }
    }
    CHECK(worstLag < 0.05f);
    CHECK_NEAR(sim.c.Velocity()[0], 10.0f, 0.2);
}

static void TestRejectAndOrder()
{
    std::printf("跳变拒绝、乱序、序号回绕\n");
    Sim sim(kMid);
    float q[kJoints], v[kJoints] = {};
    std::memcpy(q, kMid, sizeof(q));
    CHECK(sim.Send(65535, q, v));
    CHECK(sim.Send(0, q, v));            // 回绕后更新
    CHECK(!sim.Send(65535, q, v));       // 旧序号
    CHECK(sim.c.GetStats().outOfOrder == 1);
    q[2] += 6.0f;
    CHECK(!sim.Send(1, q, v));           // 跳变 6° > 5°
    CHECK(sim.c.Flags() & FLAG_REJECTED);
    q[2] = kMid[2] + 1.0f;
    CHECK(sim.Send(2, q, v));
    CHECK(!(sim.c.Flags() & FLAG_REJECTED));
    q[1] = NAN;
    CHECK(!sim.Send(3, q, v));
}

static void TestSoftLimits()
{
    std::printf("休息位贴着硬限位：不被拉动，不越界，可往回\n");
    Sim sim(kRest);
    float q[kJoints], v[kJoints] = {};
    std::memcpy(q, kRest, sizeof(q));
    uint16_t seq = 1;
    for (int i = 0; i < 100; i++)
    {
        if (i % 6 == 0)
            sim.Send(seq++, q, v);
        sim.Tick();
    }
    CHECK_NEAR(sim.c.Reference()[1], -75.0, 1e-6);
    CHECK_NEAR(sim.c.Reference()[2], 180.0, 1e-6);

    q[1] = -78.0f;   // 越过硬限位
    q[2] = 183.0f;
    for (int i = 0; i < 200; i++)
    {
        if (i % 6 == 0)
            sim.Send(seq++, q, v);
        sim.Tick();
        CHECK(sim.c.Reference()[1] >= -75.0f - 1e-6f);
        CHECK(sim.c.Reference()[2] <= 180.0f + 1e-6f);
    }
    CHECK(sim.c.GetStats().clamped > 0);

    q[1] = -72.0f;   // 往里走可以
    q[2] = 177.0f;
    for (int i = 0; i < 300; i++)
    {
        if (i % 6 == 0)
            sim.Send(seq++, q, v);
        sim.Tick();
    }
    CHECK_NEAR(sim.c.Reference()[1], -72.0, 1e-3);
    CHECK_NEAR(sim.c.Reference()[2], 177.0, 1e-3);

    std::printf("中间位置：软限位 = 硬限位往里 2°，提前刹车\n");
    float start[kJoints] = {165, -40, 120, 0, 0, 0};
    Config cfg;
    cfg.maxVel = 20;
    cfg.maxAcc = 60;
    Sim far(start, cfg);
    float goal[kJoints];
    std::memcpy(goal, start, sizeof(goal));
    float vel[kJoints] = {};
    vel[0] = 20.0f;
    uint32_t t0 = far.now;
    for (int i = 0; i < 400; i++)
    {
        if (i % 6 == 0)
        {
            goal[0] = start[0] + 20.0f * (float) (far.now - t0) * 1e-6f;
            if (std::fabs(goal[0] - far.c.Reference()[0]) > 4.5f)
                goal[0] = far.c.Reference()[0] + 4.5f;
            far.Send((uint16_t) (i + 1), goal, vel);
        }
        far.Tick();
        CHECK(far.c.Reference()[0] <= 168.0f + 1e-4f);
    }
    CHECK_NEAR(far.c.Reference()[0], 168.0, 1e-3);
}

static void TestWatchdogDeceleration()
{
    std::printf("运动中断流：超时后按加速度上限减速停下\n");
    Config cfg;
    cfg.maxVel = 20;
    cfg.maxAcc = 60;
    cfg.timeoutUs = 100000;
    Sim sim(kMid, cfg);
    float q[kJoints], v[kJoints] = {};
    std::memcpy(q, kMid, sizeof(q));
    v[0] = 20.0f;
    uint16_t seq = 1;
    uint32_t t0 = sim.now;
    for (int i = 0; i < 200; i++)
    {
        if (i % 6 == 0)
        {
            q[0] = kMid[0] + 20.0f * (float) (sim.now - t0) * 1e-6f;
            sim.Send(seq++, q, v);
        }
        sim.Tick();
    }
    CHECK_NEAR(sim.c.Velocity()[0], 20.0, 0.5);
    float lastCmd = q[0];
    int ticksToHalt = 0;
    while (sim.c.GetState() == STATE_RUNNING && ticksToHalt < 100)
    {
        sim.Tick();
        ticksToHalt++;
    }
    CHECK(sim.c.GetFault() == FAULT_WATCHDOG);
    CHECK(ticksToHalt >= 19 && ticksToHalt <= 22);   // 100 ms / 5 ms
    int ticksToStop = 0;
    while (sim.c.Velocity()[0] != 0 && ticksToStop < 200)
    {
        sim.Tick();
        ticksToStop++;
    }
    CHECK(ticksToStop <= 70);   // 20/60 s ≈ 67 拍
    // 外推 50 ms + 刹车距离 v²/2a ≈ 3.3°
    CHECK(sim.c.Reference()[0] < lastCmd + 1.0f + 3.4f + 2.0f);
    float hold = sim.c.Reference()[0];
    for (int i = 0; i < 50; i++)
        sim.Tick();
    CHECK_NEAR(sim.c.Reference()[0], hold, 1e-6);
}

static void TestFaults()
{
    std::printf("电机掉线、跟踪偏差\n");
    Sim stale(kMid);
    float zero[kJoints] = {};
    stale.Send(1, kMid, zero);
    uint32_t ages[kJoints] = {3000, 3000, 30000, 3000, 3000, 3000};
    stale.now += kTick;
    stale.c.Tick(stale.now, stale.meas, ages, stale.target, stale.cap);
    CHECK(stale.c.GetFault() == FAULT_MOTOR_STALE);
    CHECK(stale.c.Flags() & FLAG_MOTOR_STALE);

    Sim track(kMid);
    track.Send(1, kMid, zero);
    track.meas[3] += 9.0f;
    track.Tick(false);
    CHECK(track.c.GetFault() == FAULT_TRACKING);
    CHECK(track.c.TrackingError() > 8.0f);

    // J6 直驱被甩开：40° 以内不停机，也不计入上报的跟踪偏差（10-24 模式 B 实机）
    Sim swing(kMid);
    swing.Send(1, kMid, zero);
    swing.meas[5] -= 24.0f;
    swing.Tick(false);
    CHECK(swing.c.GetFault() == FAULT_NONE);
    CHECK(swing.c.TrackingError() < 1.0f);
    swing.meas[5] -= 17.0f;      // 共 41°：卡住 / 堵转照样停
    swing.Tick(false);
    CHECK(swing.c.GetFault() == FAULT_TRACKING);

    // J5 仍按 8°
    Sim wrist(kMid);
    wrist.Send(1, kMid, zero);
    wrist.meas[4] += 8.5f;
    wrist.Tick(false);
    CHECK(wrist.c.GetFault() == FAULT_TRACKING);
}

static void TestStop()
{
    std::printf("结束请求：减速到停后回 IDLE\n");
    Config cfg;
    cfg.maxVel = 20;
    cfg.maxAcc = 60;
    Sim sim(kMid, cfg);
    float q[kJoints], v[kJoints] = {};
    std::memcpy(q, kMid, sizeof(q));
    v[4] = -15.0f;
    uint32_t t0 = sim.now;
    for (int i = 0; i < 120; i++)
    {
        if (i % 6 == 0)
        {
            q[4] = kMid[4] - 15.0f * (float) (sim.now - t0) * 1e-6f;
            sim.Send((uint16_t) (i + 1), q, v);
        }
        sim.Tick();
    }
    sim.c.RequestStop();
    CHECK(sim.c.GetState() == STATE_STOPPING);
    int n = 0;
    while (sim.c.GetState() != STATE_IDLE && n < 200)
    {
        sim.Tick();
        n++;
    }
    CHECK(sim.c.GetState() == STATE_IDLE);
    CHECK(n <= 70);   // 最大 20°/s（追赶时会到限速）按 60°/s² 减速约 67 拍
    CHECK(!sim.Send(999, q, v));
    float before = sim.c.Reference()[4];
    sim.now += kTick;
    CHECK(!sim.c.Tick(sim.now, sim.meas, kFresh, sim.target, sim.cap));
    CHECK_NEAR(sim.c.Reference()[4], before, 1e-6);
}

static void TestOutputs()
{
    std::printf("输出：目标超前量与限速\n");
    Config cfg;
    cfg.leadS = 0.02f;
    cfg.catchUp = 5.0f;
    Sim sim(kMid, cfg);
    float q[kJoints], v[kJoints] = {};
    std::memcpy(q, kMid, sizeof(q));
    v[0] = 10.0f;
    uint32_t t0 = sim.now;
    for (int i = 0; i < 200; i++)
    {
        if (i % 6 == 0)
        {
            q[0] = kMid[0] + 10.0f * (float) (sim.now - t0) * 1e-6f;
            sim.Send((uint16_t) (i + 1), q, v);
        }
        sim.Tick();
    }
    float vel = sim.c.Velocity()[0];
    CHECK_NEAR(sim.target[0], sim.c.Reference()[0] + vel * 0.02f, 1e-4);
    CHECK_NEAR(sim.cap[0], std::fabs(vel) * 1.3f + 5.0f, 1e-4);
    CHECK_NEAR(sim.cap[1], 5.0f, 1e-6);
}

static void TestClockRace()
{
    std::printf("时刻竞态：指令时刻晚于本拍 now 时不误报看门狗\n");
    Config cfg;
    cfg.timeoutUs = 100000;
    Sim sim(kMid, cfg);
    sim.now += kTick;
    // 另一线程在本拍取 now 之后才提交：指令时刻比 Tick 的 now 晚 200 µs
    Command cmd{};
    cmd.seq = 1;
    std::memcpy(cmd.q, kMid, sizeof(cmd.q));
    CHECK(sim.c.Submit(cmd, sim.now + 200));
    sim.c.Tick(sim.now, sim.meas, kFresh, sim.target, sim.cap);
    CHECK(sim.c.GetState() == STATE_RUNNING);
    CHECK(sim.c.GetFault() == FAULT_NONE);
    for (int j = 0; j < kJoints; j++)
        CHECK_NEAR(sim.c.Reference()[j], kMid[j], 1e-4);
    // 上一拍时刻比本拍还晚（不该发生，但 dt 不能变成几十秒）
    sim.c.Tick(sim.now - 1000, sim.meas, kFresh, sim.target, sim.cap);
    CHECK(sim.c.GetState() == STATE_RUNNING);
}

static void TestRebeginAfterHalt()
{
    std::printf("故障锁存后：参考停稳前不能重新开始\n");
    Config cfg;
    cfg.maxVel = 20;
    cfg.maxAcc = 60;
    Sim sim(kMid, cfg);
    float q[kJoints], v[kJoints] = {};
    std::memcpy(q, kMid, sizeof(q));
    v[0] = 20.0f;
    uint32_t t0 = sim.now;
    for (int i = 0; i < 120; i++)
    {
        if (i % 6 == 0)
        {
            q[0] = kMid[0] + 20.0f * (float) (sim.now - t0) * 1e-6f;
            sim.Send((uint16_t) (i + 1), q, v);
        }
        sim.Tick();
    }
    while (sim.c.GetState() == STATE_RUNNING)
        sim.Tick();
    CHECK(sim.c.GetState() == STATE_HALTED);
    CHECK(sim.c.Velocity()[0] != 0);
    CHECK(!sim.c.Begin(sim.meas, sim.now, cfg));
    int n = 0;
    while (sim.c.Velocity()[0] != 0 && n++ < 200)
        sim.Tick();
    CHECK(sim.c.Begin(sim.meas, sim.now, cfg));
    CHECK(sim.c.GetState() == STATE_RUNNING);
    CHECK(sim.c.GetFault() == FAULT_NONE);
}

int main()
{
    TestPacking();
    TestHoldAndWatchdog();
    TestStepLimits();
    TestRampFeedForward();
    TestRejectAndOrder();
    TestSoftLimits();
    TestWatchdogDeceleration();
    TestFaults();
    TestStop();
    TestOutputs();
    TestClockRace();
    TestRebeginAfterHalt();
    std::printf("\n共 %d 项检查，失败 %d 项\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
