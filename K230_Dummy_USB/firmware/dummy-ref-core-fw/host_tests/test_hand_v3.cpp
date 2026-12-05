// 夹爪 V3 纯逻辑（Robot/instances/hand_v3_link.h）的电脑端单元测试（不进固件，CMake 的 GLOB 不包含 host_tests/）。
// 编译运行：g++ -std=c++17 -O1 -I../Robot -I../Robot/instances test_hand_v3.cpp -o t && ./t
// 再用固件同样的 -Ofast 编一次（检查 NaN 判断不会被优化掉）：
//          g++ -std=c++17 -Ofast -I../Robot -I../Robot/instances test_hand_v3.cpp -o t && ./t

#include "hand_v3_link.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

using namespace handv3;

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

static float F(const uint8_t* p)
{
    float v;
    std::memcpy(&v, p, 4);
    return v;
}

static uint32_t U(const uint8_t* p)
{
    uint32_t v;
    std::memcpy(&v, p, 4);
    return v;
}

// 用位模式造 NaN / Inf：-Ofast 下 std::numeric_limits<float>::quiet_NaN() 也行，但这样更直接
static float FromBits(uint32_t b)
{
    float v;
    std::memcpy(&v, &b, 4);
    return v;
}

static void TestRoute()
{
    std::printf("回包分发\n");
    for (int id = 0; id <= 15; id++)
    {
        Route r = RouteReply((uint8_t) id, 7);
        if (id == 7) CHECK(r == ROUTE_HAND);
        else if (id <= 6) CHECK(r == ROUTE_JOINT);
        else CHECK(r == ROUTE_DROP);
    }
    // 夹爪改到别的节点号时，原来的 7 号回包不能再进关节数组
    CHECK(RouteReply(7, 8) == ROUTE_DROP);
    CHECK(RouteReply(8, 8) == ROUTE_HAND);
    CHECK(StdId(7, 0x23) == 0x3A3);
    CHECK(StdId(7, 0x07) == 0x387);
    CHECK(StdId(7, 0xFF) == 0x3FF);
}

static void TestIsFinite()
{
    std::printf("有限数判断（-Ofast 下也要对）\n");
    CHECK(IsFinite(0.0f));
    CHECK(IsFinite(-66.0f));
    CHECK(IsFinite(3.4e38f));
    CHECK(!IsFinite(FromBits(0x7FC00000u)));    // NaN
    CHECK(!IsFinite(FromBits(0xFFC00000u)));    // -NaN
    CHECK(!IsFinite(FromBits(0x7F800000u)));    // +Inf
    CHECK(!IsFinite(FromBits(0xFF800000u)));    // -Inf
}

static void TestMove()
{
    std::printf("开口给定\n");
    Link l;
    Frame f{};

    CHECK(l.MoveTo(66, &f));
    CHECK(f.cmd == 0x07);
    CHECK_NEAR(F(f.data), 33.0 / SG_MM_PER_TURN, 1e-6);
    CHECK_NEAR(F(f.data), 0.328254, 1e-5);          // 全开 = +0.328 圈（README 里的数）
    CHECK_NEAR(F(f.data + 4), 80.0 / SG_MM_PER_TURN, 1e-6);
    CHECK_NEAR(l.target, 66, 1e-6);

    CHECK(l.MoveTo(0, &f));
    CHECK_NEAR(F(f.data), -0.328254, 1e-5);
    CHECK(l.MoveTo(33, &f));
    CHECK_NEAR(F(f.data), 0.0, 1e-7);

    CHECK(l.MoveTo(500, &f));                       // 超程夹到 66
    CHECK_NEAR(l.target, 66, 1e-6);
    CHECK_NEAR(F(f.data), 0.328254, 1e-5);

    std::memset(&f, 0xAA, sizeof(f));
    l.target = 12;
    CHECK(!l.MoveTo(-1, &f));                       // 负数拒掉，不发、不改目标
    CHECK(!l.MoveTo(FromBits(0x7FC00000u), &f));
    CHECK(!l.MoveTo(FromBits(0x7F800000u), &f));
    CHECK_NEAR(l.target, 12, 1e-6);
    CHECK(f.cmd == 0xAA);

    l.direction = -1;                               // 装机后转向反了
    CHECK(l.MoveTo(66, &f));
    CHECK_NEAR(F(f.data), -0.328254, 1e-5);
}

static void TestSpeed()
{
    std::printf("速度\n");
    Link l;
    Frame f{};
    CHECK(l.SetSpeed(1));
    CHECK_NEAR(l.speed, kSpeedMin, 1e-6);
    CHECK(l.SetSpeed(1000));
    CHECK_NEAR(l.speed, kSpeedMax, 1e-6);
    CHECK(!l.SetSpeed(FromBits(0x7FC00000u)));
    CHECK_NEAR(l.speed, kSpeedMax, 1e-6);
    CHECK(l.SetSpeed(40));
    CHECK(l.MoveTo(10, &f));
    CHECK_NEAR(F(f.data + 4), 40.0 / SG_MM_PER_TURN, 1e-6);
    CHECK(F(f.data + 4) > 0);                       // 限速不能是 0，否则驱动板不动
}

static void TestLegacyAngle()
{
    std::printf("旧接口 set_angle 0～30\n");
    CHECK_NEAR(Link::AngleToOpening(30), 66, 1e-6);
    CHECK_NEAR(Link::AngleToOpening(0), 0, 1e-6);
    CHECK_NEAR(Link::AngleToOpening(15), 33, 1e-5);
    CHECK_NEAR(Link::AngleToOpening(45), 66, 1e-6);
    CHECK_NEAR(Link::AngleToOpening(-3), 0, 1e-6);
    Link l;
    Frame f{};
    CHECK(!l.MoveTo(Link::AngleToOpening(FromBits(0x7FC00000u)), &f));
}

static void TestConfig()
{
    std::printf("配置帧\n");
    Link l;
    Frame f[kConfigFrames];
    std::memset(f, 0xAA, sizeof(f));
    CHECK(l.ConfigFrames(f) == 3);

    CHECK(f[0].cmd == 0x12);
    CHECK_NEAR(F(f[0].data), kMaxCurrentDefault, 1e-7);
    CHECK(f[0].data[4] == 0);                       // 不写 EEPROM
    CHECK(f[1].cmd == 0x14);
    CHECK_NEAR(F(f[1].data), kAcceleration, 1e-7);
    CHECK(f[1].data[4] == 0);
    CHECK(f[2].cmd == 0x1B);
    CHECK(U(f[2].data) == 0);                       // 关堵转保护
    CHECK(f[2].data[4] == 0);
    for (int i = 0; i < 3; i++)
        for (int b = 5; b < 8; b++)
            CHECK(f[i].data[b] == 0);

    Frame c{};
    CHECK(l.CurrentLimit(5, &c));
    CHECK_NEAR(F(c.data), SG_CURRENT_LIMIT_MAX, 1e-7);
    CHECK_NEAR(l.maxCurrent, SG_CURRENT_LIMIT_MAX, 1e-7);
    CHECK(l.CurrentLimit(-1, &c));
    CHECK_NEAR(F(c.data), 0, 1e-7);
    CHECK(!l.CurrentLimit(FromBits(0x7FC00000u), &c));
    CHECK_NEAR(l.maxCurrent, 0, 1e-7);
    CHECK(l.CurrentLimit(1.2f, &c));
    l.ConfigFrames(f);                              // 之后的配置帧用新的上限
    CHECK_NEAR(F(f[0].data), 1.2, 1e-6);

    Frame e{};
    Link::Enable(true, &e);
    CHECK(e.cmd == 0x01 && U(e.data) == 1 && e.data[4] == 0);
    Link::Enable(false, &e);
    CHECK(e.cmd == 0x01 && U(e.data) == 0);

    Frame h;
    std::memset(&h, 0xAA, sizeof(h));
    Link::ApplyHome(&h);
    CHECK(h.cmd == 0x15);
    for (int b = 0; b < 8; b++)
        CHECK(h.data[b] == 0);
}

static void TestPollAndReply()
{
    std::printf("轮询与回包\n");
    Link l;
    Frame f{};
    int pos = 0, cur = 0, none = 0;
    for (int i = 0; i < 200; i++)                   // 1 秒
    {
        if (l.Tick(&f))
        {
            if (f.cmd == 0x23) pos++;
            else if (f.cmd == 0x21) cur++;
            for (int b = 0; b < 8; b++)
                CHECK(f.data[b] == 0);
        } else
            none++;
    }
    CHECK(pos == 50 && cur == 50 && none == 100);
    CHECK(l.replyAgeMs == kAgeMaxMs);               // 没收到过回包，一直是封顶值

    uint8_t d[8] = {};
    float turns = 0.1f;
    std::memcpy(d, &turns, 4);
    d[4] = 1;
    l.OnReply(0x23, d);
    CHECK_NEAR(l.opening, 33 + 0.1 * SG_MM_PER_TURN, 1e-4);
    CHECK(l.finished == 1);
    CHECK(l.replyAgeMs == 0);
    for (int i = 0; i < 10; i++)
        l.Tick(&f);
    CHECK(l.replyAgeMs == 50);

    float amp = -0.75f;                             // 夹住时电流给定可以是负的
    std::memcpy(d, &amp, 4);
    d[4] = 0;
    l.OnReply(0x21, d);
    CHECK_NEAR(l.current, -0.75, 1e-7);
    CHECK(l.finished == 0);
    CHECK(l.replyAgeMs == 0);

    // 别的命令码、坏数不更新
    float old = l.opening;
    l.replyAgeMs = 123;
    std::memcpy(d, &turns, 4);
    l.OnReply(0x22, d);
    l.OnReply(0x25, d);
    uint32_t nan = 0x7FC00000u;
    std::memcpy(d, &nan, 4);
    l.OnReply(0x23, d);
    l.OnReply(0x21, d);
    CHECK_NEAR(l.opening, old, 1e-7);
    CHECK_NEAR(l.current, -0.75, 1e-7);
    CHECK(l.replyAgeMs == 123);

    // 年龄封顶不溢出
    l.replyAgeMs = kAgeMaxMs - 2;
    l.Tick(&f);
    CHECK(l.replyAgeMs == kAgeMaxMs);
    l.Tick(&f);
    CHECK(l.replyAgeMs == kAgeMaxMs);

    l.direction = -1;
    turns = -0.2f;
    std::memcpy(d, &turns, 4);
    l.OnReply(0x23, d);
    CHECK_NEAR(l.opening, 33 + 0.2 * SG_MM_PER_TURN, 1e-4);
}

static void TestRoundTrip()
{
    std::printf("开口 → 圈数 → 开口\n");
    for (int dir = -1; dir <= 1; dir += 2)
    {
        Link l;
        l.direction = (float) dir;
        Frame f{};
        for (int mm = 0; mm <= 66; mm++)
        {
            CHECK(l.MoveTo((float) mm, &f));
            uint8_t d[8] = {};
            std::memcpy(d, f.data, 4);
            l.OnReply(0x23, d);
            CHECK_NEAR(l.opening, mm, 1e-4);
        }
    }
}

int main()
{
    TestRoute();
    TestIsFinite();
    TestMove();
    TestSpeed();
    TestLegacyAngle();
    TestConfig();
    TestPollAndReply();
    TestRoundTrip();
    std::printf("%d 项检查，失败 %d 项\n", checks, failures);
    return failures ? 1 : 0;
}
