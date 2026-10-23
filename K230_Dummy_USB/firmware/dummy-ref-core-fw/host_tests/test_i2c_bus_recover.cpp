// I2C 总线恢复的电脑端单元测试：模拟开漏总线与被打断在各个位置的从机。
// 编译运行：g++ -std=c++17 -O1 -I../Bsp/utils test_i2c_bus_recover.cpp -x c ../Bsp/utils/i2c_recover/i2c_bus_recover.c -o t && ./t

#include "i2c_recover/i2c_bus_recover.h"

#include <cstdio>
#include <vector>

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

struct Slave
{
    int sdaOut = 1;   // 开漏输出：1 = 放开
    int sclOut = 1;
    virtual ~Slave() = default;
    virtual void OnRise(int sda) { (void) sda; }
    virtual void OnFall() {}
    virtual void OnStart() {}
    virtual void OnStop() {}
    virtual bool Idle() const { return sdaOut == 1; }
};

// 主机在读：从机正在发字节。每个下降沿换下一位；8 位后放开 SDA 等主机应答，上升沿采样，
// 不应答（SDA 高）就停止发送、放开总线；应答则继续发下一个字节。
struct Transmitter : Slave
{
    uint8_t value;
    int bit;          // 0～7 为数据位，8 为应答位
    bool acked = false;
    bool active = true;

    Transmitter(uint8_t byteValue, int startBit) : value(byteValue), bit(startBit)
    {
        Drive();
    }

    void Drive()
    {
        sdaOut = (active && bit < 8) ? ((value >> (7 - bit)) & 1) : 1;
    }

    void OnRise(int sda) override
    {
        if (active && bit == 8)
            acked = (sda == 0);
    }

    void OnFall() override
    {
        if (!active)
            return;
        if (bit < 7)
            bit++;
        else if (bit == 7)
            bit = 8;
        else if (acked)
            bit = 0;
        else
            active = false;
        Drive();
    }

    void OnStart() override { active = false; Drive(); }
    void OnStop() override { active = false; Drive(); }
    bool Idle() const override { return !active && sdaOut == 1; }
};

// 主机在写：从机正在收字节。上升沿收一位，收满 8 位后在下降沿拉低 SDA 应答，下一个下降沿放开。
struct Receiver : Slave
{
    int received;
    bool acking = false;
    bool active = true;

    explicit Receiver(int bitsAlreadyReceived) : received(bitsAlreadyReceived) {}

    void OnRise(int sda) override
    {
        (void) sda;
        if (active && !acking)
            received++;
    }

    void OnFall() override
    {
        if (!active)
            return;
        if (acking)
        {
            acking = false;
            received = 0;
            sdaOut = 1;
        } else if (received == 8)
        {
            acking = true;
            sdaOut = 0;
        }
    }

    void OnStart() override { active = false; acking = false; sdaOut = 1; }
    void OnStop() override { active = false; acking = false; sdaOut = 1; }
    bool Idle() const override { return !active && sdaOut == 1; }
};

// 硬件故障：一直拉低 SDA / SCL
struct StuckSda : Slave
{
    StuckSda() { sdaOut = 0; }
    bool Idle() const override { return false; }
};

struct StuckScl : Slave
{
    StuckScl() { sclOut = 0; }
    bool Idle() const override { return false; }
};

struct Bus
{
    int masterScl = 1;
    int masterSda = 1;
    std::vector<Slave*> slaves;
    int scl = 1;
    int sda = 1;
    int starts = 0;
    int stops = 0;
    int halfBits = 0;
    int masterSdaLowWhileSclHigh = 0;   // 主机在 SCL 为高时拉低 SDA 的次数（应为 0：STOP 是先拉低 SDA 再升 SCL）

    int Level(bool clock) const
    {
        int level = clock ? masterScl : masterSda;
        for (const Slave* s : slaves)
            level &= clock ? s->sclOut : s->sdaOut;
        return level;
    }

    void Settle()
    {
        // 从机在下降沿改输出，可能再改变 SDA；SCL 低时 SDA 变化不构成 START/STOP
        for (int guard = 0; guard < 4; guard++)
        {
            int newScl = Level(true);
            int newSda = Level(false);
            if (newScl == scl && newSda == sda)
                return;
            if (newScl != scl)
            {
                scl = newScl;
                sda = newSda;
                for (Slave* s : slaves)
                {
                    if (scl)
                        s->OnRise(sda);
                    else
                        s->OnFall();
                }
                continue;
            }
            if (scl)
            {
                if (sda && !newSda)
                {
                    starts++;
                    sda = newSda;
                    for (Slave* s : slaves)
                        s->OnStart();
                    continue;
                }
                if (!sda && newSda)
                {
                    stops++;
                    sda = newSda;
                    for (Slave* s : slaves)
                        s->OnStop();
                    continue;
                }
            }
            sda = newSda;
        }
    }

    void Start(int initialScl)
    {
        masterScl = initialScl;
        scl = Level(true);
        sda = Level(false);
    }
};

static void SetScl(void* ctx, int high)
{
    Bus* bus = static_cast<Bus*>(ctx);
    bus->masterScl = high ? 1 : 0;
    bus->Settle();
}

static void SetSda(void* ctx, int high)
{
    Bus* bus = static_cast<Bus*>(ctx);
    if (!high && bus->scl)
        bus->masterSdaLowWhileSclHigh++;
    bus->masterSda = high ? 1 : 0;
    bus->Settle();
}

static int ReadScl(void* ctx) { return static_cast<Bus*>(ctx)->scl; }
static int ReadSda(void* ctx) { return static_cast<Bus*>(ctx)->sda; }
static void Delay(void* ctx) { static_cast<Bus*>(ctx)->halfBits++; }

static I2cBusRecoverResult Run(Bus& bus, int* ok)
{
    I2cBusPins pins = {SetScl, SetSda, ReadScl, ReadSda, Delay, &bus};
    I2cBusRecoverResult result{};
    *ok = I2cBusRecover(&pins, &result);
    return result;
}

static void TestIdleBus()
{
    std::printf("空闲总线：照常打 9 个时钟、发 STOP，不产生 START\n");
    for (int initialScl = 0; initialScl <= 1; initialScl++)
    {
        Bus bus;
        bus.Start(initialScl);
        int ok = 0;
        I2cBusRecoverResult r = Run(bus, &ok);
        CHECK(ok == 1);
        CHECK(r.releasedAfter == 1);
        CHECK(r.sdaLowBefore == 0);
        CHECK(r.clocks == I2C_RECOVER_MIN_CLOCKS);
        CHECK(bus.starts == 0);
        CHECK(bus.stops == 1);
        CHECK(bus.masterSdaLowWhileSclHigh == 0);
        CHECK(bus.scl == 1 && bus.sda == 1);
    }
}

static void TestTransmitterEveryPhase()
{
    std::printf("从机在发：任意字节、任意位、SCL 初始高低，都能放开\n");
    const uint8_t values[] = {0x00, 0xFF, 0xA5, 0x5A, 0x01, 0x80};
    int cases = 0;
    for (uint8_t value : values)
        for (int bit = 0; bit <= 8; bit++)
            for (int initialScl = 0; initialScl <= 1; initialScl++)
            {
                Transmitter slave(value, bit);
                Bus bus;
                bus.slaves.push_back(&slave);
                bus.Start(initialScl);
                int ok = 0;
                I2cBusRecoverResult r = Run(bus, &ok);
                CHECK(ok == 1);
                CHECK(slave.Idle());
                CHECK(bus.starts == 0);
                CHECK(bus.stops >= 1);
                CHECK(bus.masterSdaLowWhileSclHigh == 0);
                CHECK(bus.scl == 1 && bus.sda == 1);
                CHECK(r.clocks <= I2C_RECOVER_MAX_CLOCKS * I2C_RECOVER_ATTEMPTS);
                cases++;
            }
    CHECK(cases == 6 * 9 * 2);
}

static void TestReceiverEveryPhase()
{
    std::printf("从机在收：已收 0～8 位、正在应答，都能放开（应答恰好落在 STOP 时要再来一轮）\n");
    int needSecondRound = 0;
    for (int received = 0; received <= 8; received++)
        for (int acking = 0; acking <= 1; acking++)
            for (int initialScl = 0; initialScl <= 1; initialScl++)
            {
                Receiver slave(received);
                if (acking)
                {
                    slave.received = 8;
                    slave.acking = true;
                    slave.sdaOut = 0;
                }
                Bus bus;
                bus.slaves.push_back(&slave);
                bus.Start(initialScl);
                int ok = 0;
                I2cBusRecoverResult r = Run(bus, &ok);
                CHECK(ok == 1);
                CHECK(slave.Idle());
                CHECK(bus.starts == 0);
                CHECK(bus.masterSdaLowWhileSclHigh == 0);
                CHECK(bus.scl == 1 && bus.sda == 1);
                if (r.clocks > I2C_RECOVER_MAX_CLOCKS)
                    needSecondRound++;
            }
    std::printf("  （其中 %d 种情形用到了第二轮）\n", needSecondRound);
}

static void TestTwoSlavesOnBus()
{
    std::printf("总线上一个在发、一个空闲（MPU6050 与其他从机共线的情形）\n");
    Transmitter busy(0x00, 3);
    Receiver idle(0);
    idle.active = false;
    Bus bus;
    bus.slaves.push_back(&busy);
    bus.slaves.push_back(&idle);
    bus.Start(1);
    int ok = 0;
    I2cBusRecoverResult r = Run(bus, &ok);
    CHECK(r.sdaLowBefore == 1);
    CHECK(ok == 1);
    CHECK(busy.Idle() && idle.Idle());
    CHECK(bus.starts == 0);
}

static void TestHardwareFaults()
{
    std::printf("硬件故障：SDA 或 SCL 一直被拉低，有限步内返回失败、不死等\n");
    {
        StuckSda slave;
        Bus bus;
        bus.slaves.push_back(&slave);
        bus.Start(1);
        int ok = 1;
        I2cBusRecoverResult r = Run(bus, &ok);
        CHECK(ok == 0);
        CHECK(r.releasedAfter == 0);
        CHECK(r.sdaLowBefore == 1);
        CHECK(r.clocks == I2C_RECOVER_MAX_CLOCKS * I2C_RECOVER_ATTEMPTS);
        CHECK(bus.halfBits < 200);   // 5 µs 半周期时约 1 ms 内结束
    }
    {
        StuckScl slave;
        Bus bus;
        bus.slaves.push_back(&slave);
        bus.Start(1);
        int ok = 1;
        I2cBusRecoverResult r = Run(bus, &ok);
        CHECK(ok == 0);
        CHECK(r.sclLowBefore == 1);
        CHECK(bus.halfBits < 200);
    }
}

int main()
{
    TestIdleBus();
    TestTransmitterEveryPhase();
    TestReceiverEveryPhase();
    TestTwoSlavesOnBus();
    TestHardwareFaults();
    std::printf("\n共 %d 项检查，失败 %d 项\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
