#include "i2c_bus_recover.h"


static void HalfBit(const I2cBusPins* pins)
{
    pins->delayHalfBit(pins->ctx);
}


int I2cBusRecover(const I2cBusPins* pins, I2cBusRecoverResult* result)
{
    I2cBusRecoverResult r = {0, 0, 0, 0};
    void* ctx = pins->ctx;

    // 先放开两根线（SCL 若原来为低，这里就是一次上升沿，从机按正常时钟处理）
    pins->setSda(ctx, 1);
    pins->setScl(ctx, 1);
    HalfBit(pins);
    r.sdaLowBefore = !pins->readSda(ctx);
    r.sclLowBefore = !pins->readScl(ctx);

    for (int attempt = 0; attempt < I2C_RECOVER_ATTEMPTS; attempt++)
    {
        int clocks = 0;
        while (clocks < I2C_RECOVER_MAX_CLOCKS &&
               (clocks < I2C_RECOVER_MIN_CLOCKS || !pins->readSda(ctx)))
        {
            pins->setScl(ctx, 0);
            HalfBit(pins);
            pins->setScl(ctx, 1);
            HalfBit(pins);
            clocks++;
        }
        r.clocks += clocks;

        // STOP：SCL 低时拉低 SDA，SCL 升高后放开 SDA（SCL 为高时 SDA 上升）
        pins->setScl(ctx, 0);
        HalfBit(pins);
        pins->setSda(ctx, 0);
        HalfBit(pins);
        pins->setScl(ctx, 1);
        HalfBit(pins);
        pins->setSda(ctx, 1);
        HalfBit(pins);

        r.releasedAfter = pins->readScl(ctx) && pins->readSda(ctx);
        if (r.releasedAfter)
            break;
    }

    if (result)
        *result = r;
    return r.releasedAfter;
}
