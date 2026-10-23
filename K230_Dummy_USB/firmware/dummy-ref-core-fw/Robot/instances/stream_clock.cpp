#include "stream_clock.h"

#include "main.h"

namespace
{
uint32_t lastCycles = 0;
uint32_t cycleRemainder = 0;
uint32_t micros32 = 0;
uint32_t cyclesPerUs = 168;
}


void StreamClockInit()
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    cyclesPerUs = SystemCoreClock / 1000000u;
    if (cyclesPerUs == 0)
        cyclesPerUs = 1;
    lastCycles = DWT->CYCCNT;
}


uint32_t StreamClockUs()
{
    // 控制线程每 5 ms 无条件调用一次（main.cpp），远小于 CYCCNT 回绕周期（168 MHz 下约 25 s）
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = DWT->CYCCNT;
    cycleRemainder += now - lastCycles;
    lastCycles = now;
    micros32 += cycleRemainder / cyclesPerUs;
    cycleRemainder %= cyclesPerUs;
    uint32_t result = micros32;
    __set_PRIMASK(primask);
    return result;
}
