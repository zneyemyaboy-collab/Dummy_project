#ifndef DUMMY_STREAM_CLOCK_H
#define DUMMY_STREAM_CLOCK_H

#include <cstdint>

// 单调递增的微秒时钟（DWT 周期计数器累加，32 位约 71 分钟回绕，差值运算不受影响）。
// 原 micros() 把 HAL 节拍（TIM 时基）和 SysTick 余数拼在一起，两者不同步，可能倒退近 1 ms，
// 流式伺服的看门狗、回包年龄和时间戳都用这里。中断与线程里都可以调用。
void StreamClockInit();
uint32_t StreamClockUs();

#endif // DUMMY_STREAM_CLOCK_H
