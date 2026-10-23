#ifndef DUMMY_I2C_BUS_RECOVER_H
#define DUMMY_I2C_BUS_RECOVER_H

/*
 * I2C 总线恢复（NXP UM10204 §3.1.16 “Bus clear”）。
 *
 * 刷写或复位会在任意时刻停住 CPU，可能正好打断一次 I2C 读写：从机（MPU6050、SSD1306）停在发某一位
 * 或应答位上，一直拉低 SDA，此后主机的 START 全部失败，HAL 一直报 BUSY / 超时。10-24 刷流式版固件时
 * MPU6050 即如此，主控卡在 Main() 等陀螺仪的循环里，控制循环、OLED、定时器都没启动。
 *
 * 恢复：主机放开 SDA，在 SCL 上打时钟让从机把手上的字节发完；主机不应答（SDA 保持高），从机随即放手；
 * 最后发 STOP，让总线上所有从机回到空闲。
 *
 * 纯逻辑，引脚操作经回调注入，可在电脑上测试（host_tests/test_i2c_bus_recover.cpp）；
 * STM32 引脚适配与开机调用见 i2c_bus_recover_stm32.c。
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    void (*setScl)(void* ctx, int high);   // 开漏：1 = 放开（由上拉拉高），0 = 拉低
    void (*setSda)(void* ctx, int high);
    int (*readScl)(void* ctx);
    int (*readSda)(void* ctx);
    void (*delayHalfBit)(void* ctx);       // 半个时钟周期
    void* ctx;
} I2cBusPins;

typedef struct
{
    uint8_t sdaLowBefore;    // 开始时 SDA 被拉低：总线卡住
    uint8_t sclLowBefore;    // 开始时 SCL 被拉低：从机拉住时钟，打时钟救不了
    uint8_t clocks;          // 实际打的时钟数（两轮合计）
    uint8_t releasedAfter;   // 结束时 SCL、SDA 都为高
} I2cBusRecoverResult;

enum
{
    I2C_RECOVER_MIN_CLOCKS = 9,    // 一个字节 8 位 + 应答位
    I2C_RECOVER_MAX_CLOCKS = 18,
    I2C_RECOVER_ATTEMPTS = 2
};

// 每轮先打满 9 个时钟（SDA 为高也可能是从机正在发 1），之后 SDA 仍低再多打，最多 18 个；然后发 STOP。
// STOP 后总线没放开（从机恰好在应答位）就再来一轮。返回 1 表示总线已放开。
int I2cBusRecover(const I2cBusPins* pins, I2cBusRecoverResult* result);

#ifdef __cplusplus
}
#endif

#endif // DUMMY_I2C_BUS_RECOVER_H
