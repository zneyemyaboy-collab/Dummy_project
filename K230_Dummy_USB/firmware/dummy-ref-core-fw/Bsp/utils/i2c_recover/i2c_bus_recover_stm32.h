#ifndef DUMMY_I2C_BUS_RECOVER_STM32_H
#define DUMMY_I2C_BUS_RECOVER_STM32_H

#include "i2c_bus_recover.h"

#ifdef __cplusplus
extern "C" {
#endif

enum
{
    I2C_BOOT_BUS_IMU = 0,    // MPU6050，I2C1：PB6=SCL、PB7=SDA
    I2C_BOOT_BUS_OLED = 1,   // SSD1306，软件 I2C（硬件 I2C2 同脚）：PB10=SCL、PB11=SDA
    I2C_BOOT_BUS_COUNT = 2
};

// 开机最后一次恢复的结果，ST-Link 可读（地址见 map 文件 i2cBootRecover）
extern I2cBusRecoverResult i2cBootRecover[I2C_BOOT_BUS_COUNT];

// 在 SystemClock_Config() 之后、任何 I2C 外设与 GPIO 初始化之前调用（main.c USER CODE SysInit）。
// 只临时动这四个引脚，结束时都放开（开漏输出高），随后的 MX_I2Cx_Init / Soft_I2C_Init 会重新配置。
void I2cBusRecoverBoot(void);

#ifdef __cplusplus
}
#endif

#endif // DUMMY_I2C_BUS_RECOVER_STM32_H
