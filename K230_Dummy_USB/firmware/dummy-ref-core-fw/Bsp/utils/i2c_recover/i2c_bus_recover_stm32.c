#include "i2c_bus_recover_stm32.h"

#include "main.h"

typedef struct
{
    GPIO_TypeDef* port;
    uint16_t scl;
    uint16_t sda;
} BootI2cPins;

I2cBusRecoverResult i2cBootRecover[I2C_BOOT_BUS_COUNT];

static uint32_t halfBitCycles = 840;   // 5 µs @ 168 MHz，开机时按 SystemCoreClock 重算


static void SetScl(void* ctx, int high)
{
    BootI2cPins* pins = (BootI2cPins*) ctx;
    HAL_GPIO_WritePin(pins->port, pins->scl, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}


static void SetSda(void* ctx, int high)
{
    BootI2cPins* pins = (BootI2cPins*) ctx;
    HAL_GPIO_WritePin(pins->port, pins->sda, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}


static int ReadScl(void* ctx)
{
    BootI2cPins* pins = (BootI2cPins*) ctx;
    return HAL_GPIO_ReadPin(pins->port, pins->scl) == GPIO_PIN_SET;
}


static int ReadSda(void* ctx)
{
    BootI2cPins* pins = (BootI2cPins*) ctx;
    return HAL_GPIO_ReadPin(pins->port, pins->sda) == GPIO_PIN_SET;
}


static void DelayHalfBit(void* ctx)
{
    (void) ctx;
    // 开机阶段不依赖 SysTick / RTOS，用 DWT 周期计数器
    uint32_t start = DWT->CYCCNT;
    while (DWT->CYCCNT - start < halfBitCycles)
    {
    }
}


static void Recover(BootI2cPins* pins, I2cBusRecoverResult* result)
{
    // 先把输出锁存为高再切开漏输出，切换模式的瞬间不会出现下降沿（避免误发 START）
    HAL_GPIO_WritePin(pins->port, pins->scl | pins->sda, GPIO_PIN_SET);
    GPIO_InitTypeDef init = {0};
    init.Pin = pins->scl | pins->sda;
    init.Mode = GPIO_MODE_OUTPUT_OD;
    init.Pull = GPIO_PULLUP;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(pins->port, &init);

    I2cBusPins ops = {SetScl, SetSda, ReadScl, ReadSda, DelayHalfBit, pins};
    I2cBusRecover(&ops, result);
}


void I2cBusRecoverBoot(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    halfBitCycles = SystemCoreClock / 200000u;
    if (halfBitCycles == 0)
        halfBitCycles = 1;

    BootI2cPins imu = {IMU_I2C1_SCL_GPIO_Port, IMU_I2C1_SCL_Pin, IMU_I2C1_SDA_Pin};
    BootI2cPins oled = {OLED_I2C2_SCL_GPIO_Port, OLED_I2C2_SCL_Pin, OLED_I2C2_SDA_Pin};
    Recover(&imu, &i2cBootRecover[I2C_BOOT_BUS_IMU]);
    Recover(&oled, &i2cBootRecover[I2C_BOOT_BUS_OLED]);
}
