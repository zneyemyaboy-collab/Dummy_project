# ============================================================
# PCA9685 16路 PWM/舵机驱动模块（CanMV K230 版）
# 默认使用 I2C0：IO32=SCL, IO33=SDA
# ============================================================

import time

from machine import I2C, FPIOA

# 寄存器地址
MODE1 = 0x00
MODE2 = 0x01
PRESCALE = 0xFE
LED0_ON_L = 0x06
LED0_OFF_L = 0x08
ALL_LED_OFF_H = 0xFD

# MODE1 位
MODE1_RESTART = 0x80
MODE1_EXTCLK = 0x40
MODE1_AI = 0x20
MODE1_SLEEP = 0x10

# MODE2
MODE2_OUTDRV = 0x04

OSC_CLOCK = 25000000      # 内部 25MHz 振荡器
PCA9685_ADDR = 0x40       # 默认地址


def create_i2c(i2c_id=0, scl_pin=32, sda_pin=33, freq=100000):
    """配置 K230 FPIOA 并创建硬件 I2C 对象。"""
    if i2c_id != 0:
        raise ValueError("IO32/IO33 must use hardware I2C0")
    fpioa = FPIOA()
    fpioa.set_function(scl_pin, FPIOA.IIC0_SCL, pu=1)
    fpioa.set_function(sda_pin, FPIOA.IIC0_SDA, pu=1)
    return I2C(i2c_id, freq=freq)


class PCA9685:
    def __init__(self, i2c=None, addr=PCA9685_ADDR, freq=50,
                 min_us=1000, max_us=2000):
        """
        i2c      : 已初始化好的 machine.I2C 对象；传 None 时自动创建 I2C0
        addr     : PCA9685 I2C 地址，默认 0x40
        freq     : PWM 频率，舵机默认 50Hz
        min_us   : 舵机安全最小脉宽(us)，默认 1000
        max_us   : 舵机安全最大脉宽(us)，默认 2000
        """
        if i2c is None:
            i2c = create_i2c()

        self.i2c = i2c
        self.addr = addr
        self.freq = freq
        self.min_us = min_us
        self.max_us = max_us
        self._all_off = False

        self._init()

    # ----------------- 寄存器读写 -----------------
    def _write8(self, reg, value):
        self.i2c.writeto_mem(self.addr, reg, bytes([value & 0xFF]))

    def _read8(self, reg):
        return self.i2c.readfrom_mem(self.addr, reg, 1)[0]

    # ----------------- 初始化 -----------------
    def _init(self):
        # 保持所有通道关闭，再设置 totem-pole 输出和频率。
        # 这样初始化期间不会向舵机发出不可预期的窄脉冲。
        self.all_channels_off()
        self._write8(MODE1, 0x00)
        self._write8(MODE2, MODE2_OUTDRV)
        self.set_freq(self.freq)
        self.all_channels_off()

    def reset(self):
        self._write8(MODE1, MODE1_RESTART)

    # ----------------- 设置 PWM 频率 -----------------
    def set_freq(self, freq):
        freq = max(1, min(1600, int(freq)))
        prescale = int(round(OSC_CLOCK / (4096.0 * freq)) - 1)
        prescale = max(3, min(255, prescale))

        old_mode = self._read8(MODE1)
        sleep_mode = (old_mode & ~MODE1_RESTART) | MODE1_SLEEP
        self._write8(MODE1, sleep_mode)              # 进入睡眠以写 PRESCALE
        self._write8(PRESCALE, prescale)
        wake_mode = old_mode & ~MODE1_SLEEP
        self._write8(MODE1, wake_mode)               # 退出睡眠
        time.sleep_ms(1)                              # 振荡器稳定时间需大于 500us
        self._write8(MODE1, wake_mode | MODE1_RESTART)
        self.freq = freq
        return prescale

    # ----------------- 设置某一路 PWM（on/off 为 0~4095） -----------------
    def set_pwm(self, channel, on, off):
        if channel < 0 or channel > 15:
            raise ValueError("channel must be 0..15")
        on = max(0, min(4095, int(on)))
        off = max(0, min(4095, int(off)))

        # ALL_LED_FULL_OFF 的优先级高于单通道寄存器；首次输出前必须清除。
        if self._all_off:
            self._write8(ALL_LED_OFF_H, 0x00)
            self._all_off = False

        base = LED0_ON_L + 4 * channel
        self._write8(base + 0, on & 0xFF)
        self._write8(base + 1, (on >> 8) & 0x0F)
        self._write8(base + 2, off & 0xFF)
        self._write8(base + 3, (off >> 8) & 0x0F)

    # ----------------- 设置舵机脉宽（微秒） -----------------
    def set_servo_us(self, channel, pulse_us):
        pulse_us = max(self.min_us, min(self.max_us, int(pulse_us)))
        period_us = 1000000.0 / self.freq
        off = int(round(pulse_us / period_us * 4096.0))
        self.set_pwm(channel, 0, off)
        return pulse_us

    # ----------------- 设置舵机角度（0~180，自动限幅） -----------------
    def set_servo_angle(self, channel, angle):
        angle = max(0.0, min(180.0, float(angle)))
        ratio = angle / 180.0
        pulse_us = self.min_us + (self.max_us - self.min_us) * ratio
        self.set_servo_us(channel, int(round(pulse_us)))
        return angle

    # ----------------- 关闭某一路输出 -----------------
    def channel_off(self, channel):
        if channel < 0 or channel > 15:
            raise ValueError("channel must be 0..15")
        base = LED0_ON_L + 4 * channel
        self._write8(base + 0, 0x00)
        self._write8(base + 1, 0x00)
        self._write8(base + 2, 0x00)
        self._write8(base + 3, 0x10)  # LEDn_FULL_OFF

    def all_channels_off(self):
        """立即关闭 16 路输出。"""
        self._write8(ALL_LED_OFF_H, 0x10)
        self._all_off = True
