# ============================================================
# 夹爪/舵机自检（省电模式）
# 只驱动舵机，不初始化摄像头和 LCD，专心给舵机供能。
# 首次上电仅在中位附近小范围动作一次，完成后关闭 CH0 输出。
# ============================================================

import time

import config
from pca9685 import PCA9685, create_i2c


def main():
    pca = None
    i2c = None
    try:
        i2c = create_i2c(config.I2C_ID, config.I2C_SCL_PIN,
                         config.I2C_SDA_PIN, config.I2C_FREQ)
        devices = i2c.scan()
        print("I2C devices:", [hex(addr) for addr in devices])
        if config.PCA9685_ADDR not in devices:
            print("[FAIL] PCA9685 (0x%02X) not found" % config.PCA9685_ADDR)
            return

        pca = PCA9685(i2c, addr=config.PCA9685_ADDR,
                      freq=config.SERVO_FREQ,
                      min_us=config.SERVO_PULSE_MIN_US,
                      max_us=config.SERVO_PULSE_MAX_US)
        print("[OK] PCA9685 ready; servo on CH%d" % config.PCA9685_CHANNEL)

        for angle in config.SERVO_TEST_ANGLES:
            pulse_us = int(round(
                config.SERVO_PULSE_MIN_US +
                (config.SERVO_PULSE_MAX_US - config.SERVO_PULSE_MIN_US) *
                angle / 180.0))
            pca.set_servo_angle(config.PCA9685_CHANNEL, angle)
            print("angle=%d, pulse=%dus" % (angle, pulse_us))
            time.sleep_ms(config.SERVO_TEST_HOLD_MS)

        print("[DONE] safe motion test passed")
    except Exception as e:
        print("[FAIL] servo test error: %s" % e)
    finally:
        if pca is not None:
            pca.channel_off(config.PCA9685_CHANNEL)
            print("CH%d output off" % config.PCA9685_CHANNEL)
        if i2c is not None:
            if hasattr(i2c, "deinit"):
                i2c.deinit()


if __name__ == "__main__":
    main()
