# ============================================================
# MG996R 行程标定（PCA9685 CH0）
# 从 1500us 中位开始，通过修改 CURRENT_US（每次建议 ±20us）后重新运行，
# 寻找安全的最大张开 / 最大闭合位置。
# ============================================================

import time

import config
from pca9685 import PCA9685, create_i2c

CHANNEL = config.PCA9685_CHANNEL

# >>>>> 修改这个值后重新运行本脚本 <<<<<
CURRENT_US = 1500

# 安全范围（默认 1000~2000us）
MIN_US = config.SERVO_PULSE_MIN_US
MAX_US = config.SERVO_PULSE_MAX_US
STEP_US = 20


def main():
    i2c = None
    pca = None
    try:
        i2c = create_i2c(config.I2C_ID, config.I2C_SCL_PIN,
                         config.I2C_SDA_PIN, config.I2C_FREQ)
    except Exception as e:
        print("[FAIL] I2C 初始化失败: %s" % e)
        return

    try:
        if config.PCA9685_ADDR not in i2c.scan():
            print("[FAIL] 未发现 PCA9685 (0x%02X)" % config.PCA9685_ADDR)
            return

        pca = PCA9685(i2c, addr=config.PCA9685_ADDR,
                      freq=config.SERVO_FREQ,
                      min_us=MIN_US, max_us=MAX_US)
        applied_us = pca.set_servo_us(CHANNEL, CURRENT_US)

        print("当前脉宽: %d us" % applied_us)
        print("安全范围: %d ~ %d us" % (MIN_US, MAX_US))
        print("修改 CURRENT_US（每次建议 ±%d us）后重新运行本脚本" % STEP_US)
        print("提醒：一旦碰到机械限位或舵机持续嗡鸣，请立即停止！")

        while True:
            time.sleep(1)
    except Exception as e:
        print("[FAIL] calibrate error: %s" % e)
    finally:
        if pca is not None:
            pca.channel_off(CHANNEL)
            print("CH%d output off" % CHANNEL)
        if i2c is not None:
            if hasattr(i2c, "deinit"):
                i2c.deinit()


if __name__ == "__main__":
    main()
