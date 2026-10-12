# ============================================================
# PWM 控制信号测试
# 在 PIN42 上依次输出不同脉宽的 50Hz PWM，每个保持 2 秒。
# 用途：
#   1) 用示波器 / 逻辑分析仪 / 万用表测量输出波形；
#   2) 观察夹爪在哪个脉宽下张开 / 闭合，从而确定正确角度。
# ============================================================

from machine import FPIOA, PWM
import time

PIN = 42
CHANNEL = 0
FREQ = 50
HOLD_MS = 2000

# (脉宽 us, 按 500~2500us 对应 0~180° 的参考角度)
STEPS = [
    (500,   0),
    (1000,  45),
    (1500,  90),
    (2000, 135),
    (2500, 180),
]

fpioa = FPIOA()
fpioa.set_function(PIN, fpioa.PWM0 + CHANNEL)
pwm = PWM(CHANNEL, freq=FREQ)

try:
    while True:
        for pulse_us, deg in STEPS:
            pwm.duty_ns(pulse_us * 1000)
            print("pulse=%dus (ref deg=%d)" % (pulse_us, deg))
            time.sleep_ms(HOLD_MS)
finally:
    pwm.deinit()
    print("test stop")
