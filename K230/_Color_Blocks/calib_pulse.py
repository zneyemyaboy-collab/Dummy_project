# ============================================================
# 夹爪脉冲精细标定
# 从 500us 逐步扫到 1600us，找出：
#   1) 刚闭合且不再加力 的脉宽（正确 CLOSE）
#   2) 完全张开且不憋劲 的脉宽（正确 OPEN）
# 观察串口打印的 pulse=XXXus，记下这两个值。
# ============================================================

from machine import FPIOA, PWM
import time

import config

PIN = config.GRIPPER_PIN
CHANNEL = config.GRIPPER_CHANNEL
FREQ = 50
HOLD_MS = 2500
START_US = 500
END_US = 1600
STEP_US = 50

fpioa = FPIOA()
fpioa.set_function(PIN, fpioa.PWM0 + CHANNEL)
pwm = PWM(CHANNEL, freq=FREQ)

print("pulse sweep: %d..%d step=%d" % (START_US, END_US, STEP_US))

try:
    while True:
        for us in range(START_US, END_US + 1, STEP_US):
            pwm.duty_ns(us * 1000)
            deg = (us - 500) / 2000.0 * 180.0
            print("pulse=%dus (deg=%.0f)" % (us, deg))
            time.sleep_ms(HOLD_MS)
finally:
    pwm.deinit()
    print("sweep stop")
