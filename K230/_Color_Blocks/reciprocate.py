# ============================================================
# 夹爪慢速往复运动：在 0° ~ 180° 之间缓慢来回扫描
# ============================================================

import time

import config
from servo import Servo


servo = Servo(pin=config.GRIPPER_PIN,
              channel=config.GRIPPER_CHANNEL,
              freq=config.SERVO_FREQ,
              pulse_min_us=config.SERVO_PULSE_MIN_US,
              pulse_max_us=config.SERVO_PULSE_MAX_US)

ANGLE_MIN = 0
ANGLE_MAX = 180
STEP = 2          # 每步 2 度（更慢、更细）
DELAY_MS = 30     # 每步延时

print("slow reciprocate %d..%d step=%d delay=%dms pin=%d ch=%d" %
      (ANGLE_MIN, ANGLE_MAX, STEP, DELAY_MS,
       config.GRIPPER_PIN, config.GRIPPER_CHANNEL))

try:
    while True:
        # 正转：0 -> 180
        for a in range(ANGLE_MIN, ANGLE_MAX + 1, STEP):
            servo.set_angle(a)
            time.sleep_ms(DELAY_MS)
        print("forward done (%d deg)" % ANGLE_MAX)

        # 反转：180 -> 0
        for a in range(ANGLE_MAX, ANGLE_MIN - 1, -STEP):
            servo.set_angle(a)
            time.sleep_ms(DELAY_MS)
        print("backward done (%d deg)" % ANGLE_MIN)
finally:
    servo.deinit()
    print("servo off")
