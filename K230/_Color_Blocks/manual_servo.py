# ============================================================
# 手动控制夹爪角度
# 串口输入：
#   90        -> 转到 90 度
#   700u      -> 直接设置脉宽 700us（更精细）
#   +5 / -5   -> 在当前角度上加减
#   q         -> 退出
# ============================================================

import time

import config
from servo import Servo


servo = Servo(pin=config.GRIPPER_PIN,
              channel=config.GRIPPER_CHANNEL,
              freq=config.SERVO_FREQ,
              pulse_min_us=config.SERVO_PULSE_MIN_US,
              pulse_max_us=config.SERVO_PULSE_MAX_US)

cur_angle = (config.GRIPPER_OPEN_ANGLE + config.GRIPPER_CLOSE_ANGLE) / 2.0

print("Manual servo control (pin=%d ch=%d)" %
      (config.GRIPPER_PIN, config.GRIPPER_CHANNEL))
print("  angle:  90  -> set 90 deg")
print("  pulse:  700u -> set 700 us")
print("  delta:  +5 / -5")
print("  quit:   q")

try:
    while True:
        try:
            line = input("> ")
        except (EOFError, KeyboardInterrupt):
            break

        line = line.strip()
        if not line:
            continue
        if line in ("q", "quit", "exit"):
            break

        try:
            if line.endswith("u"):
                us = int(line[:-1].strip())
                servo.set_pulse_us(us)
                print("set pulse=%dus" % us)
            elif line.startswith("+"):
                cur_angle = servo.set_angle(cur_angle + float(line[1:]))
                print("set angle=%.1f" % cur_angle)
            elif line.startswith("-"):
                cur_angle = servo.set_angle(cur_angle - float(line[1:]))
                print("set angle=%.1f" % cur_angle)
            else:
                cur_angle = servo.set_angle(float(line))
                print("set angle=%.1f" % cur_angle)
        except Exception as e:
            print("parse error: %s" % e)
finally:
    servo.deinit()
    print("servo off")
