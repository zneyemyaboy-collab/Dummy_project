# ============================================================
# 舵机驱动模块（SG90 等标准 50Hz 模拟舵机）
# 通过 machine.PWM(50Hz) + machine.FPIOA 控制。
# ============================================================

from machine import PWM, FPIOA


class Servo:
    def __init__(self, pin, channel, freq=50,
                 pulse_min_us=500, pulse_max_us=2500,
                 angle_min=0, angle_max=180):
        self.pulse_min_us = pulse_min_us
        self.pulse_max_us = pulse_max_us
        self.angle_min = angle_min
        self.angle_max = angle_max
        self._angle = None

        # 把物理引脚映射到对应 PWM 通道
        fpioa = FPIOA()
        fpioa.set_function(pin, fpioa.PWM0 + channel)
        self.pwm = PWM(channel, freq=freq)

    def set_angle(self, angle):
        """转到指定角度（自动限幅到 [angle_min, angle_max]）。"""
        a = angle
        if a < self.angle_min:
            a = self.angle_min
        elif a > self.angle_max:
            a = self.angle_max

        span = self.angle_max - self.angle_min
        ratio = (a - self.angle_min) / span if span > 0 else 0.0
        us = self.pulse_min_us + (self.pulse_max_us - self.pulse_min_us) * ratio
        self.pwm.duty_ns(int(us * 1000))
        self._angle = a
        return a

    def set_pulse_us(self, us):
        """直接设置脉宽(us)。"""
        self.pwm.duty_ns(int(us * 1000))

    def center(self):
        return self.set_angle((self.angle_min + self.angle_max) / 2)

    def angle(self):
        return self._angle

    def deinit(self):
        self.pwm.deinit()


class Gripper:
    """二态夹爪：open() 张开、close() 闭合。"""
    def __init__(self, servo, open_angle=0, close_angle=90):
        self.servo = servo
        self.open_angle = open_angle
        self.close_angle = close_angle

    def open(self):
        return self.servo.set_angle(self.open_angle)

    def close(self):
        return self.servo.set_angle(self.close_angle)

    def release(self):
        return self.open()

    def grab(self):
        return self.close()
