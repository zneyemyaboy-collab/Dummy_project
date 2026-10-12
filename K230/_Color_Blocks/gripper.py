# ============================================================
# K230 + PCA9685 + MG996R 夹爪控制接口
#
# 推荐用法：
#   import gripper
#   gripper.open()          # 90°，张开并保持
#   gripper.close()         # 0°，闭合并保持
#   gripper.set_angle(45)   # 0~90° 中间位置
#   gripper.off()           # 关闭 CH0 PWM，解除舵机保持力
#   gripper.deinit()        # 关闭 PWM 并释放 I2C
# ============================================================

import config
from pca9685 import PCA9685, create_i2c

I2C_ID = config.I2C_ID
I2C_SCL_PIN = config.I2C_SCL_PIN
I2C_SDA_PIN = config.I2C_SDA_PIN
I2C_FREQ = config.I2C_FREQ

PCA9685_ADDR = config.PCA9685_ADDR
SERVO_CHANNEL = config.PCA9685_CHANNEL
SERVO_FREQ = config.SERVO_FREQ

# 舵机驱动允许范围；日常动作仍由 CLOSE_US / OPEN_US 限制。
SERVO_MIN_US = config.SERVO_PULSE_MIN_US
SERVO_MAX_US = config.SERVO_PULSE_MAX_US
CLOSE_ANGLE = config.GRIPPER_CLOSE_ANGLE
OPEN_ANGLE = config.GRIPPER_OPEN_ANGLE
CLOSE_US = config.GRIPPER_CLOSE_PULSE_US
OPEN_US = config.GRIPPER_OPEN_PULSE_US


class Gripper:
    """可独立初始化和释放的夹爪控制器。"""

    def __init__(self, i2c=None, addr=PCA9685_ADDR,
                 channel=SERVO_CHANNEL, scan=True):
        self.channel = int(channel)
        self._owns_i2c = i2c is None
        self.i2c = i2c
        self.pca = None
        self._state = "off"

        if self.channel < 0 or self.channel > 15:
            raise ValueError("PCA9685 channel must be 0..15")

        try:
            if self.i2c is None:
                self.i2c = create_i2c(I2C_ID, I2C_SCL_PIN,
                                      I2C_SDA_PIN, I2C_FREQ)

            if scan and addr not in self.i2c.scan():
                raise OSError("PCA9685 not found at 0x%02X" % addr)

            self.pca = PCA9685(self.i2c, addr=addr, freq=SERVO_FREQ,
                               min_us=SERVO_MIN_US,
                               max_us=SERVO_MAX_US)
        except Exception:
            if self._owns_i2c and self.i2c is not None:
                if hasattr(self.i2c, "deinit"):
                    self.i2c.deinit()
                self.i2c = None
            raise

    def open(self):
        """夹爪张开到实测 90°位置，并持续保持。"""
        pulse_us = self.pca.set_servo_us(self.channel, OPEN_US)
        self._state = "open"
        return pulse_us

    def close(self):
        """夹爪闭合到实测 0°位置，并持续保持。"""
        pulse_us = self.pca.set_servo_us(self.channel, CLOSE_US)
        self._state = "closed"
        return pulse_us

    def set_angle(self, angle):
        """设置 0~90° 的夹爪位置；0°闭合，90°张开。"""
        angle = float(angle)
        if angle < CLOSE_ANGLE or angle > OPEN_ANGLE:
            raise ValueError("gripper angle must be %d..%d" %
                             (CLOSE_ANGLE, OPEN_ANGLE))
        ratio = angle / float(OPEN_ANGLE - CLOSE_ANGLE)
        pulse_us = CLOSE_US + (OPEN_US - CLOSE_US) * ratio
        self.pca.set_servo_us(self.channel, int(round(pulse_us)))
        applied = angle
        self._state = "angle=%.1f" % applied
        return applied

    def set_pulse_us(self, pulse_us):
        """标定接口：直接设置脉宽，允许范围 500~2500us。"""
        pulse_us = int(pulse_us)
        if pulse_us < SERVO_MIN_US or pulse_us > SERVO_MAX_US:
            raise ValueError("gripper pulse must be %d..%dus" %
                             (SERVO_MIN_US, SERVO_MAX_US))
        applied = self.pca.set_servo_us(self.channel, pulse_us)
        self._state = "pulse=%dus" % applied
        return applied

    def off(self):
        """关闭舵机 PWM；夹爪不再主动保持力矩。"""
        if self.pca is not None:
            self.pca.channel_off(self.channel)
        self._state = "off"

    def state(self):
        """返回最后一次软件命令对应的状态。"""
        return self._state

    def deinit(self):
        """安全关闭输出；若 I2C 由本对象创建，同时释放 I2C。"""
        self.off()
        if self._owns_i2c and self.i2c is not None:
            # CanMV v1.8 的硬件 I2C 没有 deinit()；兼容其他提供该方法的固件。
            if hasattr(self.i2c, "deinit"):
                self.i2c.deinit()
            self.i2c = None

    # 兼容常用机械臂命名。
    release = open
    grab = close


_default_gripper = None


def init():
    """获取默认夹爪控制器；首次调用时自动初始化。"""
    global _default_gripper
    if _default_gripper is None:
        _default_gripper = Gripper()
    return _default_gripper


def open():
    """张开默认夹爪并保持。"""
    return init().open()


def close():
    """闭合默认夹爪并保持。"""
    return init().close()


def set_angle(angle):
    """设置默认夹爪角度，范围 0~90°。"""
    return init().set_angle(angle)


def set_pulse_us(pulse_us):
    """标定默认夹爪：直接设置 500~2500us 脉宽。"""
    return init().set_pulse_us(pulse_us)


def off():
    """关闭默认夹爪 PWM。"""
    if _default_gripper is not None:
        _default_gripper.off()


def state():
    """返回默认夹爪的最后命令状态。"""
    if _default_gripper is None:
        return "uninitialized"
    return _default_gripper.state()


def deinit():
    """关闭并释放默认夹爪控制器。"""
    global _default_gripper
    if _default_gripper is not None:
        _default_gripper.deinit()
        _default_gripper = None


def release():
    return open()


def grab():
    return close()
