"""CLI adapter for the K230-local PCA9685/MG996R gripper.

The Dummy controller also exposes a CAN ``hand`` endpoint.  That endpoint is
not wired to the gripper on this robot.  This module deliberately keeps the
two backends separate while giving the friendly CLI a small, safety-gated API
for the real gripper.
"""

import os


ANGLE_MIN_DEG = 0.0
ANGLE_MAX_DEG = 30.0
CLOSE_PULSE_US = 700
OPEN_PULSE_US = 2000
# 2026-10-05 现场复测：1700us 内距约 45-50 mm、1600us 仍超过 35 mm，
# 均无法夹住 25 mm 方块；1300us 空载内距约 20-25 mm，监督抓取后稳定抬起。
# 1700us 是操作者指定的位置，实测内距约 45-50 mm，无法夹住 25 mm 方块。
# 这不是夹持力控制，也不解除自动抓取防撞封锁。
GRASP_25MM_PULSE_US = 1700
OFFLINE_ENABLE_FILE = "offline_motion_test.enable"
OFFLINE_RUNNING_FILE = "offline_motion_test.running"

_last_angle_deg = None
_last_pulse_us = None


def _path_exists(name):
    try:
        return name in os.listdir("/sdcard")
    except OSError:
        return False


def _require_offline_idle():
    if _path_exists(OFFLINE_RUNNING_FILE):
        raise RuntimeError("脱机动作正在运行；禁止同时控制夹爪")
    if _path_exists(OFFLINE_ENABLE_FILE):
        raise RuntimeError("脱机动作仍处于启用状态；先将脱机程序下线")


def _run_motion(operation):
    """Run one local gripper write under the controller's motion gate."""
    import dummy_controller as dc

    controller = dc.get_controller()
    controller._acquire()
    try:
        controller._require_ready()
        controller._require_risk_authorization("motion")
        _require_offline_idle()
        return operation()
    finally:
        controller._release()


def _pulse_for_angle(angle):
    angle = float(angle)
    if angle < ANGLE_MIN_DEG or angle > ANGLE_MAX_DEG:
        raise ValueError("夹爪角度必须在 0～30 度之间")
    ratio = angle / (ANGLE_MAX_DEG - ANGLE_MIN_DEG)
    return int(round(CLOSE_PULSE_US +
                     (OPEN_PULSE_US - CLOSE_PULSE_US) * ratio))


def _write_angle(angle):
    global _last_angle_deg, _last_pulse_us
    import gripper

    angle = float(angle)
    pulse_us = _pulse_for_angle(angle)
    applied = gripper.set_pulse_us(pulse_us)
    _last_angle_deg = angle
    _last_pulse_us = int(applied)
    return status()


def _write_pulse(pulse_us):
    global _last_angle_deg, _last_pulse_us
    import gripper

    pulse_us = int(pulse_us)
    if pulse_us < CLOSE_PULSE_US or pulse_us > OPEN_PULSE_US:
        raise ValueError("夹爪脉宽必须在 700～2000 us 之间")
    applied = gripper.set_pulse_us(pulse_us)
    _last_pulse_us = int(applied)
    _last_angle_deg = ((float(applied) - CLOSE_PULSE_US) *
                       (ANGLE_MAX_DEG - ANGLE_MIN_DEG) /
                       (OPEN_PULSE_US - CLOSE_PULSE_US))
    return status()


def enable():
    """Initialize the PCA9685 safely without commanding a gripper position."""
    def operation():
        import gripper
        gripper.init()
        return status()

    return _run_motion(operation)


def disable():
    """Disable CH0 PWM.  This removes holding torque and may release an item."""
    def operation():
        import gripper
        gripper.off()
        return status()

    return _run_motion(operation)


def set_angle(angle):
    """Map the CLI-compatible 0..30 degree range to calibrated PWM."""
    angle = float(angle)
    _pulse_for_angle(angle)
    return _run_motion(lambda: _write_angle(angle))


def set_pulse_us(pulse_us):
    """Set an explicit bounded PWM target; this is position, not force control."""
    pulse_us = int(pulse_us)
    if pulse_us < CLOSE_PULSE_US or pulse_us > OPEN_PULSE_US:
        raise ValueError("夹爪脉宽必须在 700～2000 us 之间")
    return _run_motion(lambda: _write_pulse(pulse_us))


def open():
    """Open to the latest bench-tested maximum: 30 degrees / 2000us."""
    return set_angle(ANGLE_MAX_DEG)


def close():
    """Close to the calibrated endpoint: 0 degrees / 700us."""
    return set_angle(ANGLE_MIN_DEG)


def grasp_25mm():
    """Use the conservative 25 mm cube position limit, never full-close."""
    return set_pulse_us(GRASP_25MM_PULSE_US)


def status():
    """Return software state without initializing I2C or moving the gripper."""
    import gripper

    state = gripper.state()
    return {
        "backend": "k230_pca9685_ch0",
        "initialized": state != "uninitialized",
        "pwm_active": state not in ("uninitialized", "off"),
        "state": state,
        "last_cli_angle_deg": _last_angle_deg,
        "last_cli_pulse_us": _last_pulse_us,
        "angle_range_deg": (ANGLE_MIN_DEG, ANGLE_MAX_DEG),
        "pulse_range_us": (CLOSE_PULSE_US, OPEN_PULSE_US),
    }
