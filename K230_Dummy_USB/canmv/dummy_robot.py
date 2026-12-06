"""Dummy V2 REF 的完整、带风险分级的 K230 机器人接口。

本模块只在用户显式调用方法时发送 Fibre 请求。风险授权与 USB 并发锁由
DummyController 提供；开机和重连过程不会自动执行任何运动或维护命令。
"""

import time

from dummy_interface import (
    COMMAND_CONTINUOUS_TRAJECTORY,
    COMMAND_MOTOR_TUNING,
    COMMAND_TARGET_POINT_INTERRUPTABLE,
    COMMAND_TARGET_POINT_SEQUENTIAL,
    EP_SERIAL_NUMBER,
    HAND_FUNCTIONS,
    JOINT_LIMITS_DEG,
    RISK_MAINTENANCE,
    RISK_MOTION,
    RISK_READ,
    ROBOT_FUNCTIONS,
    ROOT_FUNCTIONS,
    TUNING_FUNCTIONS,
    TYPE_SIZES,
    joint_angle_endpoint,
    joint_function_spec,
    pack_value,
    require_finite,
    unpack_value,
)


LONG_MOTION_TIMEOUT_MS = 300000
# REF 固件 DummyRobot::initPose 的上电固定值。电机 ``angle`` 端点返回
# 相对该姿态的角度，而 MoveJ/FK 使用加上 initPose 后的运动学关节角。
# The connected Dummy V2 firmware was measured on 2026-09-29 by comparing
# robot.move_j.j2 (endpoint 311) with joint_2.angle (endpoint 50):
#     -65.6884 - 9.311203 = -74.9996 deg
# Its J2 initPose is therefore -75 deg.  The archived reference source says
# -73 deg, but it is not byte-identical to the firmware running on this arm.
KINEMATIC_REST_OFFSETS_DEG = (0.0, -75.0, 180.0, 0.0, 0.0, 0.0)
# 关节实际角 = 固件运动学读数 + 本偏移。J4 零位会在两个相差约 7° 的状态
# 之间跳变，两次都发生在 Dummy 断电/重启前后：2026-10-11 03:04～03:57 跳到
# +6.82°（17 张高位照片拟合），2026-10-14 11:23 之后又跳回约 0°（17:05～17:10
# 四张照片在 +6.82° 补偿下仍需 −6.7°～−7.7°）。当前取 0。跳变后必须用
# 标定板照片重新拟合，见 calibration_data/grasp_runs/cli/j4_offset_rediagnosis_20261012。
# joint_angles() 与 move_j() 在这里统一换算，上层的 FK、IK、标定和抓取一律
# 使用实际角。固件自己执行的 resting/homing/MoveL 以及 motor_angles() 仍按
# 固件读数。
# J5：2026-10-22 20:25 电机失能下垂后跳了 −7.20°（= 360°/50，像是数丢了一圈电机）：
# 观察位 4 方块在 12 号格却定位到 46 mm 外。21:37 十个高位姿态拍纸（纸面固定）只放开 J5 零点
# 拟合 −7.20°，误差 74～80 px → 2.52 px、按姿态留一最差 3.89 px；再放开 J2/J3 只变 0.3°。
# 记录 calibration_data/board_relocalize/20261022_213738。改动后 host 的 RESTING_JOINTS_DEG
# J5 须同步（tools/grasp/auto_grasp.py FIRMWARE_RESTING_J5_DEG，有测试）。
# 2026-10-24 06:3x 在休息位重新上电后主观察位核对（calibration_data/zero_checks/20261024_063244）：
# −7.2 补偿下 78.8 px，J5 +1 圈 → 2.38 px（次好 J2+1/J3+1/J5−1 9.40 px），J4 不变 → J5 回到电机原零点，补偿归 0。
# 电机上电只认离标定零位最近的那一圈（±3.6°）：务必在休息位上电。
JOINT_ZERO_OFFSETS_DEG = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
# 与固件 DummyRobot::DEFAULT_JOINT_ACCELERATION_BASES 一致（电机 r/s²），用于逐关节错峰写加速度
DEFAULT_JOINT_ACC_BASES = (150.0, 100.0, 200.0, 200.0, 200.0, 200.0)


def _sleep_ms(delay_ms):
    if delay_ms <= 0:
        return
    if hasattr(time, "sleep_ms"):
        time.sleep_ms(delay_ms)
    else:
        time.sleep(delay_ms / 1000.0)


class DummyRobotAPI:
    """完整机器人 API；所有操作统一经过控制器的锁和安全门。"""

    def __init__(self, protocol, executor, logger=None):
        self.protocol = protocol
        self._executor = executor
        self.logger = logger

    def _read_value(self, endpoint, value_type):
        payload = self.protocol.call(
            endpoint, expected_length=TYPE_SIZES[value_type])
        return unpack_value(value_type, payload)

    def _invoke_spec(self, spec, values=(), timeout_ms=None,
                     expect_ack=True):
        trigger, inputs, output = spec
        if len(values) != len(inputs):
            raise ValueError("接口参数数量不匹配")
        for value, (endpoint, value_type) in zip(values, inputs):
            self.protocol.call(endpoint, pack_value(value_type, value))
        self.protocol.call(
            trigger, timeout_ms=timeout_ms, expect_ack=expect_ack)
        if output is None or not expect_ack:
            return None
        return self._read_value(output[0], output[1])

    def _run(self, risk, stage, callback):
        return self._executor(risk, stage, callback)

    # ---------- 只读主控状态 ----------

    def serial_number(self):
        return self._run(
            RISK_READ, "INFO",
            lambda: self._read_value(EP_SERIAL_NUMBER, "uint64"))

    def controller_temperature(self):
        return self._run(
            RISK_READ, "INFO",
            lambda: self._invoke_spec(ROOT_FUNCTIONS["get_temperature"]))

    def controller_voltage(self):
        return self._run(
            RISK_READ, "INFO",
            lambda: self._invoke_spec(ROOT_FUNCTIONS["get_voltage"]))

    def device_info(self):
        def operation():
            return {
                "serial_number": self._read_value(
                    EP_SERIAL_NUMBER, "uint64"),
                "temperature_c": self._invoke_spec(
                    ROOT_FUNCTIONS["get_temperature"]),
                "voltage_v": self._invoke_spec(
                    ROOT_FUNCTIONS["get_voltage"]),
            }
        return self._run(RISK_READ, "INFO", operation)

    # ---------- 高层机械臂控制 ----------

    def set_enable(self, enabled):
        if not isinstance(enabled, bool):
            raise ValueError("enabled 必须是 bool")
        risk = RISK_MOTION if enabled else RISK_READ
        return self._run(
            risk, "ROBOT_ENABLE",
            lambda: self._invoke_spec(
                ROBOT_FUNCTIONS["set_enable"], (enabled,)))

    def move_j(self, j1, j2, j3, j4, j5, j6):
        values = [j1, j2, j3, j4, j5, j6]
        checked = []
        for index, value in enumerate(values):
            minimum, maximum = JOINT_LIMITS_DEG[index]
            name = "j%d(度)" % (index + 1)
            # 限位属于固件读数坐标：先把实际角换算成固件指令，再检查。
            checked.append(require_finite(
                name, require_finite(name, value) -
                JOINT_ZERO_OFFSETS_DEG[index], minimum, maximum))
        return self._run(
            RISK_MOTION, "MOVE_J",
            lambda: self._invoke_spec(
                ROBOT_FUNCTIONS["move_j"], tuple(checked)))

    def move_l(self, x, y, z, a, b, c):
        # 固件定义：XYZ 为 mm，ABC 为度。可达性最终由 Dummy IK 的 bool
        # 返回值判定；这里只拒绝 NaN/Inf，避免伪造未经证实的工作空间边界。
        values = (
            require_finite("x(mm)", x), require_finite("y(mm)", y),
            require_finite("z(mm)", z), require_finite("a(度)", a),
            require_finite("b(度)", b), require_finite("c(度)", c),
        )
        return self._run(
            RISK_MOTION, "MOVE_L",
            lambda: self._invoke_spec(ROBOT_FUNCTIONS["move_l"], values))

    def homing(self):
        return self._run(
            RISK_MOTION, "HOMING",
            lambda: self._invoke_spec(
                ROBOT_FUNCTIONS["homing"],
                timeout_ms=LONG_MOTION_TIMEOUT_MS))

    def resting(self):
        return self._run(
            RISK_MOTION, "RESTING",
            lambda: self._invoke_spec(
                ROBOT_FUNCTIONS["resting"],
                timeout_ms=LONG_MOTION_TIMEOUT_MS))

    def set_joint_speed(self, speed):
        # 固件虽会把 0 接收下来，但后续 MoveJ 会除以 jointSpeed；K230
        # 主动拒绝 0，防止 Dummy 固件中的除零路径。
        speed = require_finite("speed(度/秒)", speed, 0.001, 100.0)
        return self._run(
            RISK_MOTION, "SPEED",
            lambda: self._invoke_spec(
                ROBOT_FUNCTIONS["set_joint_speed"], (speed,)))

    def set_joint_acc(self, acceleration):
        acceleration = require_finite(
            "acc(百分比)", acceleration, 0.0, 100.0)
        return self._run(
            RISK_MOTION, "ACCELERATION",
            lambda: self._invoke_spec(
                ROBOT_FUNCTIONS["set_joint_acc"], (acceleration,)))

    def set_command_mode(self, mode):
        if (not isinstance(mode, int) or isinstance(mode, bool) or
                mode not in (
                    COMMAND_TARGET_POINT_SEQUENTIAL,
                    COMMAND_TARGET_POINT_INTERRUPTABLE,
                    COMMAND_CONTINUOUS_TRAJECTORY,
                    COMMAND_MOTOR_TUNING)):
            raise ValueError("mode 必须是 1、2、3 或 4")
        risk = (RISK_MAINTENANCE if mode == COMMAND_MOTOR_TUNING
                else RISK_MOTION)
        return self._run(
            risk, "COMMAND_MODE",
            lambda: self._invoke_spec(
                ROBOT_FUNCTIONS["set_command_mode"], (mode,)))

    # ---------- 复位、校准等高危操作 ----------

    def reboot(self):
        # Dummy 主控复位后通常来不及返回 ACK，因此只确认 USB 写入成功；
        # 随后的状态机负责观察断开和重连。
        return self._run(
            RISK_MAINTENANCE, "REBOOT",
            lambda: self._invoke_spec(
                ROBOT_FUNCTIONS["reboot"], expect_ack=False))

    def calibrate_home_offset(self):
        # 该流程会运动、写入零点并最终重启，必须使用维护授权。
        return self._run(
            RISK_MAINTENANCE, "CALIBRATE_HOME",
            lambda: self._invoke_spec(
                ROBOT_FUNCTIONS["calibrate_home_offset"],
                expect_ack=False))

    # ---------- 关节、夹爪、调参对象 ----------

    def joint(self, index):
        return DummyJointAPI(self, index)

    @property
    def joint_all(self):
        return DummyJointAPI(self, 0)

    @property
    def hand(self):
        return DummyHandAPI(self)

    @property
    def tuning(self):
        return DummyTuningAPI(self)

    def motor_angles(self, refresh=True, wait_ms=60):
        """读取六个电机相对零位角；不直接用于 FK 或 MoveJ。"""

        if not isinstance(refresh, bool):
            raise ValueError("refresh 必须是 bool")
        if (not isinstance(wait_ms, int) or isinstance(wait_ms, bool) or
                wait_ms < 0 or wait_ms > 1000):
            raise ValueError("wait_ms 必须是 0～1000 的整数")

        def operation():
            if refresh:
                self._invoke_spec(joint_function_spec(0, "update_angle"))
                _sleep_ms(wait_ms)
            return tuple(self._read_value(
                joint_angle_endpoint(index), "float")
                for index in range(1, 7))

        return self._run(RISK_READ, "JOINT_ANGLES", operation)

    def joint_angles(self, refresh=True, wait_ms=60):
        """读取六个实际运动学角；与 move_j() 的参数是同一坐标。"""

        raw = self.motor_angles(refresh, wait_ms)
        return tuple(raw[index] + KINEMATIC_REST_OFFSETS_DEG[index] +
                     JOINT_ZERO_OFFSETS_DEG[index] for index in range(6))

    def set_joint_acc_staggered(self, acceleration, passes=2, gap_ms=7):
        """逐关节错峰写电机加速度（0～100%）。

        主控 SetJointAcceleration 连发 6 帧 CAN 0x14 时，电机 CAN 滤镜全通 + 3 槽 RX FIFO +
        20 kHz TIM4 抢占会导致 J4/J5（偶尔 J2）丢帧而停在 5% 低档（~72 °/s²）。
        逐关节单帧错峰发送（gap_ms 与主控 5 ms StreamTick 互质）可彻底避免 FIFO 溢出。
        """
        acceleration = require_finite(
            "acc(百分比)", acceleration, 0.0, 100.0)
        if (not isinstance(passes, int) or isinstance(passes, bool) or
                passes < 1 or passes > 5):
            raise ValueError("passes 必须是 1～5 的整数")
        if (not isinstance(gap_ms, int) or isinstance(gap_ms, bool) or
                gap_ms < 1 or gap_ms > 50):
            raise ValueError("gap_ms 必须是 1～50 的整数")
        ratio = acceleration / 100.0
        for _ in range(passes):
            for index, base in enumerate(DEFAULT_JOINT_ACC_BASES, 1):
                spec = joint_function_spec(index, "set_acceleration")
                value = ratio * base
                self._run(
                    RISK_MOTION, "ACCELERATION_J%d" % index,
                    lambda s=spec, v=value: self._invoke_spec(s, (v,)))
                _sleep_ms(gap_ms)


class DummyJointAPI:
    """单关节接口。0 代表 joint_all；直接电机控制均视为维护操作。"""

    def __init__(self, robot, index):
        # joint_function_spec 会统一验证编号。
        joint_function_spec(index, "update_angle")
        self.robot = robot
        self.index = index

    def _invoke(self, name, values=(), risk=RISK_MAINTENANCE,
                timeout_ms=None):
        spec = joint_function_spec(self.index, name)
        stage = "JOINT_%s_%s" % (
            "ALL" if self.index == 0 else self.index, name.upper())
        return self.robot._run(
            risk, stage,
            lambda: self.robot._invoke_spec(
                spec, values, timeout_ms=timeout_ms))

    def angle(self, refresh=False, wait_ms=30):
        if not isinstance(refresh, bool):
            raise ValueError("refresh 必须是 bool")
        if (not isinstance(wait_ms, int) or isinstance(wait_ms, bool) or
                wait_ms < 0 or wait_ms > 1000):
            raise ValueError("wait_ms 必须是 0～1000 的整数")

        def operation():
            if refresh:
                self.robot._invoke_spec(
                    joint_function_spec(self.index, "update_angle"))
                _sleep_ms(wait_ms)
            return self.robot._read_value(
                joint_angle_endpoint(self.index), "float")
        return self.robot._run(RISK_READ, "JOINT_ANGLE", operation)

    def get_temperature(self):
        return self._invoke("get_temperature", risk=RISK_READ)

    def update_angle(self):
        return self._invoke("update_angle", risk=RISK_READ)

    def set_enable(self, enabled):
        if not isinstance(enabled, bool):
            raise ValueError("enabled 必须是 bool")
        risk = RISK_MAINTENANCE if enabled else RISK_READ
        return self._invoke("set_enable", (enabled,), risk=risk)

    def set_enable_temperature(self, enabled):
        if not isinstance(enabled, bool):
            raise ValueError("enabled 必须是 bool")
        return self._invoke("set_enable_temperature", (enabled,))

    def set_position_with_time(self, position, time_value):
        # 固件的参数名为 time，但实现实际把它作为电机速度限制。
        position = require_finite("pos(电机圈数)", position)
        time_value = require_finite("time/速度限制", time_value, 0.0)
        return self._invoke(
            "set_position_with_time", (position, time_value))

    def set_position(self, position):
        return self._invoke(
            "set_position", (require_finite("pos(电机圈数)", position),))

    def set_velocity(self, velocity):
        return self._invoke(
            "set_velocity", (require_finite("vel(电机圈/秒)", velocity),))

    def set_velocity_limit(self, velocity):
        return self._invoke(
            "set_velocity_limit",
            (require_finite("vel(电机圈/秒)", velocity, 0.0),))

    def set_current(self, current):
        return self._invoke(
            "set_current", (require_finite("current", current),))

    def set_current_limit(self, current):
        return self._invoke(
            "set_current_limit",
            (require_finite("current_limit", current, 0.0),))

    def set_node_id(self, node_id):
        if (not isinstance(node_id, int) or isinstance(node_id, bool) or
                node_id < 0 or node_id > 15):
            raise ValueError("node_id 必须是 0～15")
        return self._invoke("set_node_id", (node_id,))

    def set_acceleration(self, acceleration):
        return self._invoke(
            "set_acceleration",
            (require_finite("acc", acceleration, 0.0),))

    def set_enable_on_boot(self, enabled):
        if not isinstance(enabled, bool):
            raise ValueError("enabled 必须是 bool")
        return self._invoke("set_enable_on_boot", (enabled,))

    def set_enable_stall_protect(self, enabled):
        if not isinstance(enabled, bool):
            raise ValueError("enabled 必须是 bool")
        return self._invoke("set_enable_stall_protect", (enabled,))

    def set_dce_kp(self, value):
        return self._invoke("set_dce_kp", (value,))

    def set_dce_kv(self, value):
        return self._invoke("set_dce_kv", (value,))

    def set_dce_ki(self, value):
        return self._invoke("set_dce_ki", (value,))

    def set_dce_kd(self, value):
        return self._invoke("set_dce_kd", (value,))

    def apply_home_offset(self):
        return self._invoke("apply_home_offset")

    def do_calibration(self):
        return self._invoke("do_calibration")

    def erase_configs(self):
        return self._invoke("erase_configs")

    def reboot(self):
        return self._invoke("reboot")


class DummyHandAPI:
    """Dummy 主控 CAN 夹爪接口；区别于 K230 本地 PCA9685 夹爪。"""

    def __init__(self, robot):
        self.robot = robot

    def set_angle(self, angle):
        angle = require_finite("hand angle(度)", angle, 0.0, 30.0)
        return self.robot._run(
            RISK_MOTION, "HAND_ANGLE",
            lambda: self.robot._invoke_spec(
                HAND_FUNCTIONS["set_angle"], (angle,)))

    def set_enable(self, enabled):
        if not isinstance(enabled, bool):
            raise ValueError("enabled 必须是 bool")
        risk = RISK_MOTION if enabled else RISK_READ
        return self.robot._run(
            risk, "HAND_ENABLE",
            lambda: self.robot._invoke_spec(
                HAND_FUNCTIONS["set_enable"], (enabled,)))

    def set_current_limit(self, current):
        current = require_finite("hand current", current, 0.0, 1.0)
        return self.robot._run(
            RISK_MOTION, "HAND_CURRENT_LIMIT",
            lambda: self.robot._invoke_spec(
                HAND_FUNCTIONS["set_current_limit"], (current,)))


class DummyTuningAPI:
    """电机正弦调参接口；仅维护授权后可用。"""

    def __init__(self, robot):
        self.robot = robot

    def set_tuning_freq_amp(self, frequency, amplitude):
        frequency = require_finite("frequency(Hz)", frequency, 0.1, 5.0)
        amplitude = require_finite("amplitude(度)", amplitude, 1.0, 50.0)
        return self.robot._run(
            RISK_MAINTENANCE, "TUNING_FREQ_AMP",
            lambda: self.robot._invoke_spec(
                TUNING_FUNCTIONS["set_tuning_freq_amp"],
                (frequency, amplitude)))

    def set_tuning_flag(self, flag):
        if (not isinstance(flag, int) or isinstance(flag, bool) or
                flag < 0 or flag > 0x3F):
            raise ValueError("flag 必须是 0～63 的关节位掩码")
        return self.robot._run(
            RISK_MAINTENANCE, "TUNING_FLAG",
            lambda: self.robot._invoke_spec(
                TUNING_FUNCTIONS["set_tuning_flag"], (flag,)))
