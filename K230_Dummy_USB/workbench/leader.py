"""Star Arm 102-LD 主动臂：读关节角、正运动学，映射成 Dummy 关节目标。

本模块只算目标关节角，**不发任何 Dummy 运动指令**：工作台拿它驱动蓝色目标臂（幽灵臂）；
点“真机跟随”时再经 ``tools/servo/tele_stream.py`` 发给板端，板端做最终安全裁决。

映射是关节同步（``JointMapper``）：两臂都是 J1 回转 + 肩、肘俯仰，手腕都能俯仰和滚转，关节一一对应，姿势就同步。
每帧只由当前读数决定，主动臂回到同一姿态 Dummy 就回到同一组关节角，没有逆解，也就没有换解和奇异点。

11-05 之前按末端映射（主动臂末端 ↔ Dummy 指尖，再解 6 轴逆解，代码见 d8ddf71）。用户指出 Dummy 不惜一切调整自身位姿，
姿势同步不了：末端位姿一定，逆解就把大臂、前臂全定死了，和主动臂的姿势无关（顶桌时大臂差 43°）。
现在指尖不再和主动臂末端同一点：Dummy 手臂和手腕都比主动臂长，同样的姿势够得更远（11-05 顶桌实录约 1.3 倍）。

关节方向（符号）错了映射会明显不对，所以工作台在 3D 里画出主动臂自身的骨架，接上实物后对照着核对，
方向反了改 ``LeaderConfig.signs``。骨架的末端是 link6 原点（11-05 用户在骨架上指出），手柄前端朝下顶桌。

舵机通信用 Fashion Star 官方 ``fashionstar_uart_sdk``（1 Mbps；关节 ID 0～5、夹爪手柄 ID 6），
打开时照官方示例 ``stararm102_ro.py`` 先卸力、再重置圈数（LD 本来就是卸力拖动的）。
"""

from __future__ import annotations

import ctypes
import json
import math
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Optional

import numpy as np
from scipy.spatial.transform import Rotation

from canmv.dummy_interface import JOINT_LIMITS_DEG
from workbench import robot_model


ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = ROOT / "calibration_data" / "leader" / "star_arm_102ld.json"
SERVO_BAUDRATE = 1_000_000
JOINT_IDS = (0, 1, 2, 3, 4, 5)
GRIPPER_ID = 6
SIM_PORT = "模拟主动臂"
# 102 系列运动链（父连杆系下的原点 xyz 米、rpy 弧度，关节轴）。joint1～5 取官方
# ros2-humble/src/stararm102_description/urdf/star-arm-102.urdf：官方 ROS 2 驱动把舵机角直接当作这份
# URDF 的关节角（robo_driver.servoangle2jointstate 只做度 → 弧度）。joint6 原点取 hardware/102-ld 的
# LD URDF（2026-10-21）：LD 手柄比 FL 夹爪短（0.1186 / 0.15168 m）。LD 的 URDF 把 joint5 写成 fixed，
# 而规格表（J5 ±65°）与驱动（6 个关节舵机）都是 6 轴，这里按 ROS 版取转动轴 (0, 0, −1)。
LEADER_CHAIN = (
    ((0.0, 0.0, 0.02835), (0.0, 0.0, 0.0), (0.0, 0.0, -1.0)),
    ((0.0001, 0.0, 0.062025), (-math.pi / 2.0, 0.0, math.pi), (0.0, 0.0, -1.0)),
    ((0.120565306190578, -0.0101, 0.026), (0.0, 0.0, -math.pi / 2.0), (0.0, 0.0, -1.0)),
    ((0.0162194771204603, -0.107604056191361, -0.026), (0.0, 0.0, -math.pi / 2.0), (0.0, 0.0, -1.0)),
    ((0.035, -0.00138, 0.0), (-math.pi / 2.0, 0.0, 0.0), (0.0, 0.0, -1.0)),
    ((0.1186, 0.0, 0.005875), (-math.pi / 2.0, 0.0, -math.pi / 2.0), (0.0, 0.0, -1.0)),
)
# 主动臂末端点在 link6 坐标系下（mm）：11-05 用户在 3D 骨架上指出真正的末端就是 link6 原点（手柄前端，在 J6 轴上；
# 顶桌实录 J6 扭转时解出的接触点也离轴不到 6 mm）。之前的 (−4.2, 75.6, −2.7) 是握柄底端。
LEADER_TIP_MM = (0.0, 0.0, 0.0)
# 顶桌读数有抖动：压低不超过这个范围算贴着桌面，不报“被桌面挡住”
TABLE_NOISE_MM = 8.0
# 规格表的关节范围（度），只用于显示读数是否离谱，不参与计算。
LEADER_RANGES_DEG = ((-110, 110), (0, 180), (0, 270), (-90, 90), (-65, 65), (-150, 150))
# 官方示例把手柄角 ×1.5 后限在 0～90°（对应 FL 夹爪 0～90°）；这里换成 0～1 的张开比例。
GRIPPER_GAIN = 1.5
GRIPPER_FULL_DEG = 90.0

# 关节同步。两臂大臂、前臂的俯仰角（从竖直向上算，朝前为正）：
#   主动臂 大臂 = J2 − 85.21，前臂 = J2 + J3 + 81.43；Dummy 大臂 = J2，前臂 = J2 + J3 − 24.33。
# 两边角度完全相等时 Dummy J2 = 主动臂 J2 − 85.2、J3 = 主动臂 J3 + 191，但 Dummy 手腕到指尖比主动臂长，手柄前端
# 顶桌时指尖低于桌面 24 mm。J2 再收 5.3°（整条手臂比主动臂后仰 5.3°）后，11-05 顶桌实录里指尖离桌中位 0.4 mm。
SHOULDER_OFFSET_DEG = -90.5
ELBOW_OFFSET_DEG = 191.0
HANDLE_ZERO_PITCH_DEG = 90.0          # 主动臂零位手柄水平朝前。手柄俯仰 = 90 + J2 + J3 + J4，Dummy 夹爪俯仰 = J2 + J3 + J5
# J4 跟手腕偏转的比例：J5 在 ±这个角度内从 −1 渐变到 +1，超出后固定。见 synced_joints_deg
WRIST_FLIP_DEG = 10.0
LIMIT_NOTE = "到限位"
LIFT_ITERATIONS = 4
MIN_LIFT_REACH_MM = 50.0

MAX_JOINT_SPEED_DEG_S = 90.0          # 目标关节速度限幅；真机的速度上限在板端（tele_stream）
# Dummy 指尖：夹 25 mm 方块时指尖在法兰外 140 mm（gripper_model.tip_z_mm(25)，与工作台 3D 夹爪一致）
DUMMY_TIP_MM = (0.0, 0.0, 140.0)
# 没有标定纸平面时的桌面高度（Base 下，mm）：工作区里纸面约在 Base 原点下方 8 mm
DEFAULT_TABLE_Z_MM = -8.4
# Dummy 没有反馈也没有目标时从这里开始：夹爪中心约 (170, 0, 110) mm、工具轴前倾 30° 朝下，各关节都离限位远
FOLLOW_START_DEG = (0.0, -33.0, 124.0, 0.0, 59.0, 0.0)


def _origin(xyz, rpy):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()   # URDF：R = Rz·Ry·Rx
    matrix[:3, 3] = xyz
    return matrix


def _axis_rotation(axis, angle):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_rotvec(np.asarray(axis, float) * angle).as_matrix()
    return matrix


_ORIGINS = tuple(_origin(xyz, rpy) for xyz, rpy, _ in LEADER_CHAIN)


@dataclass
class LeaderConfig:
    """舵机角 → 102 URDF 关节角：q = sign × (舵机角 − offset)。默认与官方 ROS 2 驱动一致（+1、0）。

    2026-10-29 实物核对（COM5，7 个舵机全在线）：折叠零位读数 1 / 0 / 0 / 1 / −0.4 / −3°、手柄 −0.2°；
    逐个转 J1～J6 与手柄，工作台骨架全部同向——默认值即正确，不需要配置文件。
    """
    signs: tuple = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
    offsets_deg: tuple = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    gripper_sign: float = 1.0
    gripper_gain: float = GRIPPER_GAIN          # 夹爪行程放大倍率（1.5=60°满开，4.5=20°满开）
    gripper_offset_deg: float = 0.0             # 闭合死区/零点偏移（°），滤掉自然松手时的轻微虚位
    tip_mm: tuple = LEADER_TIP_MM      # 末端在 link6 系下的位置

    @classmethod
    def load(cls, path: Path = CONFIG_PATH):
        if not Path(path).is_file():
            return cls()
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls(signs=tuple(float(v) for v in data.get("signs", cls.signs)),
                   offsets_deg=tuple(float(v) for v in data.get("offsets_deg", cls.offsets_deg)),
                   gripper_sign=float(data.get("gripper_sign", 1.0)),
                   gripper_gain=float(data.get("gripper_gain", GRIPPER_GAIN)),
                   gripper_offset_deg=float(data.get("gripper_offset_deg", 0.0)),
                   tip_mm=tuple(float(v) for v in data.get("tip_mm", LEADER_TIP_MM)))

    def joints_deg(self, servo_deg):
        servo = np.asarray(servo_deg, float)[:6]
        return np.asarray(self.signs, float) * (servo - np.asarray(self.offsets_deg, float))

    def gripper_open(self, servo_deg):
        angle = (self.gripper_sign * float(servo_deg) - self.gripper_offset_deg) * self.gripper_gain
        return min(1.0, max(0.0, angle / GRIPPER_FULL_DEG))


def leader_frames_mm(joints_deg):
    """102 主动臂各关节坐标系在其 Base 下的位姿（mm）：[T_link1, …, T_link6]；末端取 link6 原点。"""
    frames, current = [], np.eye(4)
    for origin, (_, _, axis), value in zip(_ORIGINS, LEADER_CHAIN, joints_deg):
        current = current @ origin @ _axis_rotation(axis, math.radians(float(value)))
        frame = current.copy()
        frame[:3, 3] *= 1000.0
        frames.append(frame)
    return frames


def leader_points_mm(joints_deg, tip_mm=LEADER_TIP_MM):
    """骨架折线：Base 原点 → 各关节 → 末端（mm）。"""
    frames = leader_frames_mm(joints_deg)
    tip = frames[-1] @ robot_model._translation(tip_mm)
    return [np.zeros(3)] + [frame[:3, 3] for frame in frames] + [tip[:3, 3]]


def dummy_tip_pose_mm(joints_deg):
    """Dummy 指尖（夹 25 mm 时法兰外 140 mm）在 Base 下的位姿。"""
    tcp = robot_model.link_frames_mm(joints_deg)[-1]
    return tcp @ robot_model._translation(DUMMY_TIP_MM)


def table_z_mm(board_mm, x, y):
    """桌面（标定纸平面）在 Base 坐标 (x, y) 处的高度；没有标定时用 DEFAULT_TABLE_Z_MM。"""
    if board_mm is None:
        return DEFAULT_TABLE_Z_MM
    board = np.asarray(board_mm, float)
    normal, origin = board[:3, 2], board[:3, 3]
    return float(origin[2] - (normal[0] * (x - origin[0]) + normal[1] * (y - origin[1])) / normal[2])


def _limits():
    limits = np.asarray(JOINT_LIMITS_DEG, float)
    return limits[:, 0], limits[:, 1]


@dataclass
class MappingResult:
    joints: Optional[tuple]          # 本帧给幽灵臂的 Dummy 关节角
    ok: bool
    reason: str


def synced_joints_deg(leader_deg):
    """主动臂关节角 → Dummy 关节角（关节同步）：返回 (关节角, 到了限位的关节号)。

    J1、J6 转轴方向相反。J2、J3 按上面的偏置。J5 让夹爪俯仰等于手柄俯仰，J2、J3 到限位时也一样。
    主动臂 J5 是手腕偏转、Dummy J4 是前臂滚转：滚转把夹爪甩向哪边取决于 J5 的正负（下压和上翘相反），所以 J4 的比例
    随 J5 过零翻向，手柄往哪摆夹爪就往哪甩（11-05 实录 61% 的姿势原来是反的）。手腕伸直时滚转甩不动夹爪，J4 渐变到 0；
    甩动幅度约为手柄的 sin(J5)，夹爪朝下时才接近。这里不按朝向解 J4：手腕伸直附近它会大幅翻转。
    """
    j1, j2, j3, j4, j5, j6 = (float(value) for value in leader_deg)
    lower, upper = _limits()
    shoulder = min(upper[1], max(lower[1], j2 + SHOULDER_OFFSET_DEG))
    elbow = min(upper[2], max(lower[2], j3 + ELBOW_OFFSET_DEG))
    pitch = HANDLE_ZERO_PITCH_DEG + j2 + j3 + j4 - shoulder - elbow
    wanted = np.array([-j1, j2 + SHOULDER_OFFSET_DEG, j3 + ELBOW_OFFSET_DEG,
                       -j5 * min(1.0, max(-1.0, pitch / WRIST_FLIP_DEG)), pitch, -j6])
    joints = np.clip(wanted, lower, upper)
    return joints, [index + 1 for index in range(6) if abs(joints[index] - wanted[index]) > 1e-9]


@dataclass
class JointMapper:
    """主动臂关节 → Dummy 关节（见模块说明）。

    ``board_mm`` 是标定纸在 Dummy Base 下的位姿（桌面平面）；None 时桌面取 DEFAULT_TABLE_Z_MM。
    """
    config: LeaderConfig = field(default_factory=LeaderConfig)
    max_speed_deg_s: float = MAX_JOINT_SPEED_DEG_S
    board_mm: Optional[np.ndarray] = None
    clearance_mm: float = 0.0        # 离桌下限：只显示时指尖贴桌
    # 真机跟随时换成板端的量法（夹爪中心、纸面外保守取平面），下限也抬到板端检查之上：joints → mm
    height_fn: Optional[Callable] = None

    def __post_init__(self):
        self.engaged = False
        self._joints = None          # 目标臂当前显示的关节角（按速度限幅追向映射结果）
        self._time = None

    def engage(self, leader_servo_deg, dummy_joints_deg, now):
        """开始跟随：目标臂从 dummy_joints_deg（当前目标 / 实测）出发，按速度限幅滑到主动臂的姿势。"""
        self._joints = np.asarray(dummy_joints_deg, float)
        self._time = now
        self.engaged = True

    def release(self):
        self.engaged = False

    def _height_above_table(self, joints):
        if self.height_fn is not None:
            return float(self.height_fn(joints))
        tip = dummy_tip_pose_mm(joints)[:3, 3]
        return float(tip[2] - table_z_mm(self.board_mm, tip[0], tip[1]))

    def _lifted_to_table(self, joints):
        """指尖低于下限时把肩往后收（J5 反向补偿，夹爪朝向不变），抬到下限。返回 (关节角, 原来压低多少 mm)。"""
        pressed = self.clearance_mm - self._height_above_table(joints)
        if pressed <= 0.0:
            return joints, 0.0
        lower, upper = _limits()
        lifted = np.array(joints, float)
        for _ in range(LIFT_ITERATIONS):
            depth = self.clearance_mm - self._height_above_table(lifted)
            if depth <= 0.0:
                break
            frames = robot_model.link_frames_mm(lifted)
            azimuth = math.radians(lifted[0])
            reach = float((frames[4][:3, 3] - frames[1][:3, 3]) @ (math.cos(azimuth), math.sin(azimuth), 0.0))
            turn = math.degrees(depth / max(reach, MIN_LIFT_REACH_MM))
            lifted[1] = max(lower[1], lifted[1] - turn)
            lifted[4] = min(upper[4], lifted[4] + turn)
        return lifted, pressed

    def update(self, leader_servo_deg, now) -> MappingResult:
        if not self.engaged:
            return MappingResult(None, False, "未开始跟随")
        joints, limited = synced_joints_deg(self.config.joints_deg(leader_servo_deg))
        joints, pressed = self._lifted_to_table(joints)
        notes = []
        if limited:
            notes.append("J%s %s" % ("、J".join(str(index) for index in limited), LIMIT_NOTE))
        if pressed > TABLE_NOISE_MM:
            notes.append("指尖贴着桌面（再往下 %.0f mm 被桌面挡住）" % pressed)
        limit = self.max_speed_deg_s * max(1e-3, now - self._time)
        if np.any(np.abs(joints - self._joints) > limit + 1e-9):
            notes.append("关节速度限幅中")
        self._joints = self._joints + np.clip(joints - self._joints, -limit, limit)
        self._time = now
        return MappingResult(tuple(float(v) for v in self._joints), not limited and pressed <= TABLE_NOISE_MM,
                             "；".join(notes) or "跟随中")


@dataclass
class LeaderSample:
    time: float
    servo_deg: tuple                 # ID 0～5 的舵机角（度）
    gripper_deg: float
    rate_hz: float


class LeaderReader:
    """后台线程循环读 102-LD 的 7 个舵机角，最新一帧通过 ``latest()`` 取。"""

    def __init__(self, port, *, rate_hz=60.0, serial_factory=None, manager_factory=None,
                 on_error: Callable[[str], None] | None = None):
        self.port = port
        self.period = 1.0 / rate_hz
        self._serial_factory = serial_factory
        self._manager_factory = manager_factory
        self._on_error = on_error
        self._lock = threading.Lock()
        self._sample = None
        self._stop = threading.Event()
        self._thread = None
        self._uart = None
        self.error = None

    def start(self):
        if self._serial_factory is None:
            import serial
            self._serial_factory = serial.Serial
        if self._manager_factory is None:
            import fashionstar_uart_sdk as uservo
            self._manager_factory = uservo.UartServoManager
        self._uart = self._serial_factory(port=self.port, baudrate=SERVO_BAUDRATE, parity="N",
                                          stopbits=1, bytesize=8, timeout=0)
        manager = self._manager_factory(self._uart)
        manager.stop_on_control_mode(0xff, 0x10, 0x00)     # 全部卸力（LD 本来就拖着走）
        manager.reset_multi_turn_angle(0xff)               # 重置圈数，与官方示例一致
        self._thread = threading.Thread(target=self._run, args=(manager,), daemon=True,
                                        name="leader-102ld")
        self._thread.start()

    def _run(self, manager):
        ids = list(JOINT_IDS) + [GRIPPER_ID]
        count, window = 0, time.monotonic()
        rate = 0.0
        winmm = None
        if sys.platform == "win32":
            try:
                winmm = ctypes.windll.winmm
                winmm.timeBeginPeriod(1)
            except Exception:
                winmm = None
        try:
            while not self._stop.is_set():
                began = time.monotonic()
                try:
                    data = manager.send_sync_servo_monitor(ids, realtime=True)
                except Exception as error:      # 串口拔掉等：记下原因、停止读数
                    self.error = "%s: %s" % (type(error).__name__, error)
                    if self._on_error:
                        self._on_error(self.error)
                    return
                # realtime=True 时没回应的舵机返回新建的空对象，而不是 manager.servos 里的那个
                missing = [i for i in ids if data[i] is not manager.servos.get(i)]
                if not missing:
                    count += 1
                    if began - window >= 1.0:
                        rate, count, window = count / (began - window), 0, began
                    with self._lock:
                        self._sample = LeaderSample(began, tuple(float(data[i].angle_monitor) for i in JOINT_IDS),
                                                    float(data[GRIPPER_ID].angle_monitor), rate)
                else:
                    self.error = "舵机 %s 没有回应" % ",".join(str(i) for i in missing)
                self._stop.wait(max(0.0, self.period - (time.monotonic() - began)))
        finally:
            if winmm is not None:
                try:
                    winmm.timeEndPeriod(1)
                except Exception:
                    pass

    def latest(self) -> Optional[LeaderSample]:
        with self._lock:
            return self._sample

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._uart is not None:
            try:
                self._uart.close()
            except Exception:
                pass


class SimulatedLeader:
    """模拟主动臂（工作台 ``--sim`` 与测试用）：在一个舒适姿态附近缓慢画圈，手柄周期开合。"""

    # 手柄前端朝下、在前方离桌几厘米：Dummy 夹爪朝下
    BASE_DEG = (0.0, 134.0, -140.0, 97.0, 0.0, 0.0)

    def __init__(self, port=SIM_PORT, clock=time.monotonic, **_):
        self.port = port
        self.clock = clock
        self._start = None
        self.error = None

    def start(self):
        self._start = self.clock()

    def servo_at(self, t):
        a = 2.0 * math.pi * t / 8.0
        offsets = (12.0 * math.sin(a), 8.0 * math.sin(2 * a), -8.0 * math.sin(2 * a),
                   6.0 * math.cos(a), 10.0 * math.sin(a), 20.0 * math.sin(a / 2))
        return tuple(b + o for b, o in zip(self.BASE_DEG, offsets))

    def latest(self):
        if self._start is None:
            return None
        t = self.clock() - self._start
        gripper = 30.0 * (0.5 + 0.5 * math.sin(2.0 * math.pi * t / 5.0))
        return LeaderSample(self.clock(), self.servo_at(t), gripper, 60.0)

    def stop(self):
        self._start = None
