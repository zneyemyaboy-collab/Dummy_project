"""Star Arm 102-LD 主动臂：读关节角、正运动学，按末端位姿（绝对）映射成 Dummy 关节目标。

本模块只算目标关节角给工作台的蓝色目标臂（幽灵臂）显示，**不发任何 Dummy 运动指令**。
102 系列与 Dummy 构型不同（102：腕俯仰与肩、肘三轴平行，再接腕偏转、腕滚转；Dummy：
三轴交于一点的球形手腕），不能关节对关节，所以按末端位姿映射：

* 两只臂的 Base 重合（都是 z 向上、x 朝前，可设绕 z 的转角），两边桌面对齐：主动臂 Base 原点就在
  桌面上（LD 底座网格最低点 z = 0），Dummy 桌面取标定纸平面；
* 主动臂扳手末端 ↔ Dummy 指尖：水平位置 = 缩放 × 扳手末端水平位置，离桌高度 = 缩放 × 扳手末端离桌高度；
* 姿态：沿手柄由腕部指向扳手末端 ↔ 夹爪接近方向（工具 z），扳手开合方向 ↔ 夹爪夹紧方向（工具 y）；
* 再对 Dummy 解 6 轴位姿解析逆解，按固定规则选一组解（见 ``choose_solution``），目标臂按关节速度限幅滑过去。

10-29 第二次试玩后由“开始跟随时对齐、之后只按增量”改为绝对映射：增量映射里开始时两边的离桌高度差一直
保留（扳手贴到桌面，Dummy 还悬着几厘米），两只臂的姿态也对不上。关节方向（符号）错了映射会明显不对，
所以工作台在 3D 里画出主动臂自身的骨架，接上实物后对照着核对，方向反了改 ``LeaderConfig.signs``。

10-29 第三次试玩后逆解由“以上一帧为初值的数值解”改为解析解：数值解走到哪组解取决于走过的路径，主动臂回到原位
Dummy 不一定回到原来的关节角。解析解每帧列出全部解、按规则选，同一主动臂姿态对应同一组关节角。

舵机通信用 Fashion Star 官方 ``fashionstar_uart_sdk``（1 Mbps；关节 ID 0～5、夹爪手柄 ID 6），
打开时照官方示例 ``stararm102_ro.py`` 先卸力、再重置圈数（LD 本来就是卸力拖动的）。
"""

from __future__ import annotations

import json
import math
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Optional

import numpy as np
from scipy.optimize import least_squares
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
# 主动臂末端点在 link6 坐标系下的默认值（mm），只是没做枢轴标定时的占位。取自 LD URDF 的 link7_left/right 网格
# （闭合位）：左 (10.6, 75.5, −3.0)、右 (−19.1, 75.6, −2.5)。10-29 第三次试玩用户指出这个点是握柄底端、不是
# 扳手末端（之前的 link6 原点也不对），网格上认不准实物的扳手末端，所以用枢轴标定实测（见 solve_pivot），
# 结果存在 star_arm_102ld.json 的 tip_mm。
LEADER_TIP_MM = (-4.2, 75.6, -2.7)
# 规格表的关节范围（度），只用于显示读数是否离谱，不参与计算。
LEADER_RANGES_DEG = ((-110, 110), (0, 180), (0, 270), (-90, 90), (-65, 65), (-150, 150))
# 官方示例把手柄角 ×1.5 后限在 0～90°（对应 FL 夹爪 0～90°）；这里换成 0～1 的张开比例。
GRIPPER_GAIN = 1.5
GRIPPER_FULL_DEG = 90.0

# 映射与逆解
POSITION_TOLERANCE_MM = 2.0
ORIENTATION_TOLERANCE_DEG = 3.0
ROTATION_WEIGHT_MM_PER_RAD = 60.0     # 姿态残差折算成毫米的权重（≈ 1° 对应 1 mm）
# 求最近解时偏离上一帧的轻微惩罚。10-29 实测 0.02 太大：目标一旦停住就越拉越远，
# 惩罚把位姿误差顶在 1～2 mm / 3～4°、刚好过不了门限，目标臂原地卡住（最长 5 s）。
SEED_WEIGHT_PER_DEG = 0.002
# 够不到时求“最近解”拉向最后一次精确跟上的关节角的权重：不拉的话最近解会在边界上一路漂（J1、J6 漂几十度），
# 回到可达区时换成另一种构型（10-29 回归测试抓到）
BOUNDARY_ANCHOR_WEIGHT_PER_DEG = 0.05
# 求最近解的迭代上限：每帧都从上一帧接着解，没解完下一帧继续；上限压住偶发的长耗时
# （一次几十毫秒就是一次卡顿）。10-29 用 467 s 实录回放：60 → 20 质量不变、最长 59 → 31 ms。
IK_MAX_EVALUATIONS = 20
MAX_JOINT_SPEED_DEG_S = 90.0          # 目标关节速度限幅（只显示也限，后续接真机沿用）
# Dummy 指尖：夹 25 mm 方块时指尖在法兰外 140 mm（gripper_model.tip_z_mm(25)，与工作台 3D 夹爪一致）
DUMMY_TIP_MM = (0.0, 0.0, 140.0)
# 解析逆解用的 Dummy 几何（mm，取自固件连杆向量）。腕心 = J4～J6 三轴交点；J2、J3 在过 J1 轴的竖直平面内转，
# 前臂向量 (−52, 115) 与 J3 的夹角是 FOREARM_ANGLE。
_SHOULDER_RADIAL, _SHOULDER_HEIGHT = robot_model.LINK_VECTORS_MM[0][0], -robot_model.LINK_VECTORS_MM[0][1]
_UPPER_ARM = robot_model.LINK_VECTORS_MM[1][0]
_FOREARM = math.hypot(robot_model.LINK_VECTORS_MM[2][0], robot_model.LINK_VECTORS_MM[2][2])
_FOREARM_ANGLE = math.atan2(-robot_model.LINK_VECTORS_MM[2][0], robot_model.LINK_VECTORS_MM[2][2])
_WRIST_TO_TIP = robot_model.LINK_VECTORS_MM[5][2] + DUMMY_TIP_MM[2]
# 选解：一个位姿最多 4 组解（J1 朝前 / 朝后 × 手腕两种翻转）。规定 J1 朝着指尖方位、|J4| 不过 90° 的那组是“正常解”；
# 当前这组只要没超出下面的范围就留着不换（否则手腕在 90° 附近来回翻转），超出才换回正常解。
BRANCH_NORMAL_DEG = 90.0
BRANCH_KEEP_DEG = 120.0
J6_KEEP_DEG = 210.0                   # J6 超过这么多就减去整圈：不留绕圈
MIN_TIP_RADIUS_MM = 50.0              # 指尖离 J1 轴太近时方位不可靠，按正前方算
TIP_CLEARANCE_MM = 0.0                # 指尖离桌不低于此（只驱动幽灵臂：允许贴到桌面；接真机前要留余量）
# 没有标定纸平面时的桌面高度（Base 下，mm）：工作区里纸面约在 Base 原点下方 8 mm
DEFAULT_TABLE_Z_MM = -8.4
# 主动臂扳手末端坐标系 → Dummy 工具坐标系：列依次是 Dummy 工具 x、y、z 在扳手坐标系里的方向。
# 扳手坐标系 y 沿手柄由腕部指向扳手末端 → 工具 z（接近）；x 是扳手开合方向（LD link7 绕 z 摆、两侧沿 x 分开）
# → 工具 −y（夹紧，两指对称，取使主动臂零位对应 J6 ≈ 0 的那一侧）；工具 x = y × z → 扳手 −z。
# 主动臂零位（手柄竖直朝下）对应夹爪竖直朝下、手指左右夹、J6 ≈ 0（取 +y 时 J6 ≈ −178°，多转半圈）。
LEADER_TO_TOOL = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]])
# 枢轴标定：把扳手末端顶在桌上一点、绕它转手柄。点开始后留时间把手放到主动臂上，之后自动采集一段
PIVOT_PREPARE_S = 3.0
PIVOT_RECORD_S = 12.0
PIVOT_MIN_STEP_DEG = 0.5              # 手柄姿态变化超过这么多才记一帧：停着不动的帧不增加信息
PIVOT_MIN_SAMPLES = 60
PIVOT_MIN_KEPT_RATIO = 0.6            # 剔除离群帧后至少留下这么多（开头结尾手没放稳的帧会被剔掉）
PIVOT_OUTLIER_MM = 5.0
PIVOT_MAX_RMS_MM = 4.0
# 转动幅度：第二大方向的标准差。只绕一根轴转时，末端沿这根轴的分量解不出来。末端误差约 噪声 / (幅度 × √帧数)：
# 1 mm 噪声、100 帧、5° 时约 1 mm，够用；再严就连 ±25° 的正常绕转（实测约 7°）也会误判失败
PIVOT_MIN_SPREAD_DEG = 5.0
PIVOT_MAX_TRIGGER_SPAN_DEG = 6.0      # 扳手本身会绕手柄转：标定时要捏住不动，否则末端不是一个定点
PIVOT_TIP_RANGE_MM = (20.0, 300.0)    # 解出的末端离 link6 原点的距离，超出就是数据不对
PIVOT_TABLE_WARN_MM = 15.0            # 顶点离主动臂 Base 平面太远：提示核对，不算失败

# Dummy 没有反馈也没有目标时从这里开始：夹爪中心约 (170, 0, 110) mm、工具轴前倾 30° 朝下，各关节都离限位远；
# 也是开始跟随时求逆解的备选初值之一
FOLLOW_START_DEG = (0.0, -33.0, 124.0, 0.0, 59.0, 0.0)
# 开始跟随时求逆解的其他备选初值（不同肘部 / 手腕构型），取能精确到达且离当前姿态最近的
ENGAGE_SEEDS_DEG = (FOLLOW_START_DEG, (0.0, 0.0, 90.0, 0.0, 90.0, 0.0), (0.0, -50.0, 150.0, 0.0, 30.0, 0.0),
                    (0.0, 20.0, 60.0, 0.0, 100.0, 0.0))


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
    base_yaw_deg: float = 0.0          # 主动臂 Base 相对 Dummy Base 绕 z 的转角
    gripper_sign: float = 1.0
    tip_mm: tuple = LEADER_TIP_MM      # 扳手末端在 link6 系下的位置（枢轴标定结果）

    @classmethod
    def load(cls, path: Path = CONFIG_PATH):
        if not Path(path).is_file():
            return cls()
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls(signs=tuple(float(v) for v in data.get("signs", cls.signs)),
                   offsets_deg=tuple(float(v) for v in data.get("offsets_deg", cls.offsets_deg)),
                   base_yaw_deg=float(data.get("base_yaw_deg", 0.0)),
                   gripper_sign=float(data.get("gripper_sign", 1.0)),
                   tip_mm=tuple(float(v) for v in data.get("tip_mm", LEADER_TIP_MM)))

    def joints_deg(self, servo_deg):
        servo = np.asarray(servo_deg, float)[:6]
        return np.asarray(self.signs, float) * (servo - np.asarray(self.offsets_deg, float))

    def gripper_open(self, servo_deg):
        angle = self.gripper_sign * float(servo_deg) * GRIPPER_GAIN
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


def leader_pose_mm(joints_deg, tip_mm=LEADER_TIP_MM):
    """主动臂末端（扳手末端）位姿：link6 姿态，原点移到 tip_mm。"""
    return leader_frames_mm(joints_deg)[-1] @ robot_model._translation(tip_mm)


def leader_points_mm(joints_deg, tip_mm=LEADER_TIP_MM):
    """骨架折线：Base 原点 → 各关节 → 扳手末端（mm）。"""
    frames = leader_frames_mm(joints_deg)
    tip = frames[-1] @ robot_model._translation(tip_mm)
    return [np.zeros(3)] + [frame[:3, 3] for frame in frames] + [tip[:3, 3]]


@dataclass
class PivotResult:
    ok: bool
    reason: str                       # 失败原因 / 成功时的提醒，直接给用户看
    tip_mm: Optional[tuple] = None    # 扳手末端在 link6 系下
    pivot_mm: Optional[tuple] = None  # 顶点在主动臂 Base 下
    rms_mm: float = 0.0
    samples: int = 0
    kept: int = 0
    spread_deg: float = 0.0


def _fit_pivot(frames):
    """最小二乘解 R_i·p + t_i = c：返回 (p, c, 每帧残差 mm)。"""
    rotations = np.array([frame[:3, :3] for frame in frames])
    origins = np.array([frame[:3, 3] for frame in frames])
    count = len(frames)
    matrix = np.zeros((3 * count, 6))
    matrix[:, :3] = rotations.reshape(-1, 3)
    matrix[:, 3:] = np.tile(-np.eye(3), (count, 1))
    solution = np.linalg.lstsq(matrix, -origins.reshape(-1), rcond=None)[0]
    tip, pivot = solution[:3], solution[3:]
    return tip, pivot, np.linalg.norm(rotations @ tip + origins - pivot, axis=1)


def _rotation_spread_deg(frames):
    """手柄转动幅度：各帧姿态相对平均姿态的转动向量，第二大方向的标准差（度）。"""
    rotations = Rotation.from_matrix(np.array([frame[:3, :3] for frame in frames]))
    vectors = (rotations.mean().inv() * rotations).as_rotvec()
    return math.degrees(float(np.linalg.svd(vectors - vectors.mean(axis=0), compute_uv=False)[1]) /
                        math.sqrt(len(frames)))


def solve_pivot(link6_frames_mm, trigger_span_deg=0.0) -> PivotResult:
    """枢轴标定：扳手末端顶在一点不动、手柄绕它转，每帧 link6 位姿都满足 R_i·p + t_i = c，解出末端 p。
    开头结尾手没放稳的帧按残差剔除。这里只信数据：幅度不够、残差大、解出的长度离谱都判失败，不保存。"""
    frames = list(link6_frames_mm)
    total = len(frames)
    if total < PIVOT_MIN_SAMPLES:
        return PivotResult(False, "有效数据只有 %d 帧（要 %d 帧）：手柄转动太少" % (total, PIVOT_MIN_SAMPLES),
                           samples=total)
    if trigger_span_deg > PIVOT_MAX_TRIGGER_SPAN_DEG:
        return PivotResult(False, "标定时扳手动了 %.0f°：捏住扳手不动再标定一次" % trigger_span_deg, samples=total)
    kept = frames
    for _ in range(4):
        tip, pivot, errors = _fit_pivot(kept)
        limit = max(PIVOT_OUTLIER_MM, 3.0 * float(np.median(errors)))
        inliers = [frame for frame, error in zip(kept, errors) if error <= limit]
        if len(inliers) == len(kept) or len(inliers) < PIVOT_MIN_SAMPLES:
            break
        kept = inliers
    tip, pivot, errors = _fit_pivot(kept)
    rms = float(np.sqrt(np.mean(errors ** 2)))
    spread = _rotation_spread_deg(kept)
    result = PivotResult(False, "", tuple(float(v) for v in tip), tuple(float(v) for v in pivot), rms, total,
                         len(kept), spread)
    length = float(np.linalg.norm(tip))
    if len(kept) < PIVOT_MIN_KEPT_RATIO * total:
        result.reason = "只有 %d / %d 帧绕同一点转：扳手末端可能滑动了" % (len(kept), total)
    elif spread < PIVOT_MIN_SPREAD_DEG:
        result.reason = "转动幅度不够（%.0f°，要 %.0f°）：前后、左右都要转" % (spread, PIVOT_MIN_SPREAD_DEG)
    elif rms > PIVOT_MAX_RMS_MM:
        result.reason = "残差 %.1f mm 太大（要 ≤ %.0f mm）：扳手末端可能滑动了" % (rms, PIVOT_MAX_RMS_MM)
    elif not PIVOT_TIP_RANGE_MM[0] <= length <= PIVOT_TIP_RANGE_MM[1]:
        result.reason = "解出的末端离腕部 %.0f mm，不合理" % length
    else:
        result.ok = True
        if abs(pivot[2]) > PIVOT_TABLE_WARN_MM:
            result.reason = "顶点比主动臂 Base 平面%s %.0f mm：确认顶的是桌面" % (
                "高" if pivot[2] > 0 else "低", abs(pivot[2]))
    return result


class PivotRecorder:
    """枢轴标定的采集过程：点开始后先留 PIVOT_PREPARE_S 把手放好，再采 PIVOT_RECORD_S，到时间自动结束。"""

    def __init__(self, config, now):
        self.config = config
        self.began = now
        self.frames = []
        self.raw = []                 # 采集段内每帧读数：存盘后可以离线重算，标定失败不用再去现场
        self._last = None
        self._trigger = []

    def phase(self, now):
        """返回 (阶段, 该阶段剩余秒数)：prepare / record / done。"""
        elapsed = now - self.began
        if elapsed < PIVOT_PREPARE_S:
            return "prepare", PIVOT_PREPARE_S - elapsed
        if elapsed < PIVOT_PREPARE_S + PIVOT_RECORD_S:
            return "record", PIVOT_PREPARE_S + PIVOT_RECORD_S - elapsed
        return "done", 0.0

    def add(self, servo_deg, gripper_deg, now):
        if self.phase(now)[0] != "record":
            return
        self._trigger.append(float(gripper_deg))
        self.raw.append({"t": round(float(now), 4), "servo": [round(float(v), 2) for v in servo_deg],
                         "grip": round(float(gripper_deg), 2)})
        frame = leader_frames_mm(self.config.joints_deg(servo_deg))[-1]
        if self._last is not None:
            change = np.linalg.norm(Rotation.from_matrix(self._last[:3, :3].T @ frame[:3, :3]).as_rotvec())
            if math.degrees(float(change)) < PIVOT_MIN_STEP_DEG:
                return
        self._last = frame
        self.frames.append(frame)

    def solve(self) -> PivotResult:
        span = max(self._trigger) - min(self._trigger) if self._trigger else 0.0
        return solve_pivot(self.frames, span)


def save_tip_mm(tip_mm, path: Path = CONFIG_PATH):
    """把枢轴标定结果写进配置文件（保留其他字段）；None 删掉、恢复默认末端。"""
    path = Path(path)
    data = json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {}
    if tip_mm is None:
        data.pop("tip_mm", None)
        if not data:                  # 文件里只有末端（或本来就没有文件）：不留空配置
            path.unlink(missing_ok=True)
            return
    else:
        data["tip_mm"] = [round(float(v), 2) for v in tip_mm]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def dummy_center_pose_mm(joints_deg):
    """Dummy 夹爪中心（抓取代码用的 125 mm）在 Base 下的位姿。"""
    tcp = robot_model.link_frames_mm(joints_deg)[-1]
    return tcp @ robot_model._translation(robot_model.GRIPPER_CENTER_MM)


def dummy_tip_pose_mm(joints_deg):
    """Dummy 指尖（夹 25 mm 时法兰外 140 mm）在 Base 下的位姿：主动臂扳手末端对应的点。"""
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


def solve_pose_ik(target_mm, seed_deg, anchor_deg=None, anchor_weight=SEED_WEIGHT_PER_DEG,
                  pose_of=dummy_tip_pose_mm):
    """Dummy 6 轴位姿逆解（默认对指尖）：返回 (关节角, 位置误差 mm, 姿态误差 °)。以 seed 为初值，
    并轻微拉向 anchor（默认 = seed）。"""
    target = np.asarray(target_mm, float)
    seed = np.asarray(seed_deg, float)
    anchor = seed if anchor_deg is None else np.asarray(anchor_deg, float)
    lower, upper = _limits()
    # J6 机械范围 ±720°：只在 seed 附近 ±180° 内找，不让一次解出整圈的跳变
    lower, upper = lower.copy(), upper.copy()
    lower[5], upper[5] = max(lower[5], seed[5] - 180.0), min(upper[5], seed[5] + 180.0)
    target_rotation = Rotation.from_matrix(target[:3, :3])

    def residual(q):
        pose = pose_of(q)
        position = pose[:3, 3] - target[:3, 3]
        rotation = (target_rotation.inv() * Rotation.from_matrix(pose[:3, :3])).as_rotvec()
        return np.concatenate([position, ROTATION_WEIGHT_MM_PER_RAD * rotation,
                               anchor_weight * (q - anchor)])

    start = np.clip(seed, lower + 1e-6, upper - 1e-6)
    result = least_squares(residual, start, bounds=(lower, upper), max_nfev=IK_MAX_EVALUATIONS,
                           xtol=1e-9, ftol=1e-9, gtol=1e-9)
    pose = pose_of(result.x)
    position_error = float(np.linalg.norm(pose[:3, 3] - target[:3, 3]))
    rotation_error = math.degrees(float(np.linalg.norm(
        (target_rotation.inv() * Rotation.from_matrix(pose[:3, :3])).as_rotvec())))
    return result.x, position_error, rotation_error


def _wrap_deg(angle):
    return (float(angle) + 180.0) % 360.0 - 180.0


def _wrist_center_mm(target):
    return target[:3, 3] - _WRIST_TO_TIP * target[:3, 2]


def _solutions_in_plane(j1, signed_radial, height, rotation):
    """J1 = j1（弧度）、腕心在这个竖直平面内（离 J1 轴 signed_radial、高 height）时的两组解，不查限位；
    手臂够不到返回空列表。"""
    reach_x, reach_z = signed_radial - _SHOULDER_RADIAL, height - _SHOULDER_HEIGHT
    cosine = (reach_x ** 2 + reach_z ** 2 - _UPPER_ARM ** 2 - _FOREARM ** 2) / (2.0 * _UPPER_ARM * _FOREARM)
    if abs(cosine) > 1.0:
        return []
    bend = math.acos(cosine)
    j2 = math.atan2(reach_x, reach_z) - math.atan2(_FOREARM * math.sin(bend),
                                                   _UPPER_ARM + _FOREARM * math.cos(bend))
    arm = (_wrap_deg(math.degrees(j1)), _wrap_deg(math.degrees(j2)), math.degrees(_FOREARM_ANGLE + bend))
    forearm = robot_model.link_frames_mm(arm + (0.0, 0.0, 0.0))[3][:3, :3]
    local = forearm.T @ rotation
    j5 = math.atan2(math.hypot(local[0, 2], local[1, 2]), local[2, 2])
    if j5 < 1e-9:                     # 手腕伸直：J4、J6 只有和是定的
        j4, j6 = 0.0, math.atan2(local[1, 0], local[0, 0])
    else:
        j4, j6 = math.atan2(local[1, 2], local[0, 2]), math.atan2(local[2, 1], -local[2, 0])
    j4, j5, j6 = math.degrees(j4), math.degrees(j5), math.degrees(j6)
    return [np.array(arm + (_wrap_deg(a), b, _wrap_deg(c)))
            for a, b, c in ((j4, j5, j6), (j4 + 180.0, -j5, j6 + 180.0))]


def _within_limits(joints):
    lower, upper = _limits()
    return bool(np.all(joints >= lower) and np.all(joints <= upper))


def dummy_ik_solutions(target_mm):
    """Dummy 指尖位姿 → 全部限位内的精确解（解析解，J6 取 −180～180°）；够不到时返回空列表。

    J1 由腕心方位定（朝前 / 朝后两种），J2、J3 是平面两连杆；肘部另一种构型 J3 < 25°，在 35° 限位之外，
    所以不用枚举。J4～J6 是 ZYZ 欧拉角：两种翻转 (J4, J5, J6) 与 (J4 + 180, −J5, J6 + 180) 位姿完全相同。
    """
    target = np.asarray(target_mm, float)
    rotation = target[:3, :3]
    wrist = _wrist_center_mm(target)
    radial, azimuth = math.hypot(wrist[0], wrist[1]), math.atan2(wrist[1], wrist[0])
    candidates = (_solutions_in_plane(azimuth, radial, wrist[2], rotation) +
                  _solutions_in_plane(azimuth + math.pi, -radial, wrist[2], rotation))
    return [joints for joints in candidates if _within_limits(joints)]


def dummy_ik_at_j1(target_mm, j1_deg, previous_deg):
    """J1 定在 j1_deg 时离目标最近的解：姿态精确，腕心取它在 J1 所在竖直平面上的投影（J2、J3 只能在这个面内动），
    差的就是腕心到这个面的距离。返回 (关节角, 差多少 mm)，手腕取离 previous_deg 近的一组；没有限位内的解返回 None。"""
    target = np.asarray(target_mm, float)
    wrist = _wrist_center_mm(target)
    angle = math.radians(j1_deg)
    radial = wrist[0] * math.cos(angle) + wrist[1] * math.sin(angle)
    lateral = -wrist[0] * math.sin(angle) + wrist[1] * math.cos(angle)
    candidates = [joints for joints in _solutions_in_plane(angle, radial, wrist[2], target[:3, :3])
                  if _within_limits(joints)]
    if not candidates:
        return None
    previous = np.asarray(previous_deg, float)
    joints = min(candidates, key=lambda q: float(np.abs(q[3:5] - previous[3:5]).max()))
    joints[5] += 360.0 * round((previous[5] - joints[5]) / 360.0)
    return joints, abs(lateral)


def choose_solution(solutions, target_mm, previous_deg=None):
    """从 dummy_ik_solutions 的解里选一组：离开过正常范围再回来时一定回到正常解，所以同一主动臂姿态对应
    同一组关节角（只有手腕 / J1 正处在 BRANCH_NORMAL_DEG～BRANCH_KEEP_DEG 之间时才取决于从哪边来）。"""
    target = np.asarray(target_mm, float)
    azimuth = 0.0
    if math.hypot(target[0, 3], target[1, 3]) >= MIN_TIP_RADIUS_MM:
        azimuth = math.degrees(math.atan2(target[1, 3], target[0, 3]))

    def within(joints, limit):
        return abs(_wrap_deg(joints[0] - azimuth)) <= limit and abs(joints[3]) <= limit

    chosen = None
    if previous_deg is not None:
        previous = np.asarray(previous_deg, float)
        nearest = min(solutions, key=lambda q: float(np.abs(q[:5] - previous[:5]).max()))
        if within(nearest, BRANCH_KEEP_DEG):
            chosen = nearest.copy()
            turns = round((previous[5] - chosen[5]) / 360.0)      # 沿用当前的圈数，J6 不在 ±180° 处跳一圈
            if abs(chosen[5] + 360.0 * turns) <= J6_KEEP_DEG:
                chosen[5] += 360.0 * turns
    if chosen is None:
        chosen = min(solutions, key=lambda q: (not within(q, BRANCH_NORMAL_DEG),
                                               abs(_wrap_deg(q[0] - azimuth)) + abs(q[3])))
    return chosen


@dataclass
class MappingResult:
    joints: Optional[tuple]          # 本帧给幽灵臂的 Dummy 关节角（越界时保持上一帧）
    ok: bool
    reason: str
    position_error_mm: float = 0.0
    rotation_error_deg: float = 0.0
    target_tip_mm: Optional[tuple] = None    # 本帧 Dummy 指尖目标点（已做桌面限高）


@dataclass
class CartesianMapper:
    """主动臂扳手末端位姿（绝对）→ Dummy 指尖位姿 → Dummy 关节目标（见模块说明）。

    ``board_mm`` 是标定纸在 Dummy Base 下的位姿（桌面平面）；None 时桌面取 DEFAULT_TABLE_Z_MM。
    """
    config: LeaderConfig = field(default_factory=LeaderConfig)
    scale: float = 1.0
    max_speed_deg_s: float = MAX_JOINT_SPEED_DEG_S
    board_mm: Optional[np.ndarray] = None

    def __post_init__(self):
        self.engaged = False
        self._joints = None          # 目标臂当前显示的关节角（按速度限幅追向 _solution）
        self._solution = None        # 上一帧的解（选解时沿用它的构型，求最近解时当初值）
        self._last_exact = None      # 最后一次精确到达的解（够不到时拉住构型）
        self._time = None

    def target_pose_mm(self, leader_servo_deg):
        """主动臂读数 → Dummy 指尖目标位姿（未做桌面限高）。"""
        leader = leader_pose_mm(self.config.joints_deg(leader_servo_deg), self.config.tip_mm)
        align = Rotation.from_euler("z", self.config.base_yaw_deg, degrees=True).as_matrix()
        position = self.scale * align @ leader[:3, 3]         # 主动臂 Base 原点在桌面上：z 就是离桌高度
        position[2] += table_z_mm(self.board_mm, position[0], position[1])
        target = np.eye(4)
        target[:3, 3] = position
        target[:3, :3] = align @ leader[:3, :3] @ LEADER_TO_TOOL
        return target

    def engage(self, leader_servo_deg, dummy_joints_deg, now):
        """开始跟随：目标臂从 dummy_joints_deg（当前目标 / 实测）出发，滑到主动臂当前姿态对应的位置。
        够得到就取正常解（与从哪里开始无关）；够不到就试几组初值，取离目标最近的。"""
        self._joints = np.asarray(dummy_joints_deg, float)
        target = self._clamped(self.target_pose_mm(leader_servo_deg))[0]
        solutions = dummy_ik_solutions(target)
        if solutions:
            self._solution = choose_solution(solutions, target)
            self._last_exact = self._solution
        else:
            best = None
            for seed in (self._joints,) + tuple(np.asarray(s, float) for s in ENGAGE_SEEDS_DEG):
                joints, position_error, rotation_error = solve_pose_ik(target, seed)
                key = (position_error + rotation_error, float(np.abs(joints - self._joints).max()))
                if best is None or key < best[0]:
                    best = (key, joints)
            self._solution = best[1]
            self._last_exact = self._joints.copy()
        self._time = now
        self.engaged = True

    def release(self):
        self.engaged = False

    def _clamped(self, target):
        """指尖低于桌面（+ TIP_CLEARANCE_MM）时抬到桌面高度：返回 (目标, 是否抬高, 原目标离桌高度)。"""
        floor = table_z_mm(self.board_mm, target[0, 3], target[1, 3]) + TIP_CLEARANCE_MM
        height = target[2, 3] - floor + TIP_CLEARANCE_MM
        if target[2, 3] >= floor:
            return target, False, height
        target = target.copy()
        target[2, 3] = floor
        # 扳手正好贴着桌面时读数会在 0 上下抖，低于 0.5 mm 以内只限高、不报“低于桌面”
        return target, height < -0.5, height

    def _limit_j1(self, target, joints, limit):
        """腕心靠近 J1 轴（肩部奇异）时 J1 要瞬间转几十度。J1 本身按限速走，其余关节按 J1 实际走到的位置重新解：
        姿态始终精确，指尖只差腕心到 J1 平面的距离。各关节各自插值的话，10-29 实录里指尖最多偏 150 mm。"""
        gap = joints[0] - self._solution[0]
        if abs(gap) <= limit:
            return None
        return dummy_ik_at_j1(target, self._solution[0] + math.copysign(limit, gap), self._solution)

    def update(self, leader_servo_deg, now) -> MappingResult:
        """够得到就精确跟；够不到（关节限位 / 臂展）就取限位内离目标最近、且贴近最后精确构型的解继续跟，
        不原地停住；目标指尖低于桌面时抬到桌面高度再跟。只有最近解的指尖仍低于桌面才停在上一帧。"""
        if not self.engaged:
            return MappingResult(None, False, "未开始跟随")
        target, raised, height = self._clamped(self.target_pose_mm(leader_servo_deg))
        point = tuple(float(v) for v in target[:3, 3])
        hold = tuple(float(v) for v in self._joints)
        notes = ["指尖贴着桌面（主动臂低于桌面 %.0f mm）" % -height] if raised else []
        solutions = dummy_ik_solutions(target)
        exact = bool(solutions)
        limit = self.max_speed_deg_s * max(1e-3, now - self._time)
        if exact:
            joints, position_error, rotation_error = choose_solution(solutions, target, self._solution), 0.0, 0.0
            lagging = self._limit_j1(target, joints, limit)
            if lagging is not None:
                joints, position_error = lagging
                notes.append("J1 限速追赶中（差 %.0f mm）" % position_error)
            self._last_exact = joints
        else:
            joints, position_error, rotation_error = solve_pose_ik(
                target, self._solution, self._last_exact, BOUNDARY_ANCHOR_WEIGHT_PER_DEG)
            tip = dummy_tip_pose_mm(joints)[:3, 3]
            if tip[2] < table_z_mm(self.board_mm, tip[0], tip[1]) + TIP_CLEARANCE_MM - 1.0:
                return MappingResult(hold, False, "最近可达姿态的指尖低于桌面", position_error,
                                     rotation_error, point)
            exact = position_error <= POSITION_TOLERANCE_MM and rotation_error <= ORIENTATION_TOLERANCE_DEG
            if not exact:
                notes.append("已到 Dummy 限位 / 工作空间边界（差 %.0f mm / %.0f°）" % (position_error, rotation_error))
        self._solution = joints
        step = np.clip(joints - self._joints, -limit, limit)
        if np.any(np.abs(joints - self._joints) > limit + 1e-9):
            notes.append("关节速度限幅中")
        self._joints = self._joints + step
        self._time = now
        # ok：精确跟上（只被速度限幅也算）；指尖被抬到桌面或到了边界时 ok=False，但目标臂照样在动
        return MappingResult(tuple(float(v) for v in self._joints), exact and not raised,
                             "；".join(notes) or "跟随中", position_error, rotation_error, point)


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

    # 扳手末端约在 (191, 4, 84) mm、手柄朝下：绝对映射下 Dummy 夹爪在前方离桌 8 cm 左右朝下
    BASE_DEG = (0.0, 60.0, -10.0, -60.0, 0.0, 0.0)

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
