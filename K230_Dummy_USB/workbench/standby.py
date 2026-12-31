"""远控工作台的待机策略。只消费已匹配的回执，不开串口，不启动计时线程。"""

from __future__ import annotations

import ast
import math
from dataclasses import dataclass

from canmv.dummy_interface import JOINT_LIMITS_DEG


DEFAULT_IDLE_S = 300
FAST_POLL_S = .25
QUIET_POLL_S = 1.0      # 保持在工作台 1.5 s 新鲜度门限内
MAX_GAP_S = 1.5
STABLE_DEG = .1
REST_TOL_DEG = .5
RETURN_TIMEOUT_S = 60.
ARRIVAL_SAMPLES = 3
PROBE = "standby-probe"
PARK = "standby-rest"
SAVE = "standby-save"
DISABLE = "standby-disable"
LABELS = (PROBE, PARK, SAVE, DISABLE)
POWER_TRANSITIONS = ("check_power", "closing", "power_main", "power_top", "power_wrist", "waking")
POWER_LOCK = ("disabling", "sleep", "power_fault") + POWER_TRANSITIONS
NOT_COMMISSIONED = "固定托架无传感器。本版仅模拟三机休眠，实机待回位路径与托架承重验收。"

# 不进入流式模式。用固件一次快照替代刷新 + 逐轴六次读数。只在用户启用后使用。
# 不依赖新版板端回位模块，原有流式固件已在 Resting 时也能节能。
PROBE_PAYLOAD = (
    "import dummy_controller as dc; "
    "(lambda s,a:(s.joints,s.timestamp_us,s.flags,s.reply_age_ms,s.state,s.fault,"
    "a['motion_armed'],a['maintenance_armed'],dc.get_controller().rgb_enabled,"
    "__import__('gripper').state(),"
    "__import__('vision_service').get_service().status(False)['state'],"
    "globals().get('_CW_STATE') is not None,id(dc.robot())))"
    "(__import__('dummy_stream').read_state(dc.robot()),dc.get_controller().authorization_status(False))")
SAVE_PAYLOAD = (
    "import dummy_controller as dc; "
    "(dc.disarm() is True and dc.rgb_enable(False) is not False "
    "and dc.get_controller().rgb_enabled is False)")


def resting_pose():
    # 和抓取、用户预设共用同一套现场零偏，避免另外维护一个硬编码休息位。
    from tools.grasp.auto_grasp import RESTING_JOINTS_DEG
    return tuple(map(float, RESTING_JOINTS_DEG))


def delta(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def _measured_profile():
    from tools.grasp import auto_grasp as ag

    ag.require_no_board_alignment_hold()
    profile = ag.require_execution_evidence()
    if profile.get("measured") is not True or profile.get("_host_operator_override"):
        raise ValueError("自动回位需要实测碰撞包络")
    return profile


def return_restriction():
    """在确认前说明当前可用范围，不能让以后的标定变化扩大本次许可。"""
    try:
        _measured_profile()
    except (OSError, RuntimeError, ValueError, KeyError, TypeError) as error:
        if "碰板" in str(error):
            return "碰板后的夹爪 TCP 尚未复验"
        return str(error) or "实机标定未通过"
    return ""


def check_return_path(start):
    """发出前重新读取配置。不允许人工临时放行，也不自动尝试第二条路线。"""
    from tools.grasp import auto_grasp as ag
    from tools.grasp.grasp_planner import load_board_transform

    profile = _measured_profile()
    board = load_board_transform()
    ag._validate_swept_path(start, ag.RESTING_JOINTS_DEG, profile, board, "自动回 Resting")


@dataclass(frozen=True)
class Sample:
    joints: tuple
    stamp: int
    flags: int
    age: int
    state: int
    fault: int
    armed: bool
    maintenance: bool
    rgb: bool | None
    grip: str
    vision: str
    wrist: bool
    robot: int

    @classmethod
    def parse(cls, result):
        fields = ast.literal_eval(result)
        if not isinstance(fields, tuple) or len(fields) != 13:
            raise ValueError("待机快照不完整")
        q, *rest = fields
        if (not isinstance(q, (list, tuple)) or len(q) != 6 or
                any(type(x) not in (int, float) or not math.isfinite(x) for x in q)):
            raise ValueError("六轴反馈无效")
        sample = cls(tuple(map(float, q)), *rest)
        if (any(type(x) is not int for x in (sample.stamp, sample.flags, sample.age,
                                             sample.state, sample.fault, sample.robot)) or
                any(type(x) is not bool for x in (sample.armed, sample.maintenance, sample.wrist)) or
                (sample.rgb is not None and type(sample.rgb) is not bool) or
                not isinstance(sample.grip, str) or not isinstance(sample.vision, str) or
                not 0 <= sample.stamp < 2**32 or not 0 <= sample.flags < 2**16):
            raise ValueError("待机状态字段无效")
        return sample

    @property
    def finished(self):
        return (self.flags >> 9) & 63 == 63

    def check(self, *, disabled=False):
        # 对应 dummy_stream 的 ENABLED、STREAMING、WATCHDOG、MOTOR_STALE 等位。
        if disabled and (self.flags & 1 or self.armed):
            raise ValueError("未确认电机失能和运动锁定")
        if not disabled and not self.flags & 1:
            raise ValueError("电机未使能，禁止自动使能")
        if self.state or self.fault or self.flags & 0x1FE:
            raise ValueError("主控流式占用或有故障标志")
        if not 0 <= self.age < 25:
            raise ValueError("电机回包过旧")
        if self.maintenance or self.wrist or self.vision != "STOPPED":
            raise ValueError("维护、腕部取图或普通视觉未退出")
        if any(not lo - .25 <= x <= hi + .25
               for x, (lo, hi) in zip(self.joints, JOINT_LIMITS_DEG)):
            raise ValueError("关节反馈越限，检查下垂及零点")

    def return_payload(self, goal):
        # 只有数值来自上一个快照。板端再核验时钟、起点、零偏和固定目标。
        return ("import dummy_controller as dc; "
                "__import__('idle_rest').return_once('I_UNDERSTAND_MOTION',%r,%r,%r,%r)"
                % (self.robot, self.stamp, self.joints, goal))

    def disable_payload(self, goal):
        return ("import dummy_controller as dc; __import__('idle_rest').disable_parked(%r,%r,%r)"
                % (self.robot, self.stamp, goal))


@dataclass(frozen=True)
class Status:
    phase: str = "off"
    message: str = ""
    remaining_s: int | None = None
    power_down: bool = False

    @property
    def sleeping(self):
        return self.phase in ("standby", "monitor", "sleep")

    @property
    def enabled(self):
        return self.phase not in ("off", "blocked", "monitor", "awake_disabled")

    @property
    def busy(self):
        return self.phase in ("returning", "saving", "disabling") + POWER_TRANSITIONS

    @property
    def protected(self):
        return self.phase in POWER_LOCK

    @property
    def can_wake(self):
        return self.phase in ("sleep", "power_fault")


class Standby:
    """所有访问均由 RobotLink 的状态锁串行化。异常后只允许人工重新开启。"""

    def __init__(self):
        self.phase = "off"
        self.message = ""
        self.sample = None
        self.sample_at = None
        self.pending = None
        self.idle_since = None
        self.guard = None
        self.timeout_s = DEFAULT_IDLE_S
        self.goal = None
        self.robot = None
        self.previous_stamp = None
        self.confirmed = []
        self.return_at = None
        self.progress_at = None
        self.best_error = math.inf
        self.immediate = False
        self.restriction = ""
        self.expected = None
        self.power_down = False

    @property
    def enabled(self):
        return self.phase not in ("off", "blocked", "awake_disabled")

    def start(self, timeout_s, guard, immediate=False, restriction="", *, power_down=False):
        self.power_down = power_down
        self.timeout_s = timeout_s
        self.guard = guard
        self.goal = resting_pose()
        self.restriction = restriction
        self.restart()
        self.immediate = immediate

    def restart(self, command=""):
        if self.guard is None:
            self.stop()
            return
        words = command.lower().split()
        if len(words) == 7 and words[0] in ("movej", "move-j"):
            self.expected = tuple(map(float, words[1:]))
        elif words in (["robot", "rest"], ["robot", "resting"]):
            self.expected = self.goal
        elif not words or words[0] != "hand":
            self.expected = None
        self.phase, self.message = "watch", "等待六轴停稳"
        self.immediate = False
        self.pending = self.sample = self.sample_at = self.idle_since = None
        self.previous_stamp = None
        self.anchor = None
        self.confirmed.clear()

    def revoke(self):
        """页面在待机后断开时只撤销许可，继续低频监测，绝不补发动作。"""
        self.guard = None
        self.message = "Resting 待机 · 回位许可已撤销"

    def stop(self, reason=""):
        if self.phase in POWER_LOCK:
            if reason and self.phase != "power_fault":
                self.fail_power(reason)
            return
        if self.phase == "awake_disabled":
            return
        self.phase = "blocked" if reason else "off"
        self.message = reason
        self.guard = self.robot = self.pending = self.sample = self.sample_at = None
        self.idle_since = self.previous_stamp = None
        self.confirmed.clear()

    def fail_power(self, reason):
        self.guard = self.pending = None
        self.phase = "power_fault"
        self.message = "休眠未完成 · " + str(reason) + "。禁止运动，请检查并手动唤醒"

    def status(self, now):
        if self.phase == "watch" and self.idle_since is not None:
            seconds = 0 if self.immediate else max(0, math.ceil(self.timeout_s - (now - self.idle_since)))
            tip = "仅 Resting 位节能" if self.restriction else "距休眠" if self.power_down else "距待机"
            return Status("watch", "%s %d:%02d" % (tip, *divmod(seconds, 60)), seconds, self.power_down)
        if self.phase == "standby" and self.guard is None:
            return Status("monitor", self.message)
        return Status(self.phase, self.message, power_down=self.power_down)

    def sent(self, label, now):
        self.pending = (label, now)
        if label == PARK:
            self.phase, self.message = "returning", "正在低速回 Resting"
            self.return_at = self.progress_at = now
            self.best_error = delta(self.sample.joints, self.goal)
            self.idle_since = self.anchor = None
            self.confirmed.clear()
        elif label == SAVE:
            self.phase, self.message = "saving", "正在锁定运动、关闭灯环"
        elif label == DISABLE:
            self.phase, self.message = "disabling", "Resting 已停稳 · 正在核对六轴失能"

    def receive(self, label, result, now):
        if self.pending is None or label != self.pending[0]:
            return
        if now - self.pending[1] > MAX_GAP_S:
            raise ValueError("待机回执超时")
        self.pending = None
        if label != PROBE:
            if result.strip() != "True":
                raise ValueError({PARK: "回位请求未确认", DISABLE: "失能请求未确认"}.get(label, "节能操作未确认"))
            self.sample = None
            return
        s = Sample.parse(result)
        s.check(disabled=self.phase == "disabling")
        if self.robot is not None and s.robot != self.robot:
            raise ValueError("主控连接已更换")
        if self.previous_stamp is not None:
            elapsed = (s.stamp - self.previous_stamp) & 0xFFFFFFFF
            if not 0 < elapsed < 2_000_000:
                raise ValueError("主控时钟停滞或重置")
        self.robot, self.previous_stamp = s.robot, s.stamp
        self.sample, self.sample_at = s, now
        at_rest = delta(s.joints, self.goal) <= REST_TOL_DEG
        if self.phase == "disabling":
            if not at_rest or s.grip != "pulse=2000us":
                raise ValueError("失能后姿态或空爪状态异常")
            self.phase, self.message = "closing", "电机已失能 · 正在关闭双相机"
            self.guard = None
            return s
        if self.phase in ("saving", "standby"):
            if not s.finished or not at_rest:
                raise ValueError("待机姿态改变，请现场检查")
            if self.phase == "saving":
                if s.armed or s.rgb is not False:
                    raise ValueError("未确认运动锁定和灯环关闭")
                self.phase, self.message = "standby", "Resting 待机 · 保持力矩"
            return s
        if self.phase == "returning":
            error = delta(s.joints, self.goal)
            if error < self.best_error - .03:
                self.best_error, self.progress_at = error, now
            if now - self.return_at > RETURN_TIMEOUT_S or now - self.progress_at > 5.:
                raise ValueError("回位超时或停滞，请现场确认机械臂")
            if s.grip != "pulse=2000us":
                raise ValueError("回位时夹爪状态改变")
        if not s.finished or (self.phase == "returning" and not at_rest):
            self.confirmed.clear()
            self.idle_since = self.anchor = None
            return s
        if (any(delta(q, s.joints) > STABLE_DEG for q in self.confirmed) or
                (self.anchor is not None and delta(self.anchor, s.joints) > STABLE_DEG)):
            self.confirmed.clear()
            self.idle_since = self.anchor = None
        self.confirmed.append(s.joints)
        self.confirmed = self.confirmed[-ARRIVAL_SAMPLES:]
        if len(self.confirmed) == ARRIVAL_SAMPLES and self.idle_since is None:
            # 控制器接受 MoveJ 与物理到位是两件事。未到目标便停住不能开始倒计时。
            if self.phase == "watch" and self.expected is not None:
                if (delta(self.expected[:5], s.joints[:5]) > REST_TOL_DEG or
                        abs(self.expected[5] - s.joints[5]) > 1.):
                    raise ValueError("关节停稳但未到上次运动目标，已撤销自动回位")
                self.expected = None
            self.idle_since = now
            self.anchor = s.joints
        return s

    def next_action(self, now):
        """等待状态与回位按单调时钟推进。查询、心跳和预演都不能重置空闲时间。"""
        if self.pending:
            if now - self.pending[1] > MAX_GAP_S:
                raise ValueError("待机请求超时，未重试")
            return None
        if self.sample_at is not None and now - self.sample_at > MAX_GAP_S:
            raise ValueError("待机反馈已过期")
        if self.sample is None or self.idle_since is None or len(self.confirmed) < ARRIVAL_SAMPLES:
            return None
        if self.phase == "watch" and self.status(now).remaining_s != 0:
            return None
        if self.phase not in ("watch", "returning"):
            return None
        if all(delta(q, self.goal) <= REST_TOL_DEG for q in self.confirmed):
            if self.power_down:
                if self.restriction or self.sample.grip != "pulse=2000us":
                    raise ValueError(self.restriction or "夹爪未确认全开，禁止自动失能")
                return DISABLE
            return SAVE
        if self.phase == "returning" or delta(self.sample.joints, self.goal) <= REST_TOL_DEG:
            return None
        if self.restriction:
            raise ValueError(self.restriction + "，仅可在 Resting 位节能")
        if self.sample.grip != "pulse=2000us":
            raise ValueError("夹爪未确认全开，禁止自动回位")
        return PARK
