"""PC 侧一次性轨迹执行。只接受经本机审核的轨迹，不启用任何关节。"""
import bisect
from dataclasses import dataclass
import math

from .checks import NAMES, six, delta_deg, validate_points, in_range, within
from .ref_native import RefError, VMAX, AMAX, WATCHDOG_MS

PERIOD = 0.020
MAX_GAP = 0.120
START_TOL = 0.10
# 仅用于首轮台架，小工作区限制不能代替现场碰撞检查。
MAX_EXCURSION = 3.0
MAX_DURATION = 20.


class Cancelled(Exception):
    pass


class GoalTimeout(RefError):
    pass


def finite(value):
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError("需要有限实数")
    return float(value)


@dataclass(frozen=True)
class Plan:
    times: tuple
    positions: tuple
    path: tuple
    goal: tuple
    settle: float

    @classmethod
    def from_dict(cls, data):
        keys = {"names","seconds","degrees","path_deg","goal_deg","settle_s"}
        if not isinstance(data,dict) or set(data)!=keys or data["names"]!=list(NAMES):
            raise ValueError("六轴名称、顺序或字段错误")
        t = tuple(finite(v) for v in data["seconds"])
        q = tuple(six(p) for p in data["degrees"])
        path, goal = six(data["path_deg"]), six(data["goal_deg"])
        settle = finite(data["settle_s"])
        if not 2 <= len(t) == len(q) <= 1000 or t[0]!=0 or not 0 < t[-1] <= MAX_DURATION:
            raise ValueError("轨迹需从 0 秒开始，2～1000 个点，最长 20 秒")
        if not 0 < settle <= 3 or not all(0 < g <= .25 and g <= b <= 2 for g,b in zip(goal,path)):
            raise ValueError("轨迹容差或到位时限不合规")
        if any(delta_deg(p,q[0]) > MAX_EXCURSION for p in q):
            raise ValueError("超过调试范围，单轴相对起点最大 3°")
        validate_points(t,q,q[0],START_TOL,VMAX,AMAX)
        # 匀速段之间及起、终点均检查等效加速度。
        for a,b in ((0,1),(-2,-1)):
            if 2 * delta_deg(q[b],q[a]) > AMAX*(t[b]-t[a])**2 + 1e-6:
                raise ValueError("首段或末段加速度超限")
        return cls(t,q,path,goal,settle)

    def as_dict(self):
        return dict(names=list(NAMES), seconds=list(self.times),
                    degrees=[list(p) for p in self.positions],path_deg=list(self.path),
                    goal_deg=list(self.goal),settle_s=self.settle)

    def at(self,t):
        if t <= 0:
            return self.positions[0]
        if t >= self.times[-1]:
            return self.positions[-1]
        i = bisect.bisect_right(self.times,t)
        a,b = self.times[i-1:i+1]
        alpha = (t-a)/(b-a)
        return tuple(x+(y-x)*alpha for x,y in zip(self.positions[i-1], self.positions[i]))


def arrived(frame):
    return frame.flags & 0x7e00 == 0x7e00


def idle_errors(s,rtt,*,plan=None):
    return [txt for problem,txt in [
        (s.fault!=0 or s.state!=0 or (s.flags&0x81fe)!=0,"非空闲或有故障"),
        (not s.flags&1,"当前失能"),
        (not arrived(s),"六轴未全部到位"),
        (s.age_ms+rtt >= 25,"反馈或 USB 读取超时"),
        (not in_range(s.q if plan is None else checked_position(s,plan)),"位置越限")] if problem]


def checked_position(frame,plan):
    """Quantized rest observation, only for J1-only positive excursions <=1 degree.

    REF sets the stream limits at begin, before this later sample is taken.
    One encoder count at 50:1 is 360/16384/50 degrees. Never alter the
    recorded measurement, any commanded value, or the controller's own flags.
    """
    q=frame.q
    if (frame.flags & 1 and
            all(point[1:]==(-75.,180.,0.,0.,0.) and 0<=point[0]<=1. for point in plan.positions)):
        anchor=list(q)
        if frame.flags & (1 << 10) and q[1]==-74.9996:
            anchor[1]=-75.
        if frame.flags & (1 << 11) and q[2] in (179.9996,180.0004):
            anchor[2]=180.
        return tuple(anchor)
    return q


def confirm_limit_sample(unit,frame,plan):
    """One-count excursions on held joints require fresh in-bounds feedback.
    No target or heartbeat is sent while verifying. The original sample is retained.
    """
    if in_range(frame.q):
        return frame
    started=unit.clock()
    initial=frame
    for _ in range(5):
        if not (frame.flags&1 and frame.flags&0xc00==0xc00 and
                frame.q[1] in (-75.0004,-75.,-74.9996) and
                frame.q[2] in (179.9996,180.,180.0004) and
                all(q[1:]==(-75.,180.,0.,0.,0.) and 0<=q[0]<=1 for q in plan.positions)):
            raise RefError("原始反馈越限")
        if not hasattr(unit,"edge_observations"):
            unit.edge_observations=[]
        unit.edge_observations.append(frame)
        unit.sleep(.005)
        new=unit.snapshot()
        unit.fresh(new)
        new.validate(running=bool(initial.state),motion=True)
        if (not 0 < ((new.tick-frame.tick)&0xffffffff) < 45000 or
                new.seq!=initial.seq or unit.clock()-started>=.045 or
                delta_deg(initial.q,new.q)>.075):
            raise RefError("未能在限时内复核静止轴")
        if in_range(new.q):
            return new
        frame=new
    raise RefError("静止轴持续越限")


def preflight(unit, plan, previous=None):
    if not unit.verified or not unit.writable or unit.power()!=0:
        raise RefError("主控未核验、只读或休眠")
    for _ in range(3):
        unit.sleep(.01)
        s = unit.snapshot()
        unit.fresh(s)
        try:
            s.validate(previous,motion=True)
        except ValueError as exc:
            raise RefError(str(exc)) from exc
        s = confirm_limit_sample(unit,s,plan)
        q = checked_position(s,plan)
        problems = idle_errors(s,unit.rtt_ms,plan=plan)
        if problems:
            raise RefError("，".join(problems))
        if previous and delta_deg(previous.q,s.q)>.05:
            raise RefError("起点尚未稳定")
        validate_points(plan.times,plan.positions,q,START_TOL,VMAX,AMAX)
        previous = s
    return s


def run(unit, plan, acknowledge, *, before_step=None):
    """每次发送后必须收到对应反馈的确认。取消、超时和异常都进入受控结束。"""
    if unit.attempted:
        raise RefError("一次性会话已使用")
    plan = Plan.from_dict(plan.as_dict())
    before = unit.counters()
    initial = preflight(unit,plan)
    acknowledge(0,0.,initial,plan.positions[0])
    target = plan.positions[-1]
    final = None
    count = stable = 0
    maximum_gap = 0.
    maximum_rtt = 0.
    max_error = 0.
    try:
        def precheck():
            checked = preflight(unit,plan,initial)
            if before_step is not None:
                before_step()
            return checked
        prev = unit.begin(precheck)
        prev = confirm_limit_sample(unit,prev,plan)
        validate_points(plan.times,plan.positions,checked_position(prev,plan),START_TOL,VMAX,AMAX)
        started = last = unit.clock()
        while True:
            now = unit.clock()
            gap = now-last
            elapsed = now-started
            maximum_gap = max(maximum_gap,gap)
            if gap >= MAX_GAP or gap<0 or unit.rtt_ms>=MAX_GAP*1000:
                raise RefError("控制周期中断，禁止补发")
            if elapsed > plan.times[-1]+plan.settle:
                raise GoalTimeout("未在时限内稳定到位")
            q = plan.at(elapsed)
            if before_step is not None:
                before_step()
            last = now
            s = unit.step(prev,q)
            count += 1
            maximum_rtt = max(maximum_rtt,unit.rtt_ms)
            max_error = max(max_error,delta_deg(s.q,q))
            if not within(q,s.q,plan.path):
                raise RefError("跟踪误差过大")
            s=confirm_limit_sample(unit,s,plan)
            if not in_range(s.q) or not within(q,s.q,plan.path):
                raise RefError("实测位置超限或跟踪误差过大")
            if not 0 < ((s.tick-prev.tick)&0xffffffff) < MAX_GAP*1e6:
                raise RefError("主控时间不连续")
            prev = s
            acknowledge(count,elapsed,s,q)
            if unit.clock()-last>=MAX_GAP:
                raise RefError("上位机未及时确认，停止发送")
            if elapsed >= plan.times[-1]:
                stable = stable+1 if arrived(s) and within(target,s.q,plan.goal) else 0
                if stable >= 3:
                    break
            unit.sleep(max(0.,PERIOD-(unit.clock()-now)))
    finally:
        # 触发包已发送但 ACK 丢失时，依然要尝试一次受控停止，不重试运动。
        final = unit.end()
    if final is not None:
        final=confirm_limit_sample(unit,final,plan)
    if final is None or not in_range(final.q) or not arrived(final) or not within(target,final.q,plan.goal):
        raise GoalTimeout("退出流式后位置未保持")
    if unit.clock()-started > plan.times[-1]+plan.settle:
        raise GoalTimeout("最终停稳确认超时")
    if unit.counters()!=before:
        raise RefError("看门狗或软限位计数发生变化")
    return dict(commands=count,final_deg=final.q,peak_error_deg=round(max_error,5),
                max_gap_ms=round(maximum_gap*1000,3),max_rtt_ms=round(maximum_rtt,3),
                watchdog_ms=WATCHDOG_MS,stream_idle=final.state==0)
