"""六轴实测状态、轨迹和限位的共用检查，不依赖 ROS 或串口。"""
import ast
import math
from dataclasses import dataclass

NAMES = ('j1','j2','j3','j4','j5','j6')
LIMITS = ((-170.,170.),(-75.,90.),(35.,180.),(-180.,180.),(-120.,120.),(-720.,720.))
REST = (0., -75., 180., 0., 0., 0.)
HOME = (0., 0., 90., 0., 0., 0.)
STALE_MS = 25
# REF 固件 stream::Config。开始时允许从边界内收，不能把中间位直接改成边界目标。
SOFT_MARGIN_DEG = 2.0


def six(values):
    if len(values) != 6 or not all(type(v) in (float, int) and math.isfinite(v) for v in values):
        raise ValueError("六轴数值缺失或非有限")
    return tuple(float(v) for v in values)


def in_range(q):
    return all(lo - 1e-6 <= v <= hi + 1e-6 for v, (lo,hi) in zip(six(q), LIMITS))


def delta_deg(a, b):
    return max(abs(x-y) for x,y in zip(six(a), six(b)))


@dataclass(frozen=True)
class Frame:
    tick: int
    seq: int
    flags: int
    state: int
    fault: int
    age_ms: int
    q: tuple

    @classmethod
    def parse(cls, raw):
        try:
            tick,seq,flags,state,fault,age,q = ast.literal_eval(raw)
            for value, high in zip((tick,seq,flags,state,fault,age),
                                   (0xffffffff,65535,65535,255,255,255)):
                if type(value) is not int or not 0 <= value <= high:
                    raise ValueError
            return cls(tick,seq,flags,state,fault,age,six(q))
        except (TypeError, SyntaxError, ValueError, OverflowError) as exc:
            raise ValueError("状态帧格式无效") from exc

    def validate(self, previous=None, *, running=False, motion=False):
        if self.age_ms >= STALE_MS or self.fault or self.flags & 0x81fc:
            raise ValueError("回包过期、故障、拒绝或钳位")
        if self.state != int(running) or bool(self.flags & 2) != running:
            raise ValueError("主控流式状态不符")
        if motion and not self.flags & 1:
            raise ValueError("整臂尚未使能")
        if previous is not None:
            elapsed = (self.tick - previous.tick) & 0xffffffff
            if not 0 < elapsed < 1000000:
                raise ValueError("主控时钟停滞、回退或快照间隔过长")
            if running and self.seq != (previous.seq + 1) & 65535:
                raise ValueError("指令序列未获确认")


def bounds(start, margin=SOFT_MARGIN_DEG):
    if not in_range(start):
        raise ValueError("实测起点越限，禁止自动修正")
    return [(min(lo + margin, q), max(hi - margin, q))
            for q, (lo,hi) in zip(start,LIMITS)]


def validate_points(times, positions, actual, tolerance, vmax, amax):
    if len(times) != len(positions) or not times or times[0] < 0 or not all(map(math.isfinite,times)):
        raise ValueError("轨迹时间或点数无效")
    if not 0 < tolerance <= 1 or delta_deg(positions[0], actual) > tolerance:
        raise ValueError("轨迹起点偏离实测状态")
    window = bounds(actual)
    last_speed = None
    last_dt = 0.
    for i, q in enumerate(positions):
        if any(not lo-1e-6 <= v <= hi+1e-6 for v,(lo,hi) in zip(six(q),window)):
            raise ValueError("第 %d 点超出本次流式软限位，不改写目标" % i)
        if not i:
            continue
        dt = times[i] - times[i-1]
        if dt <= 0:
            raise ValueError("时间戳必须严格递增")
        vel = [(x-y)/dt for x,y in zip(q, positions[i-1])]
        if max(map(abs,vel)) > vmax+1e-5:
            raise ValueError("相邻轨迹点超速")
        if last_speed is not None and delta_deg(vel,last_speed) > amax*(dt+last_dt)/2+1e-5:
            raise ValueError("轨迹加速度超限")
        last_speed, last_dt = vel, dt


def tolerances(entries, default):
    values = dict.fromkeys(NAMES, default)
    seen = set()
    for t in entries:
        if t.name not in values or t.name in seen or t.velocity != 0 or t.acceleration != 0:
            raise ValueError("关节容差重复、未知或要求未测的速度/加速度")
        seen.add(t.name)
        if not math.isfinite(t.position) or t.position < 0:
            raise ValueError("位置容差无效")
        if t.position:
            values[t.name] = min(default, math.degrees(t.position))
    return tuple(values.values())


def within(target, measured, thresholds):
    return all(abs(x-y) <= t for x,y,t in zip(six(target),six(measured),six(thresholds)))
