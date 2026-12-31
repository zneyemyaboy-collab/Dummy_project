"""K230 可逆降频与 REF 低功耗确认。导入不访问硬件，不执行运动。"""

import time


def verify_parked(robot_id, expected_id, age_us, joints, goal, flags, fault, state,
                  reply_age_ms, opened, free, supported):
    """失能前最后一次本地检查。托架验收状态独立于到位标志与夹爪脉宽。"""
    if supported is not True:
        raise RuntimeError("Resting support not verified")
    if (robot_id != expected_id or not 0 < age_us < 1500000 or
            flags != (1 | 63 << 9) or fault or state or not 0 <= reply_age_ms < 25 or
            opened is not True or free is not True or len(joints) != 6 or len(goal) != 6 or
            not all(abs(x-y) <= .5 for x, y in zip(joints, goal))):
        raise RuntimeError("Resting interlock rejected motor disable")


class ClockProfiles:
    """在同一块 K230 的解释器中保留原频率档及调速器，供手动唤醒恢复。"""

    def __init__(self, pm):
        self.pm = pm
        self.saved = []
        self.low = False

    def _plan(self):
        plan = []
        for domain in (self.pm.kpu, self.pm.cpu):
            levels = domain.list_profiles()
            if not levels or any(not row or row[0] <= 0 for row in levels):
                raise RuntimeError("PM frequency table unavailable")
            old = domain.get_profile()
            if type(old) is not int or not 0 <= old < len(levels):
                raise RuntimeError("PM profile unknown")
            # 固件的档号未必按频率排序，只选择该板上实际列出的档。
            low = min(range(len(levels)), key=lambda i: levels[i][0])
            plan.append((domain, old, domain.get_governor(), low, levels[low][0]))
        return plan

    def enter(self, camera_closed):
        if camera_closed is not True or self.saved:
            raise RuntimeError("camera still active or clocks already changed")
        plan = self._plan()
        try:
            for domain, old, governor, low, hz in plan:
                self.saved.append((domain, old, governor, low, hz))
                domain.set_governor(self.pm.PM_GOVERNOR_MANUAL)
                domain.set_profile(low)
                if (domain.get_governor() != self.pm.PM_GOVERNOR_MANUAL or
                        domain.get_profile() != low or domain.get_freq() != hz):
                    raise RuntimeError("PM downclock not confirmed")
            self.low = True
            return True
        except Exception:
            self.restore()
            raise

    def restore(self):
        # 若恢复部分失败，保留待恢复的原始值。绝不猜测频率，更不使能电机。
        self.low = False
        while self.saved:
            domain, old, governor, low, hz = self.saved[-1]
            domain.set_governor(self.pm.PM_GOVERNOR_MANUAL)
            domain.set_profile(old)
            if domain.get_profile() != old:
                raise RuntimeError("PM restore not confirmed")
            domain.set_governor(governor)
            if domain.get_governor() != governor:
                raise RuntimeError("PM governor not restored")
            self.saved.pop()
        return True

    def confirmed(self):
        return self.low and len(self.saved) == 2 and all(
            d.get_profile() == low and d.get_freq() == hz and
            d.get_governor() == self.pm.PM_GOVERNOR_MANUAL
            for d, old, governor, low, hz in self.saved)


def main_power(robot, asleep, wait_ms=None):
    """仅切换已失能 REF 的空闲策略。命令只写一次，之后只查状态。"""
    if globals().get("__package__"):
        from .dummy_interface import EP_STANDBY_POWER, POWER_PROFILES, RISK_READ
    else:
        from dummy_interface import EP_STANDBY_POWER, POWER_PROFILES, RISK_READ
    if type(asleep) is not bool or robot.protocol.profile not in POWER_PROFILES:
        raise RuntimeError("standby firmware required")
    delay = wait_ms if wait_ms is not None else getattr(time, "sleep_ms", lambda ms: time.sleep(ms / 1000))

    def exchange():
        request = bytes([int(asleep)])
        for attempt in range(26):
            reply = robot.protocol.call(EP_STANDBY_POWER, request if not attempt else b"", 1)
            if reply == request:
                return True
            if reply != b"\x02":
                raise RuntimeError("REF power command rejected")
            delay(20)
        raise RuntimeError("REF power acknowledgement missing")

    return robot._run(RISK_READ, "STANDBY_POWER", exchange)


_profiles = None


def set_low_power(asleep, camera_closed):
    """部署在每块 K230 上的板端入口。冷启动丢失快照时不得报告恢复成功。"""
    global _profiles
    from mpp import pm
    if type(asleep) is not bool or camera_closed is not True:
        raise RuntimeError("expected closed camera")
    if asleep:
        if _profiles is not None:
            raise RuntimeError("power transition already active")
        _profiles = ClockProfiles(pm)
        try:
            return _profiles.enter(camera_closed)
        except Exception:
            if not _profiles.saved:
                _profiles = None
            raise
    if _profiles is None:
        raise RuntimeError("no saved clock profiles")
    _profiles.restore()
    _profiles = None
    return True
