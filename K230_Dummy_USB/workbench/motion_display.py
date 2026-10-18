"""实际臂显示用的关节角插值（只在渲染端，不增加任何串口读取）。

关节读数是离散到达的（遥测约 4 Hz，抓取任务里每次 MoveJ 轮询约 3～5 Hz）。以前
用指数平滑追最新读数：每来一个点先快后慢地“扑”过去，60 fps 也看着一顿一顿。

这里把显示时间放在“最新读数之前一个采样间隔”，在相邻两次**实测**之间线性插值：
* 永不外推：显示角始终位于两次已收到的实测值之间，不会超前到还没测到的位置；
* 读数长时间中断（任务按阶段读取，常有几秒不读）后再来的新点，只在最后
  ``SEGMENT_MAX_S`` 内过渡，之前保持旧姿态，不会把几秒的停顿摊成慢速漂移；
* 代价是显示比最新实测晚一个采样间隔（约 0.2～0.4 s）。
"""

from __future__ import annotations

from collections import deque

import numpy as np

SEGMENT_MAX_S = 0.6       # 一段过渡最长时间；更长的读数间隔视为“先停着、最后才动”
MIN_DELAY_S = 0.05
MAX_DELAY_S = 0.6
HISTORY = 12


class MotionInterpolator:
    def __init__(self):
        self.samples = deque(maxlen=HISTORY)    # (到达时刻 s, 关节角 ndarray)

    def add(self, t, joints):
        values = np.asarray(joints, float)
        if values.shape != (6,) or not np.isfinite(values).all():
            return
        if self.samples and t <= self.samples[-1][0]:
            t = self.samples[-1][0] + 1e-6
        self.samples.append((float(t), values))

    def delay(self):
        """渲染延迟 = 近期典型采样间隔（中位数），夹在 [MIN_DELAY_S, MAX_DELAY_S]。"""
        if len(self.samples) < 2:
            return MIN_DELAY_S
        times = np.asarray([t for t, _ in self.samples])
        gaps = np.diff(times)
        gaps = gaps[gaps < SEGMENT_MAX_S] if np.any(gaps < SEGMENT_MAX_S) else gaps
        return float(np.clip(np.median(gaps), MIN_DELAY_S, MAX_DELAY_S))

    def at(self, now):
        """``now`` 时刻应显示的关节角；没有样本时返回 None。"""
        if not self.samples:
            return None
        render = now - self.delay()
        samples = self.samples
        if render >= samples[-1][0] or len(samples) == 1:
            return samples[-1][1].copy()
        if render <= samples[0][0]:
            return samples[0][1].copy()
        for (t0, q0), (t1, q1) in zip(samples, list(samples)[1:]):
            if t0 <= render <= t1:
                start = max(t0, t1 - SEGMENT_MAX_S)
                if render <= start:
                    return q0.copy()
                fraction = (render - start) / (t1 - start)
                return q0 + (q1 - q0) * fraction
        return samples[-1][1].copy()

    def settled(self, now):
        """显示角已经到达最新实测（之后不再变化，可以降低刷新频率）。"""
        return not self.samples or now - self.delay() >= self.samples[-1][0]
