"""幽灵臂显示状态机（纯逻辑，不依赖串口和渲染）。

输入两类互相独立的数据：
* 手动目标：操作者在界面上设定、尚未发送的关节目标；
* 任务规划：``link.PlanState``（IK 规划、每段 MoveJ 目标、到位/失败）。

输出每一帧幽灵臂应显示的关节角、样式和标注。实测关节角只用作动画起点和“已到位”
判断，绝不会被写成幽灵臂的目标，也不会反过来影响实际臂的显示。

时序保证：每段动画时长 ≤ ``MAX_SEGMENT_S``（0.35 s），而 ``grasp_hooks`` 在发布 MoveJ
目标后等待 ``PREVIEW_LEAD_S``（0.45 s）才真正发送指令，所以幽灵臂一定先于实体机械臂
到达该段目标姿态。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np


SPEED_DEG_S = 240.0          # 预演动画的等效关节速度（同步插值，最大轴按此速度）
MIN_SEGMENT_S = 0.2
MAX_SEGMENT_S = 0.35   # 2026-10-15 由 0.8 缩短：每段 MoveJ 前的等待随之缩短
DWELL_S = 0.6                # 整段预演中每个路点停留时间
FAILED_HOLD_S = 3.0          # 失败目标以红色显示的时间，之后清除
DONE_HOLD_S = 60.0           # 只读预览的结果保留时间
ARRIVED_EPS_DEG = 0.5
MANUAL_EPS_DEG = 0.3
MANUAL_LABEL = "手动目标（未发送）"


@dataclass(frozen=True)
class GhostView:
    joints: Optional[tuple]
    visible: bool
    style: str                     # manual / preview / executing / failed
    label: str
    path: tuple                    # 规划路径路点（关节角）
    target_center_mm: Optional[tuple]
    target_color: Optional[str]


def _ease(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3.0 - 2.0 * t)


def segment_duration(start, goal):
    delta = float(np.max(np.abs(np.asarray(goal, float) - np.asarray(start, float))))
    return min(MAX_SEGMENT_S, max(MIN_SEGMENT_S, delta / SPEED_DEG_S))


class GhostController:
    def __init__(self):
        self.manual = None
        self.manual_label = MANUAL_LABEL
        self.plan_seq = None
        self.plan = None
        self._display = None          # 当前显示的幽灵关节角
        self._segments = []           # [(起点, 终点, 开始时刻, 时长, 标签)]
        self._plan_started = 0.0

    # ---------------------------------------------------------------- 输入
    def set_manual(self, target, label=None):
        self.manual = None if target is None else np.asarray(target, float)
        self.manual_label = label or MANUAL_LABEL

    def apply_plan(self, plan, actual, now):
        """规划状态变化（seq 改变）时调用。"""
        if plan is None or plan.seq == self.plan_seq:
            return
        self.plan_seq = plan.seq
        previous = self.plan
        self.plan = plan
        if plan.status in ("preview", "executing") and plan.sequence:
            # 新的目标：从当前显示位置（或实测位置）出发预演，不瞬移。
            origin = self._display if self._display is not None else (
                np.asarray(plan.start, float) if plan.start is not None else
                None if actual is None else np.asarray(actual, float))
            if origin is None:
                origin = np.asarray(plan.sequence[0][1], float)
            self._schedule(origin, plan.sequence, now, dwell=plan.status == "preview")
            self._plan_started = now
        elif plan.status == "verified" and previous is not None and previous.sequence:
            pass   # 只换标注与样式，动画继续
        elif plan.status in ("failed", "done", "arrived"):
            self._plan_started = now

    def _schedule(self, origin, sequence, now, dwell):
        self._segments = []
        start, begin = np.asarray(origin, float), now
        for label, joints in sequence:
            goal = np.asarray(joints, float)
            duration = segment_duration(start, goal)
            self._segments.append((start, goal, begin, duration, label))
            begin += duration + (DWELL_S if dwell else 0.0)
            start = goal

    # ---------------------------------------------------------------- 输出
    def _animated(self, now):
        if not self._segments:
            return None, ""
        for start, goal, begin, duration, label in self._segments:
            if now < begin + duration:
                t = 0.0 if now <= begin else (now - begin) / duration
                return start + (goal - start) * _ease(t), label
            if now < begin + duration + DWELL_S and self.plan is not None and \
                    self.plan.status in ("preview", "verified"):
                return goal, label
        start, goal, begin, duration, label = self._segments[-1]
        return goal, label

    def step(self, now, actual) -> GhostView:
        plan = self.plan
        active = plan is not None and plan.status != "cleared"
        if active and plan.status == "failed" and now - self._plan_started > FAILED_HOLD_S:
            active = False
        if active and plan.status == "done" and now - self._plan_started > DONE_HOLD_S:
            active = False
        if active:
            joints, label = self._animated(now)
            if joints is None:
                joints = None if not plan.sequence else np.asarray(plan.sequence[-1][1], float)
            style = {"preview": "preview", "verified": "preview", "done": "preview",
                     "executing": "executing", "arrived": "executing",
                     "failed": "failed"}[plan.status]
            prefix = {"preview": "规划预演", "verified": "规划预演·已校验",
                      "done": "预览结果（未执行）", "executing": "下一目标",
                      "arrived": "已到位", "failed": "失败"}[plan.status]
            visible = joints is not None
            if plan.status == "arrived" and actual is not None and joints is not None and \
                    np.max(np.abs(np.asarray(actual) - joints)) < ARRIVED_EPS_DEG:
                visible = False   # 实体已与目标重合，不再叠一层幽灵
            path = ()
            if plan.sequence:
                origin = plan.start if plan.start is not None else plan.sequence[0][1]
                path = (tuple(origin),) + tuple(tuple(j) for _, j in plan.sequence)
            text = "%s：%s" % (prefix, label or plan.label)
            if plan.status == "failed" and plan.message:
                text = "失败：%s" % plan.message[:60]
            self._display = None if joints is None else np.asarray(joints, float)
            return GhostView(None if joints is None else tuple(float(v) for v in joints),
                             visible, style, text, path, plan.target_center_mm,
                             plan.target_color)
        # 手动目标：与实测不同才显示；同样平滑过渡，不瞬移。没有实测（Dummy 未接）时照样显示，
        # 主动臂跟随不需要真机在线。
        self._segments = []
        if self.manual is None or actual is not None and np.max(
                np.abs(self.manual - np.asarray(actual, float))) <= MANUAL_EPS_DEG:
            self._display = None
            return GhostView(None, False, "manual", "", (), None, None)
        if self._display is None:
            self._display = np.asarray(self.manual if actual is None else actual, float)
        self._display = self._display + (self.manual - self._display) * 0.35
        if np.max(np.abs(self._display - self.manual)) < 0.05:
            self._display = self.manual.copy()
        return GhostView(tuple(float(v) for v in self._display), True, "manual",
                         self.manual_label, (), None, None)
