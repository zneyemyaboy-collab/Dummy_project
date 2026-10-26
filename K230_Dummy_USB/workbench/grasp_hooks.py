"""在工作台中运行 ``auto_grasp`` 时的观测挂钩：阶段、实测关节、规划预演、夹爪。

不改动 ``tools/grasp/auto_grasp.py`` 本身（CLI 照旧使用原版）；只在工作台的任务线程
里临时替换几个模块/类属性，退出时一律恢复。挂钩只**读取并转发**信息，唯一改变
时序的是 ``PREVIEW_LEAD_S``：每段 MoveJ 发送前先发布目标、等待这段时间，让幽灵臂
在实体机械臂起步之前完成该段目标姿态的预演。所有安全检查仍在原函数里执行。

虚实分离：
* ``_joints`` 挂钩 → ``link._publish_angles(..., "task")``：只发布**实测**关节角。
* 规划、MoveJ 目标 → ``link.publish_plan(...)``：只进入规划状态，绝不写进实测姿态。
* 夹爪闭合/松开、原位复查结果 → ``link.note_task_gripper`` / ``note_source_check``：
  只决定 3D 里方块画在哪里（随夹爪、留原位或落到放置点），不回写任何判断。
* 斜向接近视觉闭环（10-19）：板端逐帧事件 → ``on_servo_event`` 挂钩。事件里的关节角是板端
  到位后**实测**的（``_publish_angles``），方块位置是板端由最新一帧算出的**估计**
  （``link.publish_servo``，带数据年龄）；锁定/规划时的方块位置保持不变、单独显示。
  此前闭环期间电脑端整段阻塞在一次板端调用里，3D 的实际臂和方块都停在闭环开始时。
* 板端跟踪（视觉伺服双模式，10-24）：``observe_tracking`` 挂在 ``track_servo.run_board_tracking`` 上，模式 A 的
  跟踪对准段与模式 B 整段共用。逐帧事件 → 实测关节（``q``）、跟踪状态卡（``link.publish_track``）、
  幽灵臂显示板端已下发的目标（``cmd``，领先实测；限频 ``TRACK_GHOST_PERIOD_S``）。只显示，不回写控制。
"""

from __future__ import annotations

import contextlib
import re
import time

import numpy as np


PREVIEW_LEAD_S = 0.45    # 幽灵臂动画最长 0.35 s（见 ghost.MAX_SEGMENT_S），留 0.1 s 余量
TRACK_GHOST_PERIOD_S = 0.2    # 跟踪中幽灵臂（板端已下发目标）最多 5 次/秒，界面不被逐帧事件拖慢
REQUIRED_ATTRIBUTES = ("TaskLogger", "_joints", "make_plan", "validate_collision_path",
                       "GraspRunner", "JOINT_MIN", "JOINT_MAX")
_PULSE_RE = re.compile(r"set_pulse_us\((\d+)\)")


def missing_track_points():
    """视觉伺服双模式依赖的函数（track_servo / servo_modes 改名时任务开始前拒绝）。"""
    from tools.servo import servo_modes, track_servo

    missing = ["track_servo.%s" % name for name in ("run_board_tracking", "describe_event", "session_params",
                                                     "return_to_start") if not hasattr(track_servo, name)]
    missing += ["servo_modes.%s" % name for name in ("run_hold", "TrackSettings", "PAUSE", "RESUME")
                if not hasattr(servo_modes, name)]
    return missing


def missing_hook_points(auto_grasp):
    """auto_grasp 若改名/重构导致挂钩点缺失，工作台应在任务开始前拒绝运行。"""
    missing = [name for name in REQUIRED_ATTRIBUTES if not hasattr(auto_grasp, name)]
    runner = getattr(auto_grasp, "GraspRunner", None)
    for name in ("move", "value", "_verify_source_with_retry", "_plan_servo_approach",
                 "_servo_approach", "on_servo_event", "track_acquire", "direct_grasp"):
        if runner is not None and not hasattr(runner, name):
            missing.append("GraspRunner.%s" % name)
    return missing


@contextlib.contextmanager
def _patched(owner, name, value):
    original = getattr(owner, name)
    setattr(owner, name, value)
    try:
        yield original
    finally:
        setattr(owner, name, original)


def _motion_patches(link, auto_grasp, lead_s):
    """实测关节、MoveJ 预演、夹爪脉宽三个挂钩：抓取与保持距离追踪共用。返回 [(对象, 属性名, 替换值)]。"""
    original_joints = auto_grasp._joints
    original_move = auto_grasp.GraspRunner.move
    original_value = auto_grasp.GraspRunner.value

    def observed_joints(serial_port, *args, **kwargs):
        values = original_joints(serial_port, *args, **kwargs)
        link._publish_angles(tuple(float(v) for v in values), "task")
        return values

    def observed_move(runner, goal, speed, label, **kwargs):
        target = np.asarray(goal, float)
        valid = (target.shape == (6,) and np.isfinite(target).all() and
                 not np.any(target < auto_grasp.JOINT_MIN) and
                 not np.any(target > auto_grasp.JOINT_MAX))
        if valid:
            start = auto_grasp._joints(runner.port)   # 已挂钩：同时刷新实测姿态
            link.publish_plan("executing", label, start=start,
                              sequence=((label, target),))
            time.sleep(lead_s)   # 幽灵臂先完成该段预演，实体机械臂随后起步
        try:
            result = original_move(runner, goal, speed, label, **kwargs)
        except BaseException as error:
            link.update_plan("failed", label=label, message=str(error))
            raise
        link.update_plan("arrived", label=label)
        return result

    def observed_value(runner, expression, timeout=20):
        result = original_value(runner, expression, timeout)
        if _PULSE_RE.search(str(expression)) and isinstance(result, dict):
            pulse = result.get("last_cli_pulse_us")
            if isinstance(pulse, int):
                link.set_gripper_pulse(pulse)
                if result.get("pwm_active"):
                    link.note_task_gripper(pulse)   # 只影响 3D 方块显示
        return result

    return [(auto_grasp, "_joints", observed_joints), (auto_grasp.GraspRunner, "move", observed_move),
            (auto_grasp.GraspRunner, "value", observed_value)]


@contextlib.contextmanager
def observe_grasp(link, auto_grasp, color, on_stage, *, lead_s=PREVIEW_LEAD_S):
    """安装全部挂钩；``with`` 结束（正常或异常）时全部恢复。"""

    class StageLogger(auto_grasp.TaskLogger):
        def stage(self, key):
            super().stage(key)
            on_stage(key)

        def debug_exception(self, error):
            # auto_grasp 在进入收尾阶段之前调用它：此刻的阶段才是失败位置。
            link._on_failure()
            super().debug_exception(error)

    original_make_plan = auto_grasp.make_plan
    original_validate = auto_grasp.validate_collision_path
    original_source_check = auto_grasp.GraspRunner._verify_source_with_retry
    original_plan_servo = auto_grasp.GraspRunner._plan_servo_approach
    original_servo = auto_grasp.GraspRunner._servo_approach
    original_servo_event = auto_grasp.GraspRunner.on_servo_event
    servo = {}

    def board_to_base(xy):
        point = servo["board"] @ np.array([xy[0], xy[1], -12.5, 1.0])   # 方块中心：顶面下 12.5 mm
        return tuple(float(v) for v in point[:3])

    def observed_make_plan(target, current):
        targets, plan = original_make_plan(target, current)
        try:
            sequence = (("接近悬停位", plan["pregrasp"]["joints_deg"]),
                        ("下降到抓取位", plan["descent"][-1]["joints_deg"]),
                        ("抓取后抬升", plan["lift"]["joints_deg"]))
            center = targets.get("physical_base_mm", {}).get("cube_center")
            link.publish_plan("preview", "抓取规划（IK 已解，路径待校验）", start=current,
                              sequence=sequence, target_center_mm=center,
                              target_color=target.get("color", color))
        except Exception as error:  # 预演失败不影响抓取本身
            link.logs.add("[SYSTEM] ⚠ 规划预演数据无法解析：%s" % error, "warning")
        return targets, plan

    def observed_validate(plan, targets, current, profile):
        try:
            result = original_validate(plan, targets, current, profile)
        except BaseException as error:
            link.update_plan("failed", message="路径校验未通过：%s" % error)
            raise
        link.update_plan("verified", label="抓取规划（路径已校验）")
        return result

    def observed_source_check(runner, color, expected_xy, view):
        result = original_source_check(runner, color, expected_xy, view)
        if isinstance(result, dict):
            link.note_source_check(result.get("state"))
        return result

    def observed_plan_servo(runner, fit, current, profile, board, obstacles):
        plan = original_plan_servo(runner, fit, current, profile, board, obstacles)
        servo.update(board=np.asarray(board, float), xy=np.asarray(fit["board_top_center_mm"][:2], float),
                     steps=len(plan["steps"]))
        return plan

    def observed_servo(runner, color_name, servo_plan, result):
        planned = board_to_base(servo["xy"]) if "board" in servo else None
        link.start_servo(steps=len(servo_plan["params"]["q"]), color=color_name, planned_center_mm=planned)
        try:
            joints = original_servo(runner, color_name, servo_plan, result)
        except BaseException as error:
            summary = runner.servo_attempts[-1] if getattr(runner, "servo_attempts", None) else {}
            link.finish_servo(summary.get("status") or "stopped", str(error))
            raise
        link.finish_servo("converged", "夹取位收敛，等待闭合前新鲜度检查")
        return joints

    def observed_servo_event(runner, event, text):
        try:
            joints = event.get("q")
            if joints is not None:
                link._publish_angles(tuple(float(v) for v in joints), "task")   # 板端到位后实测
            estimate = None
            if event.get("d") is not None and "board" in servo:
                estimate = board_to_base(servo["xy"] + np.asarray(event["d"], float))
            link.publish_servo(event, text, estimate_center_mm=estimate)
        except Exception as error:      # 显示失败不影响闭环
            link.logs.add("[SYSTEM] ⚠ 闭环事件无法显示：%s" % error, "warning")
        return original_servo_event(runner, event, text)

    with contextlib.ExitStack() as stack:
        stack.enter_context(_patched(auto_grasp, "TaskLogger", StageLogger))
        for owner, name, value in _motion_patches(link, auto_grasp, lead_s):
            stack.enter_context(_patched(owner, name, value))
        stack.enter_context(_patched(auto_grasp, "make_plan", observed_make_plan))
        stack.enter_context(_patched(auto_grasp, "validate_collision_path", observed_validate))
        stack.enter_context(_patched(auto_grasp.GraspRunner, "_verify_source_with_retry",
                                     observed_source_check))
        stack.enter_context(_patched(auto_grasp.GraspRunner, "_plan_servo_approach", observed_plan_servo))
        stack.enter_context(_patched(auto_grasp.GraspRunner, "_servo_approach", observed_servo))
        stack.enter_context(_patched(auto_grasp.GraspRunner, "on_servo_event", observed_servo_event))
        yield


@contextlib.contextmanager
def observe_tracking(link, mode, color, settings, *, motion=False, lead_s=PREVIEW_LEAD_S,
                     ghost_period_s=TRACK_GHOST_PERIOD_S):
    """板端跟踪挂钩（两种模式共用）。motion=True 时同时装实测关节 / MoveJ 预演 / 夹爪挂钩（模式 B 用；
    模式 A 由 observe_grasp 装，不能装两次）。"""
    from tools.grasp import auto_grasp
    from tools.servo import track_servo

    original_run = track_servo.run_board_tracking
    last_ghost = [0.0]

    def observed_run(port, p, color_name, speed, *, on_event=None, emit=print):
        link.start_track(mode, color_name, settings.to_dict() if hasattr(settings, "to_dict") else settings)

        def event(ev):
            try:
                joints = ev.get("q")
                if joints is not None:
                    link._publish_angles(tuple(float(v) for v in joints), "task")   # 板端实测
                link.publish_track(ev, track_servo.describe_event(ev))
                now = time.monotonic()
                command = ev.get("cmd")
                if command is not None and joints is not None and now - last_ghost[0] >= ghost_period_s:
                    last_ghost[0] = now
                    link.publish_plan("executing", "板端跟踪目标", start=tuple(joints),
                                      sequence=(("板端跟踪目标（领先实测）", tuple(command)),))
            except Exception as error:      # 显示失败不影响闭环
                link.logs.add("[SYSTEM] ⚠ 跟踪事件无法显示：%s" % error, "warning")
            if on_event is not None:
                on_event(ev)

        try:
            result = original_run(port, p, color_name, speed, on_event=event, emit=emit)
        except BaseException as error:
            link.finish_track("stopped" if isinstance(error, KeyboardInterrupt) else "error", str(error))
            raise
        status = result.get("status")
        reason = track_servo.describe_event({"s": "HOLD", "why": result.get("why"), "v": result.get("why_value")})
        link.finish_track(status, reason, {k: result.get(k) for k in (
            "status", "hz", "centered_ms", "locked_ms", "elapsed_ms", "final_err_px", "final_err_mm",
            "standoff_mm", "limits", "misses", "max_lead_deg")})
        link.clear_plan()
        return result

    with contextlib.ExitStack() as stack:
        if motion:
            for owner, name, value in _motion_patches(link, auto_grasp, lead_s):
                stack.enter_context(_patched(owner, name, value))
        stack.enter_context(_patched(track_servo, "run_board_tracking", observed_run))
        yield
