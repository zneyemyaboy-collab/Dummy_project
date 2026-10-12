"""显式启动的分段退避执行器；导入不动作，不改夹爪、不自动失能。

使用已存在的Dummy底层MoveJ安全接口，自己监督小段路径。重型IK在电脑
完成；K230只复查路径、发送目标和读取真实反馈。
"""

import time

try:
    from retreat_safety import joints, check_pose, validate_path, board_transform, vector, segment_sampling_margin
except ImportError:
    from .retreat_safety import joints, check_pose, validate_path, board_transform, vector, segment_sampling_margin


CONFIRM_TOKEN = "I_UNDERSTAND_GUARDED_RETREAT"
FEEDBACK_TOLERANCE_DEG = 0.2
HELD_AXIS_TOLERANCE_DEG = 0.25
START_TOLERANCE_DEG = 0.15
NO_PROGRESS_MS = 1400
SEGMENT_TIMEOUT_MS = 4000
TOTAL_TIMEOUT_MS = 180000


def _ticks_ms():
    if hasattr(time, "ticks_ms"):
        return time.ticks_ms()
    return int(time.monotonic() * 1000)


def _diff(a, b):
    return time.ticks_diff(a, b) if hasattr(time, "ticks_diff") else a - b


def _sleep_ms(delay):
    if hasattr(time, "sleep_ms"):
        time.sleep_ms(delay)
    else:
        time.sleep(delay / 1000.)


def _offline_active():
    import os
    names = os.listdir("/sdcard")
    return any(name in names for name in
               ("offline_motion_test.enable", "offline_motion_test.running"))


def execute(plan, confirm=None, controller=None, hold_state=None,
            clock=None, sleep_ms=None, offline_active=None):
    """只执行抬升阶段；返回明确状态，不把ACK当到位。

    hold_state必须为调用端当前确认的HOLD_CURRENT_ALL_AXES；不负责使能电机。
    用户确认、实测包络或工作空间任一缺失，均在运动授权前拒绝。
    """
    if confirm != CONFIRM_TOKEN:
        raise ValueError("未确认自动退避")
    if hold_state != "HOLD_CURRENT_ALL_AXES":
        raise ValueError("当前不是已确认的全轴位置保持，不能自动使能或退避")
    clock, sleep_ms = clock or _ticks_ms, sleep_ms or _sleep_ms
    checks = validate_path(plan, cooperate=lambda: sleep_ms(1))
    if checks["safe"] is not True:
        raise ValueError("退避安全门未通过：" + ",".join(checks["reasons"]))
    speed, acceleration = vector(
        [plan.get("speed_deg_s"), plan.get("acceleration_percent")], 2, "速度/加速度")
    if not 0. < speed <= 1. or not 1. <= acceleration <= 3.:
        raise ValueError("退避速度/加速度超出低速上限")
    if controller is None:
        import dummy_controller
        controller = dummy_controller.get_controller()
    if controller.state != "READY":
        raise ValueError("Dummy未就绪")
    if (offline_active or _offline_active)():
        raise ValueError("脱机程序仍启用或正在运行，禁止退避")
    authorization = controller.authorization_status(log=False)
    if authorization.get("motion_armed") or authorization.get("maintenance_armed"):
        raise ValueError("其他操作的授权仍在，禁止重叠执行")
    robot = controller.robot_api()
    reference = joints(plan["start_joints_deg"])
    matrix = board_transform(plan["T_base_board"])
    profile = plan["collision_profile"]
    feedback = None
    result = {"state": "PRECHECK", "completed_segments": 0,
              "hold_requested": False, "hold_command_accepted": False,
              "gripper_commands_sent": False, "motor_enable_changes_sent": False,
              "automatic_resting_sent": False, "phase": "LIFT_CLEARANCE"}
    armed = False
    try:
        first = joints(robot.joint_angles(True, 60))
        sleep_ms(200)
        feedback = joints(robot.joint_angles(True, 60))
        if max(abs(first[i] - feedback[i]) for i in range(6)) > 0.1:
            raise ValueError("起点不稳定，未下发运动")
        if max(abs(feedback[i] - reference[i]) for i in range(6)) > START_TOLERANCE_DEG:
            raise ValueError("实时姿态与离线起点不符，需要重新规划")
        if not check_pose(feedback, matrix, profile)["safe"]:
            raise ValueError("实时起点的板面/方块净空不足")
        controller.arm_motion("I_UNDERSTAND_MOTION", 300)
        armed = True
        # 以下是void接口；正常None返回不是失败。
        robot.set_joint_speed(speed)
        robot.set_joint_acc(acceleration)
        started = clock()
        result["state"] = "RUNNING"
        for waypoint in plan["waypoints"]:
            target = joints(waypoint)
            if (offline_active or _offline_active)():
                raise RuntimeError("offline_became_active")
            # 对实际起点到目标的段内扫掠重新检查；漂移后不能照旧路径继续走。
            if any(abs(feedback[i] - reference[i]) > HELD_AXIS_TOLERANCE_DEG for i in (1, 3, 5)):
                raise RuntimeError("held_axis_drift_before_segment")
            # 将检查起点的固定轴替换为实测值会掩盖漂移；用全六轴采样直接检查实际段。
            delta = max(abs(target[i] - feedback[i]) for i in range(6))
            if delta > 0.5 + FEEDBACK_TOLERANCE_DEG:
                raise RuntimeError("actual_segment_too_large")
            samples = max(1, int(delta / 0.05) + 1)
            sampling_margin = segment_sampling_margin(feedback, target, profile, samples)
            for n in range(samples + 1):
                actual_q = [feedback[i] + (target[i] - feedback[i]) * n / samples for i in range(6)]
                if not check_pose(actual_q, matrix, profile, sampling_margin)["safe"]:
                    raise RuntimeError("actual_swept_path_blocked")
            segment_started = clock()
            progress_at, best, stable = segment_started, float("inf"), 0
            previous_feedback = None
            if robot.move_j(*target) is not True:
                raise RuntimeError("segment_target_rejected")
            while True:
                sleep_ms(100)
                feedback = joints(robot.joint_angles(True, 60))
                now = clock()
                if controller.state != "READY":
                    raise RuntimeError("controller_not_ready")
                if (offline_active or _offline_active)():
                    raise RuntimeError("offline_became_active")
                if _diff(now, started) >= TOTAL_TIMEOUT_MS:
                    raise RuntimeError("path_timeout")
                if any(abs(feedback[i] - reference[i]) > HELD_AXIS_TOLERANCE_DEG for i in (1, 3, 5)):
                    raise RuntimeError("held_axis_drift_J2_J4_J6")
                if not check_pose(feedback, matrix, profile)["safe"]:
                    raise RuntimeError("feedback_collision_margin_exceeded")
                error = max(abs(feedback[i] - target[i]) for i in range(6))
                if error <= FEEDBACK_TOLERANCE_DEG:
                    # Camera/USB activity can make three confirmation reads
                    # span more than the nominal segment timeout.  Once the
                    # real joints are inside the strict band this is settling,
                    # not a stalled segment.
                    progress_at = now
                    settled = (previous_feedback is not None and
                               max(abs(feedback[i] - previous_feedback[i]) for i in range(6)) <= 0.05)
                    stable = stable + 1 if settled else 1
                    if stable >= 3:
                        break
                else:
                    stable = 0
                previous_feedback = list(feedback)
                if error <= best - 0.03:
                    progress_at, best = now, error
                if (error > FEEDBACK_TOLERANCE_DEG and
                        _diff(now, segment_started) >= SEGMENT_TIMEOUT_MS):
                    raise RuntimeError("segment_timeout")
                if _diff(now, progress_at) >= NO_PROGRESS_MS:
                    raise RuntimeError("segment_no_progress")
            result["completed_segments"] += 1
        result["state"] = "COMPLETE_LIFT_ONLY"
        result["achieved_joints_deg"] = feedback
    except BaseException as exc:
        result["state"] = "FAILED_HOLD_REQUESTED" if armed else "PRECHECK_BLOCKED"
        result["reason"] = str(exc)
        if armed:
            result["hold_requested"] = True
            try:
                # 停止追逐未完成目标；保留电机支撑，不失能，不回旧姿态。
                feedback = joints(robot.joint_angles(True, 60))
                result["hold_joints_deg"] = feedback
                result["hold_command_accepted"] = robot.move_j(*feedback) is True
            except Exception as hold_exc:
                result["hold_error"] = str(hold_exc)
    finally:
        if armed:
            controller.disarm()
        result["authorization_after"] = controller.authorization_status(log=False)
    return result
