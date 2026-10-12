"""安全的指针定点旋转辅助工具。

导入本模块不会运动。每次 ``move`` 只发送一个经过幅度限制的 MoveL，
仍需先通过 ``dummy_controller.arm_motion`` 解锁，并额外提供本模块口令。
"""

import math
import time

import dummy_controller as dc
from dummy_kinematics import forward_kinematics, plan_pivot, tool_point


CONFIRM_TOKEN = "I_UNDERSTAND_PIVOT"
MAX_TILT_DEG = 15.0
MAX_TCP_TRAVEL_MM = 45.0
MAX_JOINT_TRACKING_ERROR_DEG = 0.5
_session = None


def _sleep_ms(value):
    if hasattr(time, "sleep_ms"):
        time.sleep_ms(value)
    else:
        time.sleep(value / 1000.0)


def _ticks_ms():
    if hasattr(time, "ticks_ms"):
        return time.ticks_ms()
    if hasattr(time, "monotonic"):
        return int(time.monotonic() * 1000)
    return int(time.time() * 1000)


def _ticks_diff(newer, older):
    if hasattr(time, "ticks_diff"):
        return time.ticks_diff(newer, older)
    return newer - older


def _offset(offset_tool_mm):
    if len(offset_tool_mm) != 3:
        raise ValueError("offset_tool_mm 必须为 (x,y,z) 三个毫米数值")
    result = [float(value) for value in offset_tool_mm]
    if any(math.isnan(value) or math.isinf(value) for value in result):
        raise ValueError("工具偏移必须是有限数值")
    length = math.sqrt(sum(value * value for value in result))
    if length < 20.0 or length > 250.0:
        raise ValueError("工具偏移长度必须在 20～250 mm 之间")
    return result


def _correction(joint_zero_correction_deg):
    if joint_zero_correction_deg is None:
        return [0.0] * 6
    if len(joint_zero_correction_deg) != 6:
        raise ValueError("关节零位补偿必须包含6项")
    result = [float(value) for value in joint_zero_correction_deg]
    if any(math.isnan(value) or math.isinf(value) for value in result):
        raise ValueError("关节零位补偿必须是有限数值")
    if max(abs(value) for value in result) > 10.0:
        raise ValueError("关节零位补偿单轴不得超过10度")
    return result


def _corrected_fk(joints, correction):
    return forward_kinematics([
        float(joints[index]) + correction[index] for index in range(6)
    ])


def start(offset_tool_mm, joint_zero_correction_deg=None):
    """读取当前关节角并锁定本次枢轴参考点；不会运动。"""

    global _session
    offset = _offset(offset_tool_mm)
    correction = _correction(joint_zero_correction_deg)
    joints = dc.joint_angles(True, 80)
    reference = _corrected_fk(joints, correction)
    pivot = tool_point(reference["position_mm"],
                       reference["rotation_matrix"], offset)
    _session = {
        "offset_tool_mm": offset,
        "joint_zero_correction_deg": correction,
        "start_joints_deg": list(joints),
        "reference": reference,
        "pivot_base_mm": pivot,
    }
    print("[PIVOT][INFO] 会话已建立，仅完成读数，机械臂未运动")
    print("[PIVOT][INFO] 起始关节=%s" % (tuple(joints),))
    print("[PIVOT][INFO] 近似偏移(mm)=%s 枢轴Base(mm)=%s" %
          (offset, [round(value, 3) for value in pivot]))
    print("[PIVOT][INFO] 关节零位补偿(deg)=%s" % correction)
    return status()


def status():
    if _session is None:
        return {"active": False}
    return {
        "active": True,
        "offset_tool_mm": list(_session["offset_tool_mm"]),
        "joint_zero_correction_deg": list(
            _session["joint_zero_correction_deg"]),
        "start_joints_deg": list(_session["start_joints_deg"]),
        "pivot_base_mm": list(_session["pivot_base_mm"]),
    }


def preview(rx_deg, ry_deg, rz_deg=0.0):
    """只打印目标位姿；不会运动。"""

    if _session is None:
        raise RuntimeError("请先调用 pivot_motion.start(offset_tool_mm)")
    rx, ry, rz = float(rx_deg), float(ry_deg), float(rz_deg)
    if max(abs(rx), abs(ry), abs(rz)) > MAX_TILT_DEG:
        raise ValueError("单轴相对旋转不得超过 %.1f 度" % MAX_TILT_DEG)
    if math.sqrt(rx * rx + ry * ry) < 3.0:
        raise ValueError("必须改变工具倾角；不能只绕工具 Z 轴旋转")
    result = plan_pivot(
        _session["reference"], _session["offset_tool_mm"], rx, ry, rz)
    if result["tcp_travel_mm"] > MAX_TCP_TRAVEL_MM:
        raise ValueError("规划 TCP 位移过大：%.2f mm" %
                         result["tcp_travel_mm"])
    print("[PIVOT][PREVIEW] 相对角度=(%.2f, %.2f, %.2f)" %
          (rx, ry, rz))
    print("[PIVOT][PREVIEW] MoveL XYZABC=%s TCP位移=%.2fmm" %
          ([round(value, 4) for value in result["pose_xyzabc"]],
           result["tcp_travel_mm"]))
    return result


def _wait_stable(timeout_s):
    started_ms = _ticks_ms()
    timeout_ms = int(float(timeout_s) * 1000)
    previous = None
    stable = 0
    latest = None
    _sleep_ms(500)
    while _ticks_diff(_ticks_ms(), started_ms) < timeout_ms:
        latest = dc.joint_angles(True, 60)
        if previous is not None:
            delta = max(abs(float(latest[i]) - float(previous[i]))
                        for i in range(6))
            stable = stable + 1 if delta <= 0.12 else 0
            if stable >= 3:
                return latest
        previous = latest
        _sleep_ms(250)
    raise RuntimeError("等待机械臂停止超时；请观察机械臂是否已经停止")


def _wait_target_tolerance(target, latest, timeout_s=12.0):
    """Allow a slowly reporting joint a short, bounded settling window."""

    started_ms = _ticks_ms()
    timeout_ms = int(float(timeout_s) * 1000)
    joints = latest
    while True:
        error = max(abs(float(joints[index]) - target[index])
                    for index in range(6))
        if error <= MAX_JOINT_TRACKING_ERROR_DEG:
            return joints
        if _ticks_diff(_ticks_ms(), started_ms) >= timeout_ms:
            return joints
        _sleep_ms(250)
        joints = dc.joint_angles(True, 60)


def move(rx_deg, ry_deg, rz_deg=0.0, confirm=None,
         speed=3.0, acceleration=10.0, timeout_s=40):
    """低速移动到一个定点旋转姿态；一次调用只执行一个姿态。"""

    if confirm != CONFIRM_TOKEN:
        raise ValueError("确认口令不匹配，未发送运动指令")
    if any(abs(value) > 1e-9 for value in
           _session["joint_zero_correction_deg"]):
        raise RuntimeError(
            "补偿枢轴会话禁止使用固件MoveL；请使用已离线求解的move_j_target")
    result = preview(rx_deg, ry_deg, rz_deg)
    speed = float(speed)
    acceleration = float(acceleration)
    if speed <= 0.0 or speed > 8.0:
        raise ValueError("枢轴标定速度必须在 0～8 度/秒")
    if acceleration < 1.0 or acceleration > 20.0:
        raise ValueError("枢轴标定加速度必须在 1～20%")
    dc.set_joint_speed(speed)
    dc.set_joint_acc(acceleration)
    accepted = dc.move_l(*result["pose_xyzabc"])
    if accepted is False:
        raise RuntimeError("Dummy IK 拒绝目标位姿，机械臂未开始运动")
    joints = _wait_stable(timeout_s)
    actual = _corrected_fk(
        joints, _session["joint_zero_correction_deg"])
    actual_tip = tool_point(
        actual["position_mm"], actual["rotation_matrix"],
        _session["offset_tool_mm"])
    error = math.sqrt(sum(
        (actual_tip[i] - _session["pivot_base_mm"][i]) ** 2
        for i in range(3)))
    print("[PIVOT][OK] 已停止，关节=%s 近似枢轴误差=%.3fmm" %
          (tuple(joints), error))
    if error > 4.0:
        print("[PIVOT][WARN] 偏差较大，停止继续运动；请检查近似工具偏移")
    return {"joints_deg": list(joints), "approx_pivot_error_mm": error,
            "target": result}


def move_j_target(target_joints_deg, confirm=None, speed=3.0,
                  acceleration=10.0, timeout_s=40):
    """执行电脑端已求解的枢轴关节目标，并在 K230 端再次校验。"""

    if _session is None:
        raise RuntimeError("当前没有枢轴会话")
    if confirm != CONFIRM_TOKEN:
        raise ValueError("确认口令不匹配，未发送运动指令")
    if len(target_joints_deg) != 6:
        raise ValueError("目标必须包含 6 个关节角")
    target = [float(value) for value in target_joints_deg]
    if any(math.isnan(value) or math.isinf(value) for value in target):
        raise ValueError("目标关节角必须是有限数值")
    current = dc.joint_angles(True, 80)
    max_delta = max(abs(target[index] - float(current[index]))
                    for index in range(6))
    if max_delta > 10.0:
        raise ValueError("单次枢轴关节变化过大：%.3f 度" % max_delta)
    target_fk = _corrected_fk(
        target, _session["joint_zero_correction_deg"])
    target_tip = tool_point(
        target_fk["position_mm"], target_fk["rotation_matrix"],
        _session["offset_tool_mm"])
    predicted_error = math.sqrt(sum(
        (target_tip[index] - _session["pivot_base_mm"][index]) ** 2
        for index in range(3)))
    if predicted_error > 0.5:
        raise ValueError("目标预测笔尖漂移过大：%.3f mm" % predicted_error)
    speed = float(speed)
    acceleration = float(acceleration)
    if speed <= 0.0 or speed > 8.0:
        raise ValueError("枢轴标定速度必须在 0～8 度/秒")
    if acceleration < 1.0 or acceleration > 20.0:
        raise ValueError("枢轴标定加速度必须在 1～20%")
    print("[PIVOT][PREVIEW] MoveJ=%s 最大关节变化=%.3f度 预测漂移=%.4fmm" %
          ([round(value, 4) for value in target], max_delta,
           predicted_error))
    dc.set_joint_speed(speed)
    dc.set_joint_acc(acceleration)
    accepted = dc.move_j(*target)
    if accepted is False:
        raise RuntimeError("Dummy 拒绝目标关节角，机械臂未开始运动")
    joints = _wait_stable(timeout_s)
    joints = _wait_target_tolerance(target, joints)
    tracking_error = max(abs(float(joints[index]) - target[index])
                         for index in range(6))
    actual = _corrected_fk(
        joints, _session["joint_zero_correction_deg"])
    actual_tip = tool_point(
        actual["position_mm"], actual["rotation_matrix"],
        _session["offset_tool_mm"])
    actual_error = math.sqrt(sum(
        (actual_tip[index] - _session["pivot_base_mm"][index]) ** 2
        for index in range(3)))
    print("[PIVOT][INFO] 已停止，关节=%s 目标误差=%.3f度 近似枢轴误差=%.3fmm" %
          (tuple(joints), tracking_error, actual_error))
    if tracking_error > MAX_JOINT_TRACKING_ERROR_DEG:
        dc.disarm()
        raise RuntimeError(
            "关节未准确到达目标：最大误差 %.3f 度；运动已重新锁定" %
            tracking_error)
    return {
        "joints_deg": list(joints),
        "target_joints_deg": target,
        "predicted_pivot_error_mm": predicted_error,
        "approx_pivot_error_mm": actual_error,
        "max_joint_tracking_error_deg": tracking_error,
    }


def return_start(confirm=None, speed=3.0, acceleration=10.0,
                 timeout_s=40):
    """返回建立会话时的关节姿态。"""

    if _session is None:
        raise RuntimeError("当前没有枢轴会话")
    if confirm != CONFIRM_TOKEN:
        raise ValueError("确认口令不匹配，未发送运动指令")
    dc.set_joint_speed(float(speed))
    dc.set_joint_acc(float(acceleration))
    dc.move_j(*_session["start_joints_deg"])
    joints = _wait_stable(timeout_s)
    print("[PIVOT][OK] 已返回起始姿态")
    return tuple(joints)


def close():
    """清除本地会话；不会运动。"""

    global _session
    _session = None
    print("[PIVOT][INFO] 会话已关闭，机械臂未运动")
    return True
