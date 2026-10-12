"""手眼标定用的安全点动示教。

本模块不是动力学重力补偿，也不会切换到电流模式、修改电流上限或写入
Dummy 电机 EEPROM。机械臂始终使用原有位置闭环保持姿态；用户通过 Base
坐标系 X/Y/Z 小步点动笔尖，因此无需失能后一直托住机械臂。

导入模块、start()、status() 和 close() 均不会造成机械臂运动。只有 jog()
会发送一次 MoveL，而且仍受 dummy_controller 的运动授权保护。
"""

import math
import time

import dummy_controller as dc
from dummy_kinematics import forward_kinematics


CONFIRM_TOKEN = "I_UNDERSTAND_TEACH_JOG"
JOG_ENABLED = False
JOG_DISABLED_REASON = (
    "真机验证发现 Dummy MoveL 与当前标定坐标约定不一致；"
    "点动已禁用，请使用失能后人工摆位的触点流程")
MIN_STEP_MM = 0.2
MAX_STEP_MM = 10.0
MAX_SESSION_TRAVEL_MM = 600.0
MAX_POSITION_ERROR_MM = 3.0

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


def _finite(value, name):
    value = float(value)
    if math.isnan(value) or math.isinf(value):
        raise ValueError("%s 必须是有限数值" % name)
    return value


def _wait_stable(timeout_s):
    """等待关节读数连续稳定，避免把 ACK 误认为物理动作完成。"""

    started_ms = _ticks_ms()
    timeout_ms = int(_finite(timeout_s, "timeout_s") * 1000)
    previous = None
    stable = 0
    latest = None
    _sleep_ms(350)
    while _ticks_diff(_ticks_ms(), started_ms) < timeout_ms:
        latest = dc.joint_angles(True, 60)
        if previous is not None:
            delta = max(abs(float(latest[i]) - float(previous[i]))
                        for i in range(6))
            stable = stable + 1 if delta <= 0.10 else 0
            if stable >= 3:
                return latest
        previous = latest
        _sleep_ms(220)
    raise RuntimeError("等待机械臂停止超时；请立即观察机械臂状态")


def start():
    """建立示教会话并读取起点；不会运动，也不会改变电机参数。"""

    global _session
    joints = dc.joint_angles(True, 80)
    pose = forward_kinematics(joints)
    _session = {
        "start_joints_deg": list(joints),
        "start_position_mm": list(pose["position_mm"]),
        "last_position_mm": list(pose["position_mm"]),
        "travel_mm": 0.0,
        "jog_count": 0,
    }
    print("[TEACH][INFO] 标定点动会话已建立，机械臂未运动")
    print("[TEACH][INFO] 当前 TCP Base(mm)=%s" %
          ([round(value, 3) for value in pose["position_mm"]],))
    print("[TEACH][INFO] 这是位置闭环小步点动，不是重力补偿；不会修改电流参数")
    return status()


def status():
    """返回当前示教会话状态；不会运动。"""

    if _session is None:
        result = {"active": False, "mode": "position_jog"}
        print("[TEACH][INFO] 标定点动会话未启动")
        return result
    result = {
        "active": True,
        "mode": "position_jog",
        "start_position_mm": list(_session["start_position_mm"]),
        "last_position_mm": list(_session["last_position_mm"]),
        "travel_mm": _session["travel_mm"],
        "jog_count": _session["jog_count"],
    }
    print("[TEACH][INFO] 会话有效 | 点动=%d | 累计位移=%.1fmm | TCP=%s" %
          (result["jog_count"], result["travel_mm"],
           [round(value, 3) for value in result["last_position_mm"]]))
    return result


def jog(direction, distance_mm=1.0, confirm=None,
        speed=2.0, acceleration=8.0, timeout_s=30.0):
    """沿 Base 坐标轴执行一次小步 MoveL。

    direction 仅支持 x+、x-、y+、y-、z+、z-。每次 0.2～10 mm；
    distance_mm 必须为正数，方向由 direction 决定。
    """

    if not JOG_ENABLED:
        raise RuntimeError(JOG_DISABLED_REASON)
    if _session is None:
        raise RuntimeError("请先执行 teach start")
    if confirm != CONFIRM_TOKEN:
        raise ValueError("确认口令不匹配，未发送运动指令")
    direction = str(direction).lower()
    vectors = {
        "x+": (1.0, 0.0, 0.0), "x-": (-1.0, 0.0, 0.0),
        "y+": (0.0, 1.0, 0.0), "y-": (0.0, -1.0, 0.0),
        "z+": (0.0, 0.0, 1.0), "z-": (0.0, 0.0, -1.0),
    }
    if direction not in vectors:
        raise ValueError("direction 仅支持 x+、x-、y+、y-、z+、z-")
    distance = _finite(distance_mm, "distance_mm")
    if distance < MIN_STEP_MM or distance > MAX_STEP_MM:
        raise ValueError("单次点动距离必须在 %.1f～%.1f mm" %
                         (MIN_STEP_MM, MAX_STEP_MM))
    speed = _finite(speed, "speed")
    acceleration = _finite(acceleration, "acceleration")
    if speed <= 0.0 or speed > 5.0:
        raise ValueError("标定点动速度必须在 0～5 度/秒")
    if acceleration < 1.0 or acceleration > 15.0:
        raise ValueError("标定点动加速度必须在 1～15%")
    if _session["travel_mm"] + distance > MAX_SESSION_TRAVEL_MM:
        raise RuntimeError("本次会话累计位移已达安全上限，请 close 后重新确认")

    current_joints = dc.joint_angles(True, 80)
    current_pose = forward_kinematics(current_joints)
    vector = vectors[direction]
    target_position = [
        current_pose["position_mm"][index] + vector[index] * distance
        for index in range(3)
    ]
    target = target_position + list(current_pose["abc_deg"])
    print("[TEACH][PREVIEW] %s %.1fmm -> MoveL XYZABC=%s" %
          (direction, distance, [round(value, 4) for value in target]))

    dc.set_joint_speed(speed)
    dc.set_joint_acc(acceleration)
    accepted = dc.move_l(*target)
    if accepted is False:
        raise RuntimeError("Dummy IK 拒绝目标，机械臂未开始运动")

    joints = _wait_stable(timeout_s)
    actual_pose = forward_kinematics(joints)
    actual_position = actual_pose["position_mm"]
    error = math.sqrt(sum(
        (actual_position[index] - target_position[index]) ** 2
        for index in range(3)))
    _session["last_position_mm"] = list(actual_position)
    _session["travel_mm"] += distance
    _session["jog_count"] += 1
    print("[TEACH][OK] 已停止 | TCP=%s | 目标误差=%.2fmm" %
          ([round(value, 3) for value in actual_position], error))
    if error > MAX_POSITION_ERROR_MM:
        dc.disarm()
        raise RuntimeError(
            "点动位置误差 %.2fmm 超限；运动授权已锁定，请检查机械臂" % error)
    return {
        "direction": direction,
        "distance_mm": distance,
        "joints_deg": list(joints),
        "position_mm": list(actual_position),
        "target_position_mm": target_position,
        "position_error_mm": error,
    }


def angles():
    """读取适合触点记录的当前六轴角；不会运动。"""

    joints = dc.joint_angles(True, 100)
    print("[TEACH][DATA] joints_deg=%s" % (tuple(joints),))
    return tuple(joints)


def close():
    """清除本地示教会话；不会失能、不会运动。"""

    global _session
    _session = None
    print("[TEACH][INFO] 标定点动会话已关闭；机械臂继续保持当前位置")
    return True
