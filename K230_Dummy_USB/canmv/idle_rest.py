"""工作台显式授权的单次回位。导入时不连接、解锁、使能或运动。"""

import os

import dummy_controller as dc
import dummy_stream as stream
import local_gripper
import vision_service
from dummy_interface import JOINT_LIMITS_DEG, require_finite
from dummy_robot import KINEMATIC_REST_OFFSETS_DEG, JOINT_ZERO_OFFSETS_DEG


_last_request = None


# 固定托架无传感器。当前版本按“只做代码和模拟”禁止板端自动失能。
# 它不是接触检测值。现场需另行完成托架、姿态、回位路径及防坠验收。
_CRADLE_COMMISSIONED = False


def disable_parked(robot_id, stamp_us, goal):
    """固定 Resting 失能请求。未验收时不触碰控制器。"""
    if _CRADLE_COMMISSIONED is not True:
        raise RuntimeError("固定托架尚未实机验收")
    from standby_power import verify_parked
    from dummy_interface import POWER_PROFILES
    target = tuple(a + b for a, b in zip(KINEMATIC_REST_OFFSETS_DEG, JOINT_ZERO_OFFSETS_DEG))
    robot = dc.robot()
    if (type(stamp_us) is not int or not 0 <= stamp_us < 4294967296 or
            tuple(goal) != target or robot.protocol.profile not in POWER_PROFILES):
        raise RuntimeError("固定姿态、主控固件或时间戳不匹配")
    files = os.listdir("/sdcard")
    free = ("offline_motion_test.enable" not in files and "offline_motion_test.running" not in files
            and not dc.get_controller().authorization_status(False)["maintenance_armed"]
            and vision_service.get_service().status(False)["state"] == "STOPPED")
    snap = stream.read_state(robot)
    verify_parked(id(robot), robot_id, (snap.timestamp_us - stamp_us) & 0xffffffff,
                  snap.joints, target, snap.flags, snap.fault, snap.state, snap.reply_age_ms,
                  local_gripper.status()["state"] == "pulse=2000us", free, _CRADLE_COMMISSIONED)
    if dc.disarm() is not True or dc.robot_enable(False) is False:
        raise RuntimeError("失能未确认")
    # 仅表示写请求完成。PC 必须另外核对新时间戳、使能位、授权与姿态。
    return True


def return_once(token, robot_id, stamp_us, expected, goal):
    """只允许固定的 Resting。操作和锁回都在同一个板端 RPC 内完成。

    电脑端先验证整段路径。若算完后起点、主控、手爪等发生变化，就拒绝这一次，
    不重算、不重发。MoveJ 返回 True 只说明接收，工作台还必须观察实际到位。
    """
    global _last_request
    target = tuple(a + b for a, b in zip(KINEMATIC_REST_OFFSETS_DEG, JOINT_ZERO_OFFSETS_DEG))
    if tuple(goal) != target or len(expected) != 6:
        raise ValueError("只允许回当前固件 Resting，检查主机与板端零偏")
    for i, q in enumerate(expected):
        lo, hi = JOINT_LIMITS_DEG[i]
        require_finite("起点", q, lo, hi)
    if type(stamp_us) is not int or not 0 <= stamp_us < 4294967296:
        raise ValueError("回位参考时间无效")
    robot = dc.robot()
    if id(robot) != robot_id or _last_request == (robot_id, stamp_us):
        raise RuntimeError("主控已更换或回位请求重复")
    files = os.listdir("/sdcard")
    if "offline_motion_test.enable" in files or "offline_motion_test.running" in files:
        raise RuntimeError("脱机动作未停用")
    if (dc.get_controller().authorization_status(False)["maintenance_armed"] or
            vision_service.get_service().status(False)["state"] != "STOPPED" or
            local_gripper.status()["state"] != "pulse=2000us"):
        raise RuntimeError("维护、视觉或夹爪状态不允许回位")
    state = stream.read_state(robot)
    age = (state.timestamp_us - stamp_us) & 0xFFFFFFFF
    if (not 0 < age < 1500000 or state.reply_age_ms >= 25 or
            state.state != stream.STATE_IDLE or state.fault != 0 or
            state.flags != (stream.FLAG_ENABLED | (63 << stream.FINISHED_SHIFT))):
        raise RuntimeError("回位前主控未就绪或状态过期")
    for i, q in enumerate(state.joints):
        lo, hi = JOINT_LIMITS_DEG[i]
        if abs(require_finite("当前角", q, lo, hi) - expected[i]) > .1:
            raise RuntimeError("机械臂已偏离已检查的回位起点")
    if max(abs(a - b) for a, b in zip(state.joints, target)) <= .5:
        raise RuntimeError("已在 Resting，不重复下发运动")
    _last_request = (robot_id, stamp_us)
    # 用户确认的是这次固定目标，不延长普通运动的授权。沿用现有双重门控；
    # 即使电脑在写入后断线，板端也在返回回执之前自行撤权。
    try:
        if dc.arm_motion(token, 10) is not True:
            raise RuntimeError("回位授权失败")
        if robot.set_joint_speed(10.0) is False:
            raise RuntimeError("回位速度未确认")
        return robot.move_j(*target) is True
    finally:
        if dc.disarm() is not True:
            raise RuntimeError("回位操作锁回未确认")
