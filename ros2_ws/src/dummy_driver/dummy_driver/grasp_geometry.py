"""顶抓几何：目标方块位姿 → 夹爪中心（``gripper_center``）的三个航点。

约定（与 ``dummy_v2b_k230.urdf`` 一致）：

* ``tcp`` / ``gripper_center`` 的工具 z 轴就是夹爪伸出方向；顶抓时朝下
  ``(0, 0, -1)``，也就是从正上方垂直接近。
* 两根手指沿工具 y 轴闭合，指垫在 ``±12.5 mm``；指垫的朝向由绕世界 z 的
  偏航角决定，对齐方块的面时抓得最稳。
* 工具姿态取 ``R = Rz(yaw) · Ry(pi)``：``Ry(pi)`` 把工具 z 翻到朝下，
  ``Rz(yaw)`` 再绕世界 z 转。对应四元数为 ``(x, y, z, w) =
  (-sin(yaw/2), cos(yaw/2), 0, 0)``。

这里只放纯数学，不 import rclpy，方便在 PC 上直接跑 pytest。
"""

import math

# 姿态：工具 z 朝下
TOOL_AXIS_DOWN = (0.0, 0.0, -1.0)
# 手指闭合方向（工具 y 轴）
TOOL_FINGER_AXIS = (0.0, 1.0, 0.0)


def quaternion_down(yaw_deg=0.0):
    """工具 z 朝下、再绕世界 z 转 ``yaw_deg`` 的四元数 ``(x, y, z, w)``。"""

    half = math.radians(float(yaw_deg)) * 0.5
    return (-math.sin(half), math.cos(half), 0.0, 0.0)


def rotate(quaternion, vector):
    """用四元数旋转三维向量（只用于自检与测试）。"""

    qx, qy, qz, qw = quaternion
    vx, vy, vz = vector
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (vx + qw * tx + (qy * tz - qz * ty),
            vy + qw * ty + (qz * tx - qx * tz),
            vz + qw * tz + (qx * ty - qy * tx))


def yaw_from_quaternion(quaternion):
    """取姿态绕世界 z 的偏航角（度）。目标只有偏航时用它对齐手指。"""

    qx, qy, qz, qw = quaternion
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.degrees(math.atan2(siny, cosy))


def grasp_waypoints(target_xyz, yaw_deg=0.0, hover_m=0.06,
                    grasp_offset_m=0.0, lift_m=0.05):
    """返回 ``(hover, grasp, lift)`` 三个夹爪中心位置（base 系，米）。

    ``target_xyz`` 是方块中心；``grasp_offset_m`` 是抓取点相对方块中心的
    高度偏移，0 表示指垫正好夹在方块中间，正值把夹爪抬高一些。
    """

    hover_m = float(hover_m)
    lift_m = float(lift_m)
    if hover_m <= 0.0:
        raise ValueError("hover_m 必须大于 0")
    if lift_m <= 0.0:
        raise ValueError("lift_m 必须大于 0")

    x, y, z = (float(value) for value in target_xyz)
    grasp_z = z + float(grasp_offset_m)
    return ((x, y, z + hover_m), (x, y, grasp_z), (x, y, grasp_z + lift_m))


def joint_move_duration(distance_deg, max_vel_deg_s, max_acc_deg_s2):
    """关节空间走 ``distance_deg`` 需要的时长（秒）。

    距离短到加不到巡航速时是三角形曲线，否则是梯形曲线；两者都和
    :func:`trapezoid_fraction` 的判据一致。
    """

    distance = abs(float(distance_deg))
    vel = max(float(max_vel_deg_s), 1e-6)
    acc = max(float(max_acc_deg_s2), 1e-6)
    if distance <= vel * vel / acc:
        return 2.0 * math.sqrt(distance / acc)
    return distance / vel + vel / acc


def trapezoid_fraction(when, duration, distance_deg, max_vel_deg_s,
                       max_acc_deg_s2):
    """归一化位移 0→1：够长是梯形速度，不够长是三角形速度。"""

    duration = float(duration)
    distance = abs(float(distance_deg))
    if when <= 0.0 or distance <= 0.0:
        return 0.0
    if when >= duration:
        return 1.0

    vel = max(float(max_vel_deg_s), 1e-6)
    acc = max(float(max_acc_deg_s2), 1e-6)
    if distance <= vel * vel / acc:
        half = duration / 2.0
        if when <= half:
            return 0.5 * acc * when * when / distance
        return 1.0 - 0.5 * acc * (duration - when) ** 2 / distance

    accel_time = vel / acc
    accel_distance = 0.5 * vel * accel_time
    cruise_time = (distance - 2.0 * accel_distance) / vel
    if when <= accel_time:
        return 0.5 * acc * when * when / distance
    if when <= accel_time + cruise_time:
        return (accel_distance + vel * (when - accel_time)) / distance
    return 1.0 - 0.5 * acc * (duration - when) ** 2 / distance
