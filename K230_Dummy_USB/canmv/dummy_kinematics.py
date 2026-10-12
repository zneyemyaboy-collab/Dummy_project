"""Dummy V2 REF 固件兼容的轻量正运动学与工具枢轴规划。

本模块只做数学计算，导入和调用规划函数都不会发送机械臂指令。
实现避免 NumPy，可同时运行在 CanMV/MicroPython 和电脑 CPython。
"""

import math


HOME_OFFSETS = (0.0, -math.pi / 2.0, math.pi / 2.0, 0.0, 0.0, 0.0)
ALPHA = (-math.pi / 2.0, 0.0, math.pi / 2.0,
         -math.pi / 2.0, math.pi / 2.0, 0.0)


def _finite(value, name):
    value = float(value)
    if math.isnan(value) or math.isinf(value):
        raise ValueError("%s 必须是有限数值" % name)
    return value


def _matmul(a, b):
    return [[sum(a[row][k] * b[k][column] for k in range(3))
             for column in range(3)] for row in range(3)]


def _matvec(matrix, vector):
    return [sum(matrix[row][k] * vector[k] for k in range(3))
            for row in range(3)]


def _joint_rotation(theta, alpha):
    cq, sq = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return [
        [cq, -ca * sq, sa * sq],
        [sq, ca * cq, -sa * cq],
        [0.0, sa, ca],
    ]


def _axis_rotation(rx, ry, rz):
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    x = [[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]]
    y = [[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]]
    z = [[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]]
    return _matmul(_matmul(x, y), z)


def rotation_to_abc_deg(rotation):
    """复现固件 RotMatToEulerAngle 的 A/B/C 输出约定。"""

    r = rotation
    if abs(r[2][0]) >= 1.0 - 0.0001:
        if r[2][0] < 0:
            internal_a = 0.0
            internal_b = math.pi / 2.0
            internal_c = math.atan2(r[0][1], r[1][1])
        else:
            internal_a = 0.0
            internal_b = -math.pi / 2.0
            internal_c = -math.atan2(r[0][1], r[1][1])
    else:
        internal_b = math.atan2(
            -r[2][0], math.sqrt(r[0][0] ** 2 + r[1][0] ** 2))
        cb = math.cos(internal_b)
        internal_a = math.atan2(r[1][0] / cb, r[0][0] / cb)
        internal_c = math.atan2(r[2][1] / cb, r[2][2] / cb)
    return [math.degrees(internal_c), math.degrees(internal_b),
            math.degrees(internal_a)]


def _transform(rotation, position):
    return [
        [rotation[0][0], rotation[0][1], rotation[0][2], position[0]],
        [rotation[1][0], rotation[1][1], rotation[1][2], position[1]],
        [rotation[2][0], rotation[2][1], rotation[2][2], position[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def forward_kinematics(joints_deg):
    """返回固件 TCP 与 J6 前腕部安装坐标系在 Base 下的位姿。"""

    if len(joints_deg) != 6:
        raise ValueError("joints_deg 必须包含 6 个角度")
    joints = [_finite(value, "j%d" % (index + 1))
              for index, value in enumerate(joints_deg)]
    rotations = []
    for index in range(6):
        theta = math.radians(joints[index]) + HOME_OFFSETS[index]
        rotations.append(_joint_rotation(theta, ALPHA[index]))
    cumulative = []
    current = [[1.0, 0.0, 0.0],
               [0.0, 1.0, 0.0],
               [0.0, 0.0, 1.0]]
    for rotation in rotations:
        current = _matmul(current, rotation)
        cumulative.append(current)
    vectors = (
        _matvec(cumulative[0], [35.0, -109.0, 0.0]),
        _matvec(cumulative[1], [146.0, 0.0, 0.0]),
        _matvec(cumulative[2], [-52.0, 0.0, 115.0]),
        _matvec(cumulative[5], [0.0, 0.0, 72.0]),
    )
    position = [sum(vector[axis] for vector in vectors)
                for axis in range(3)]
    return {
        "joints_deg": joints,
        "position_mm": position,
        "rotation_matrix": cumulative[5],
        "abc_deg": rotation_to_abc_deg(cumulative[5]),
        "T_base_tcp": _transform(cumulative[5], position),
        # 实物相机安装在 J6 旋转轴之前。该坐标系与固件 TCP 同原点，
        # 但姿态只累计到 J5，因此相机位姿不随 J6 自转。
        "T_base_wrist_before_j6": _transform(cumulative[4], position),
    }


def tool_point(position, rotation, offset_tool_mm):
    offset = [_finite(value, "offset") for value in offset_tool_mm]
    if len(offset) != 3:
        raise ValueError("offset_tool_mm 必须包含 3 个数值")
    rotated = _matvec(rotation, offset)
    return [position[i] + rotated[i] for i in range(3)]


def plan_pivot(reference, offset_tool_mm, rx_deg, ry_deg, rz_deg=0.0):
    """围绕参考工具尖端规划一个相对工具坐标系的姿态。

    返回 MoveL 所需的 ``pose_xyzabc``。只计算，不执行运动。
    """

    offset = [_finite(value, "offset") for value in offset_tool_mm]
    if len(offset) != 3:
        raise ValueError("offset_tool_mm 必须包含 3 个数值")
    rx = _finite(rx_deg, "rx_deg")
    ry = _finite(ry_deg, "ry_deg")
    rz = _finite(rz_deg, "rz_deg")
    rotation0 = reference["rotation_matrix"]
    position0 = reference["position_mm"]
    pivot = tool_point(position0, rotation0, offset)
    relative = _axis_rotation(
        math.radians(rx), math.radians(ry), math.radians(rz))
    rotation = _matmul(rotation0, relative)
    rotated_offset = _matvec(rotation, offset)
    position = [pivot[i] - rotated_offset[i] for i in range(3)]
    abc = rotation_to_abc_deg(rotation)
    predicted_tip = tool_point(position, rotation, offset)
    travel = math.sqrt(sum((position[i] - position0[i]) ** 2
                           for i in range(3)))
    return {
        "pose_xyzabc": position + abc,
        "tcp_position_mm": position,
        "rotation_matrix": rotation,
        "abc_deg": abc,
        "pivot_base_mm": pivot,
        "predicted_tip_base_mm": predicted_tip,
        "tcp_travel_mm": travel,
        "relative_rotation_deg": [rx, ry, rz],
    }
