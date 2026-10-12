#!/usr/bin/env python3
"""与 Dummy V2 REF 固件 ``DOF6Kinematic::SolveFK`` 一致的正运动学。"""

from __future__ import annotations

import argparse
import json
import math
from typing import Iterable

import numpy as np


# 来自 REF 固件 dummy_robot.cpp：
# DOF6Kinematic(0.109, 0.035, 0.146, 0.115, 0.052, 0.072)
LINKS_M = {
    "L_BASE": 0.109,
    "D_BASE": 0.035,
    "L_ARM": 0.146,
    "L_FOREARM": 0.115,
    "D_ELBOW": 0.052,
    "L_WRIST": 0.072,
}
HOME_OFFSETS_RAD = np.asarray(
    [0.0, -math.pi / 2.0, math.pi / 2.0, 0.0, 0.0, 0.0],
    dtype=np.float64,
)
ALPHA_RAD = np.asarray(
    [-math.pi / 2.0, 0.0, math.pi / 2.0,
     -math.pi / 2.0, math.pi / 2.0, 0.0],
    dtype=np.float64,
)


def _joint_rotation(theta: float, alpha: float) -> np.ndarray:
    cosq, sinq = math.cos(theta), math.sin(theta)
    cosa, sina = math.cos(alpha), math.sin(alpha)
    return np.asarray([
        [cosq, -cosa * sinq, sina * sinq],
        [sinq, cosa * cosq, -sina * cosq],
        [0.0, sina, cosa],
    ], dtype=np.float64)


def _firmware_euler_deg(rotation: np.ndarray) -> list[float]:
    """复现固件 RotMatToEulerAngle 输出的 A/B/C 顺序。"""

    r = rotation
    if abs(float(r[2, 0])) >= 1.0 - 0.0001:
        if r[2, 0] < 0:
            internal_a = 0.0
            internal_b = math.pi / 2.0
            internal_c = math.atan2(float(r[0, 1]), float(r[1, 1]))
        else:
            internal_a = 0.0
            internal_b = -math.pi / 2.0
            internal_c = -math.atan2(float(r[0, 1]), float(r[1, 1]))
    else:
        internal_b = math.atan2(
            -float(r[2, 0]),
            math.sqrt(float(r[0, 0] ** 2 + r[1, 0] ** 2)),
        )
        cb = math.cos(internal_b)
        internal_a = math.atan2(float(r[1, 0]) / cb,
                                float(r[0, 0]) / cb)
        internal_c = math.atan2(float(r[2, 1]) / cb,
                                float(r[2, 2]) / cb)
    # 固件写入 euler[0]=internal_c, euler[1]=internal_b,
    # euler[2]=internal_a，然后映射到 Pose6D A/B/C。
    return [
        math.degrees(internal_c),
        math.degrees(internal_b),
        math.degrees(internal_a),
    ]


def forward_kinematics(joints_deg: Iterable[float]) -> dict:
    """返回固件 TCP 在 Base 下的毫米位姿和齐次矩阵。"""

    joints = np.asarray(list(joints_deg), dtype=np.float64)
    if joints.shape != (6,) or not np.isfinite(joints).all():
        raise ValueError("joints_deg 必须包含 6 个有限角度")
    q = np.radians(joints) + HOME_OFFSETS_RAD
    rotations = [_joint_rotation(float(q[i]), float(ALPHA_RAD[i]))
                 for i in range(6)]
    cumulative = []
    current = np.eye(3, dtype=np.float64)
    for rotation in rotations:
        current = current @ rotation
        cumulative.append(current.copy())

    l1_base = np.asarray(
        [LINKS_M["D_BASE"], -LINKS_M["L_BASE"], 0.0])
    l2_arm = np.asarray([LINKS_M["L_ARM"], 0.0, 0.0])
    l3_elbow = np.asarray(
        [-LINKS_M["D_ELBOW"], 0.0, LINKS_M["L_FOREARM"]])
    l6_wrist = np.asarray([0.0, 0.0, LINKS_M["L_WRIST"]])
    position_m = (
        cumulative[0] @ l1_base +
        cumulative[1] @ l2_arm +
        cumulative[2] @ l3_elbow +
        cumulative[5] @ l6_wrist
    )
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = cumulative[5]
    transform[:3, 3] = position_m * 1000.0
    # 实物相机固定在 J6 旋转轴之前的腕部壳体上。该安装坐标系与固件
    # TCP 同原点，但朝向不包含最后一轴旋转；J6 绕局部 Z 轴旋转，因而
    # L_WRIST 沿 Z 的平移不受 J6 角度影响。
    wrist_transform = np.eye(4, dtype=np.float64)
    wrist_transform[:3, :3] = cumulative[4]
    wrist_transform[:3, 3] = position_m * 1000.0
    return {
        "joints_deg": joints.tolist(),
        "position_mm": transform[:3, 3].tolist(),
        "abc_deg": _firmware_euler_deg(transform[:3, :3]),
        "rotation_matrix": transform[:3, :3].tolist(),
        "T_base_tcp": transform.tolist(),
        "T_base_wrist_before_j6": wrist_transform.tolist(),
    }


def tool_point_in_base(joints_deg: Iterable[float],
                       offset_tool_mm: Iterable[float]) -> list[float]:
    """把相对固件 TCP 的工具点偏移转换到 Base 坐标。"""

    offset = np.asarray(list(offset_tool_mm), dtype=np.float64)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError("offset_tool_mm 必须包含 3 个有限数值")
    transform = np.asarray(
        forward_kinematics(joints_deg)["T_base_tcp"], dtype=np.float64)
    point = transform @ np.asarray([offset[0], offset[1], offset[2], 1.0])
    return point[:3].tolist()


def main() -> None:
    parser = argparse.ArgumentParser(description="计算 Dummy V2 正运动学")
    parser.add_argument("joints", nargs=6, type=float, metavar="J")
    parser.add_argument("--tip-offset", nargs=3, type=float,
                        default=(0.0, 0.0, 0.0), metavar=("X", "Y", "Z"))
    arguments = parser.parse_args()
    result = forward_kinematics(arguments.joints)
    result["tool_point_mm"] = tool_point_in_base(
        arguments.joints, arguments.tip_offset)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
