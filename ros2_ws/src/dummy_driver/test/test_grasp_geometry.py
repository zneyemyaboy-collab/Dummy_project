"""抓取几何的纯数学自检：不依赖 ROS，PC 上直接 ``pytest`` 就能跑。

    python -m pytest ros2_ws/src/dummy_driver/test -q
"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dummy_driver.grasp_geometry import (  # noqa: E402
    grasp_waypoints, joint_move_duration, quaternion_down, rotate,
    trapezoid_fraction, yaw_from_quaternion)


def _close(a, b, tol=1e-9):
    return math.isclose(a, b, abs_tol=tol)


def test_quaternion_down_points_tool_z_down():
    for yaw in (0.0, 30.0, -90.0, 179.0):
        quaternion = quaternion_down(yaw)
        assert _close(math.sqrt(sum(v * v for v in quaternion)), 1.0, 1e-9)
        z_axis = rotate(quaternion, (0.0, 0.0, 1.0))
        assert _close(z_axis[0], 0.0) and _close(z_axis[1], 0.0)
        assert _close(z_axis[2], -1.0, 1e-9)


def test_finger_axis_is_rotated_by_yaw():
    quaternion = quaternion_down(90.0)
    finger = rotate(quaternion, (0.0, 1.0, 0.0))
    assert _close(finger[0], -1.0, 1e-9)
    assert _close(finger[1], 0.0, 1e-9)


def test_zero_yaw_is_half_turn_about_y():
    assert quaternion_down(0.0) == (0.0, 1.0, 0.0, 0.0)


def test_yaw_extraction_for_pure_z_rotation():
    """目标位姿只有绕 z 的偏航时（典型情况）要能原样还原。"""

    for yaw in (0.0, 45.0, -120.0):
        half = math.radians(yaw) * 0.5
        target = (0.0, 0.0, math.sin(half), math.cos(half))
        assert _close(yaw_from_quaternion(target), yaw, 1e-6)


def test_grasp_waypoints_offsets():
    hover, grasp, lift = grasp_waypoints(
        (0.20, -0.05, 0.0125), hover_m=0.06, grasp_offset_m=0.0, lift_m=0.05)
    assert grasp == (0.20, -0.05, 0.0125)
    assert _close(hover[2], 0.0725)
    assert _close(lift[2], 0.0625)
    assert hover[:2] == grasp[:2] == lift[:2]


def test_grasp_offset_moves_grasp_point():
    _hover, grasp, lift = grasp_waypoints(
        (0.0, 0.0, 0.0), grasp_offset_m=0.01, lift_m=0.05)
    assert _close(grasp[2], 0.01)
    assert _close(lift[2], 0.06)


def test_rejects_bad_heights():
    for kwargs in ({"hover_m": 0.0}, {"lift_m": -0.01}):
        try:
            grasp_waypoints((0.0, 0.0, 0.0), **kwargs)
        except ValueError:
            continue
        raise AssertionError("应当拒绝 %r" % kwargs)


def test_trapezoid_endpoints_and_monotonic():
    distance, vmax, amax = 90.0, 20.0, 80.0
    duration = joint_move_duration(distance, vmax, amax)
    samples = [trapezoid_fraction(duration * i / 200.0, duration, distance,
                                  vmax, amax) for i in range(201)]
    assert _close(samples[0], 0.0, 1e-12)
    assert _close(samples[-1], 1.0, 1e-12)
    assert all(b >= a - 1e-12 for a, b in zip(samples, samples[1:]))


def test_trapezoid_respects_velocity_limit():
    """数值微分的峰值速度不能超过 max_vel，时长不能短于匀速时间。"""

    distance, vmax, amax = 90.0, 20.0, 80.0
    duration = joint_move_duration(distance, vmax, amax)
    assert duration >= distance / vmax
    steps = 500
    dt = duration / steps
    peak = 0.0
    for i in range(steps):
        delta = (trapezoid_fraction((i + 1) * dt, duration, distance, vmax, amax)
                 - trapezoid_fraction(i * dt, duration, distance, vmax, amax))
        peak = max(peak, delta * distance / dt)
    assert peak <= vmax * 1.02


def test_short_move_uses_triangle_profile():
    distance, vmax, amax = 1.0, 20.0, 80.0
    duration = joint_move_duration(distance, vmax, amax)
    assert _close(duration, 2.0 * math.sqrt(distance / amax), 1e-12)
    assert _close(trapezoid_fraction(duration / 2.0, duration, distance,
                                     vmax, amax), 0.5, 1e-9)
