#!/usr/bin/env python3
"""轻量 FK 与定点旋转规划离线测试。"""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))
sys.path.insert(0, str(ROOT))

from dummy_kinematics import forward_kinematics, plan_pivot  # noqa: E402
from tools.calibration.dummy_fk import forward_kinematics as reference_fk  # noqa: E402
from tools.calibration.plan_pivot_joint import solve_joint_target  # noqa: E402
import pivot_motion  # noqa: E402


def test_lightweight_fk_matches_firmware_port():
    samples = (
        (0, 0, 90, 0, 0, 0),
        (10.01517, 110.3477, -94.26572, 0.028125, 39.11034, 9.189843),
        (-25, 45, 20, -15, 30, 60),
    )
    for joints in samples:
        actual = forward_kinematics(joints)
        expected = reference_fk(joints)
        assert np.allclose(actual["position_mm"], expected["position_mm"],
                           atol=1e-9)
        assert np.allclose(actual["rotation_matrix"],
                           expected["rotation_matrix"], atol=1e-12)
        assert np.allclose(actual["abc_deg"], expected["abc_deg"],
                           atol=1e-9)


def test_pivot_planner_keeps_tip_fixed():
    reference = forward_kinematics(
        (10.01517, 110.3477, -94.26572, 0.028125, 39.11034, 9.189843))
    for rx, ry, rz in ((12, 0, 0), (-12, 0, 0), (0, 12, 0),
                       (0, -12, 0), (8, 8, 0)):
        result = plan_pivot(reference, (0, 0, 110), rx, ry, rz)
        assert np.allclose(result["pivot_base_mm"],
                           result["predicted_tip_base_mm"], atol=1e-9)
        assert result["tcp_travel_mm"] <= (
            2 * 110 * math.sin(math.radians(18) / 2.0))


def test_numerical_pivot_ik_prefers_small_safe_joint_change():
    result = solve_joint_target(
        (0.0, -73.0, 177.6846, 0.0, 0.0, 0.0),
        (0.0, 0.0, 96.0),
        0.0, 5.0, 0.0,
    )
    assert result["accepted"] is True
    assert result["position_error_mm"] < 1e-6
    assert result["rotation_error_deg"] < 1e-6
    assert result["max_joint_delta_deg"] < 6.0


def test_wait_stable_uses_runtime_error_supported_by_canmv(monkeypatch):
    timestamps = iter((0, 10_000))
    monkeypatch.setattr(pivot_motion, "_ticks_ms", lambda: next(timestamps))
    monkeypatch.setattr(pivot_motion, "_ticks_diff", lambda a, b: a - b)
    monkeypatch.setattr(pivot_motion, "_sleep_ms", lambda _value: None)
    try:
        pivot_motion._wait_stable(1)
    except RuntimeError as error:
        assert "等待机械臂停止超时" in str(error)
    else:
        raise AssertionError("超时必须使用 CanMV 支持的 RuntimeError")


def main():
    test_lightweight_fk_matches_firmware_port()
    test_pivot_planner_keeps_tip_fixed()
    test_numerical_pivot_ik_prefers_small_safe_joint_change()
    # pytest supplies monkeypatch for the runtime-error compatibility check.
    print("PASS: 轻量FK与指针定点旋转规划离线测试")


if __name__ == "__main__":
    main()
