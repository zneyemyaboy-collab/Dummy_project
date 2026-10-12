#!/usr/bin/env python3
"""TCP calibration wizard tests; never connects to real hardware."""

import math
from pathlib import Path
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))

import tcp_calibration as tcp  # noqa: E402


def _matmul(a, b):
    return [[sum(a[row][k] * b[k][column] for k in range(3))
             for column in range(3)] for row in range(3)]


def _rotation(rx, ry, rz):
    rx, ry, rz = map(math.radians, (rx, ry, rz))
    x = [[1, 0, 0], [0, math.cos(rx), -math.sin(rx)],
         [0, math.sin(rx), math.cos(rx)]]
    y = [[math.cos(ry), 0, math.sin(ry)], [0, 1, 0],
         [-math.sin(ry), 0, math.cos(ry)]]
    z = [[math.cos(rz), -math.sin(rz), 0],
         [math.sin(rz), math.cos(rz), 0], [0, 0, 1]]
    return _matmul(_matmul(x, y), z)


def _transform(rotation, translation):
    return [rotation[row] + [translation[row]] for row in range(3)] + [
        [0.0, 0.0, 0.0, 1.0]]


def test_pure_python_solver_recovers_full_3d_tcp():
    tip = [2.5, -1.75, 170.5]
    pivot = [250.0, 30.0, 95.0]
    rotations = [_rotation(*angles) for angles in (
        (0, 0, 0), (14, 0, 0), (-12, 2, 0), (0, 15, 3),
        (3, -13, -4), (11, 11, 5))]
    transforms = []
    for rotation in rotations:
        rotated = [sum(rotation[row][index] * tip[index]
                       for index in range(3)) for row in range(3)]
        translation = [pivot[index] - rotated[index] for index in range(3)]
        transforms.append(_transform(rotation, translation))
    result = tcp.solve_transforms(
        transforms, math.sqrt(sum(value * value for value in tip)))
    assert result["quality"]["accepted"] is True
    assert max(abs(result["tool_tip_offset_tool_mm"][index] - tip[index])
               for index in range(3)) < 1e-6
    assert result["quality"]["residual_max_mm"] < 1e-6


class FakeController:
    def __init__(self):
        self.joints = [0.0, -64.0, 170.0, 0.0, 6.0, 0.0]
        self.reads = 0

    def joint_angles(self, _refresh=True, _wait_ms=80):
        self.reads += 1
        return tuple(self.joints)


def test_session_capture_and_length_adjust_do_not_move():
    fake = FakeController()
    original_dc = tcp.dc
    original_session = tcp.SESSION_PATH
    original_result = tcp.RESULT_PATH
    try:
        with tempfile.TemporaryDirectory() as directory:
            tcp.dc = fake
            tcp.SESSION_PATH = str(Path(directory) / "session.json")
            tcp.RESULT_PATH = str(Path(directory) / "result.json")
            tcp._session = None
            tcp._result = None
            started = tcp.start(170.5)
            assert started["remaining"] == 6
            captured = tcp.capture()
            assert captured["captured"] == [1]
            assert fake.reads >= 4
            changed = tcp.set_length(169.75)
            assert changed["nominal_length_mm"] == 169.75
            tcp.drop(1)
            assert tcp.status()["captured"] == []
    finally:
        tcp.dc = original_dc
        tcp.SESSION_PATH = original_session
        tcp.RESULT_PATH = original_result
        tcp._session = None
        tcp._result = None


def test_real_fixture_joint_zero_candidate_is_separate_and_non_active():
    joints = (
        (0.03178125, -18.18554, 114.9806, -4.421813, 73.88353, -47.59453),
        (-0.5034375, -55.9207, 140.8878, -2.995172, 63.78609, -97.34296),
        (5.251078, 19.67419, 78.26142, -7.580812, 95.36906, -99.93515),
        (-31.25386, -3.071724, 107.9965, 15.85434, 81.22388, -114.0961),
        (-64.50173, -16.89952, 134.9199, 32.70515, 80.64043, -142.8539),
        (31.31072, -2.471809, 107.6747, -22.16166, 82.42693, -218.018),
    )
    original_session = tcp.SESSION_PATH
    original_candidate = tcp.CANDIDATE_PATH
    try:
        with tempfile.TemporaryDirectory() as directory:
            tcp.SESSION_PATH = str(Path(directory) / "session.json")
            tcp.CANDIDATE_PATH = str(Path(directory) / "candidate.json")
            tcp._session = {
                "nominal_length_mm": 160.337,
                "status": "solved_rejected",
                "samples": [
                    {"index": index + 1, "joints_deg": list(values)}
                    for index, values in enumerate(joints)
                ],
            }
            tcp._candidate = None
            result = tcp.compensate(
                -2.1377, 0.4369, 3.4756, -1.5499, 170.5)
            assert result["quality"]["accepted"] is True
            assert result["quality"]["residual_rms_mm"] < 1.5
            assert abs(result["fitted_length_mm"] - 170.5) < 0.2
            assert result["activation"] == (
                "not_applied_to_motion_or_global_kinematics")
            assert result["verification"]["accepted"] is False
            assert tcp.candidate()["candidate_status"] == (
                "pending_independent_verification")
            assert tcp.verify_reset()["count"] == 0
    finally:
        tcp.SESSION_PATH = original_session
        tcp.CANDIDATE_PATH = original_candidate
        tcp._session = None
        tcp._candidate = None


def main():
    test_pure_python_solver_recovers_full_3d_tcp()
    test_session_capture_and_length_adjust_do_not_move()
    test_real_fixture_joint_zero_candidate_is_separate_and_non_active()
    print("PASS: TCP calibration wizard tests")


if __name__ == "__main__":
    main()
