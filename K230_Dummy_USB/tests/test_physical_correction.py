#!/usr/bin/env python3

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.calibration.physical_correction import (  # noqa: E402
    correct_board_point,
    in_validated_region,
    load_correction,
)


CORRECTION_PATH = (
    ROOT / "calibration_data" / "results" /
    "board_command_physical_correction.json")


def assert_triplet_close(actual, expected, abs_tol=1e-8):
    assert len(actual) == len(expected) == 3
    for actual_value, expected_value in zip(actual, expected):
        assert abs(actual_value - expected_value) <= abs_tol


def test_accepted_points_and_independent_check():
    correction = load_correction(CORRECTION_PATH)
    expected = [
        ((91.0, 110.0, -30.0), (91.5464219774, 102.3214372305,
                                 -34.0017107005)),
        ((53.0, 53.0, -30.0), (49.3942630039, 51.3570378542,
                               -30.9617924192)),
        ((91.0, 53.0, -30.0), (89.5849567147, 47.6491898411,
                               -31.9081623711)),
        ((129.0, 91.0, -30.0), (131.0832939339, 80.3895067542,
                                -34.2502312092)),
        ((91.0, 129.0, -30.0), (92.20024373, 120.54551969,
                                -34.69956014)),
    ]
    for point, command in expected:
        assert_triplet_close(correct_board_point(point, correction), command)


def test_region_guard_rejects_unvalidated_board_edge():
    correction = load_correction(CORRECTION_PATH)
    assert in_validated_region((53.0, 53.0, -30.0), correction)
    assert in_validated_region((129.0, 129.0, -30.0), correction)
    assert not in_validated_region((20.0, 20.0, -30.0), correction)
    try:
        correct_board_point((20.0, 20.0, -30.0), correction)
    except ValueError as error:
        assert "outside" in str(error)
    else:
        raise AssertionError("未验证区域未被拒绝")
    result = correct_board_point(
        (20.0, 20.0, -30.0), correction, allow_extrapolation=True)
    assert len(result) == 3


def main():
    test_accepted_points_and_independent_check()
    test_region_guard_rejects_unvalidated_board_edge()
    print("PASS: 实物补偿拟合点、独立验证点和区域保护测试")


if __name__ == "__main__":
    main()
