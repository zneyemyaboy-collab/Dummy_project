#!/usr/bin/env python3
"""标定点动示教离线测试；不会连接或控制真实机械臂。"""

from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))

import calibration_teach as teach  # noqa: E402


class FakeController:
    def __init__(self):
        self.joints = (0.0, -60.0, 165.0, 0.0, 10.0, 0.0)
        self.moves = []
        self.speeds = []
        self.accelerations = []
        self.disarmed = False

    def joint_angles(self, _refresh=True, _wait_ms=60):
        return self.joints

    def set_joint_speed(self, value):
        self.speeds.append(value)

    def set_joint_acc(self, value):
        self.accelerations.append(value)

    def move_l(self, *pose):
        self.moves.append(pose)
        return True

    def disarm(self):
        self.disarmed = True


def reset(fake):
    teach.close()
    teach.dc = fake


def test_start_status_and_close_do_not_move():
    fake = FakeController()
    reset(fake)
    result = teach.start()
    assert result["active"] is True
    assert result["mode"] == "position_jog"
    assert fake.moves == []
    assert fake.speeds == []
    assert teach.close() is True
    assert teach.status()["active"] is False


def test_jog_is_disabled_after_real_hardware_direction_mismatch():
    fake = FakeController()
    reset(fake)
    teach.start()
    try:
        teach.jog("x+", 5.0, confirm=teach.CONFIRM_TOKEN)
    except RuntimeError as error:
        assert "MoveL" in str(error)
    else:
        raise AssertionError("真机方向未修复前必须拒绝 teach jog")
    assert fake.moves == []


def test_jog_rejects_missing_token_bad_axis_and_large_step():
    fake = FakeController()
    reset(fake)
    teach.start()
    for args in (("x+", 1.0, None), ("q+", 1.0, teach.CONFIRM_TOKEN),
                 ("x+", 10.1, teach.CONFIRM_TOKEN)):
        try:
            teach.jog(args[0], args[1], confirm=args[2])
        except (ValueError, RuntimeError):
            pass
        else:
            raise AssertionError("无效点动参数必须被拒绝")
    assert fake.moves == []


def main():
    test_start_status_and_close_do_not_move()
    test_jog_is_disabled_after_real_hardware_direction_mismatch()
    test_jog_rejects_missing_token_bad_axis_and_large_step()
    print("PASS: 标定点动示教离线测试")


if __name__ == "__main__":
    main()
