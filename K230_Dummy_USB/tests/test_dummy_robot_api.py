#!/usr/bin/env python3

from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))

from dummy_interface import (  # noqa: E402
    RISK_MAINTENANCE,
    RISK_MOTION,
    RISK_READ,
    pack_value,
    unpack_value,
)
from dummy_robot import (  # noqa: E402
    DummyRobotAPI, JOINT_ZERO_OFFSETS_DEG, LONG_MOTION_TIMEOUT_MS,
)
import dummy_controller as dc  # noqa: E402


class FakeProtocol:
    def __init__(self):
        self.calls = []
        self.values = {
            1: pack_value("uint64", 0x123456789ABCDEF0),
            3: pack_value("float", 41.5),
            5: pack_value("float", 24.0),
            316: pack_value("bool", True),
            324: pack_value("bool", False),
        }
        for index, endpoint in enumerate((9, 50, 91, 132, 173, 214), 1):
            self.values[endpoint] = pack_value("float", index * 10.0)

    def call(self, endpoint, payload=b"", expected_length=0,
             timeout_ms=None, expect_ack=True):
        self.calls.append({
            "endpoint": endpoint,
            "payload": bytes(payload),
            "expected_length": expected_length,
            "timeout_ms": timeout_ms,
            "expect_ack": expect_ack,
        })
        return self.values.get(endpoint, b"")


class RiskExecutor:
    def __init__(self):
        self.allowed = {RISK_READ}
        self.stages = []

    def __call__(self, risk, stage, operation):
        self.stages.append((risk, stage))
        if risk not in self.allowed:
            raise RuntimeError("risk blocked: " + risk)
        return operation()


def endpoints(protocol):
    return [item["endpoint"] for item in protocol.calls]


def test_read_only_inventory():
    protocol = FakeProtocol()
    executor = RiskExecutor()
    robot = DummyRobotAPI(protocol, executor)
    assert protocol.calls == []

    info = robot.device_info()
    assert info["serial_number"] == 0x123456789ABCDEF0
    assert abs(info["temperature_c"] - 41.5) < 1e-6
    assert abs(info["voltage_v"] - 24.0) < 1e-6
    assert endpoints(protocol) == [1, 2, 3, 4, 5]

    protocol.calls.clear()
    raw_angles = robot.motor_angles(refresh=True, wait_ms=0)
    assert raw_angles == (10.0, 20.0, 30.0, 40.0, 50.0, 60.0)
    assert endpoints(protocol) == [295, 9, 50, 91, 132, 173, 214]

    protocol.calls.clear()
    angles = robot.joint_angles(refresh=True, wait_ms=0)
    # J4、J5 的固件读数加上零位偏移后才是实际角（10-22 起 J5 补偿 −7.2°）。
    expected = (10.0, -55.0, 210.0, 40.0 + JOINT_ZERO_OFFSETS_DEG[3], 50.0 + JOINT_ZERO_OFFSETS_DEG[4], 60.0)
    assert all(abs(a - b) < 1e-9 for a, b in zip(angles, expected))
    assert endpoints(protocol) == [295, 9, 50, 91, 132, 173, 214]


def test_joint_zero_offset_converts_reads_commands_and_limits():
    """The J4 zero has jumped by about 7 deg; any offset must round-trip."""
    import dummy_robot

    saved = dummy_robot.JOINT_ZERO_OFFSETS_DEG
    dummy_robot.JOINT_ZERO_OFFSETS_DEG = (0.0, 0.0, 0.0, 6.82, 0.0, 0.0)
    try:
        protocol = FakeProtocol()
        executor = RiskExecutor()
        executor.allowed.add(RISK_MOTION)
        robot = DummyRobotAPI(protocol, executor)
        assert abs(robot.joint_angles(refresh=False, wait_ms=0)[3] - 46.82) < 1e-6
        protocol.calls.clear()
        assert robot.move_j(0, 0, 90, 0, 0, 0) is True
        sent = [unpack_value("float", call["payload"]) for call in protocol.calls[:6]]
        assert sent[:3] == [0.0, 0.0, 90.0] and sent[4:] == [0.0, 0.0]
        assert abs(sent[3] + 6.82) < 1e-5
        # 限位属于固件读数坐标：实际角 -175° 的固件指令已低于 -180°。
        before = len(protocol.calls)
        try:
            robot.move_j(0, 0, 90, -175, 0, 0)
        except ValueError:
            pass
        else:
            raise AssertionError("J4 command beyond firmware limit accepted")
        assert len(protocol.calls) == before
    finally:
        dummy_robot.JOINT_ZERO_OFFSETS_DEG = saved


def test_motion_guard_and_high_level_packets():
    protocol = FakeProtocol()
    executor = RiskExecutor()
    robot = DummyRobotAPI(protocol, executor)

    try:
        robot.move_j(0, 0, 90, 0, 0, 0)
    except RuntimeError:
        pass
    else:
        raise AssertionError("move_j bypassed motion guard")
    assert protocol.calls == []

    executor.allowed.add(RISK_MOTION)
    assert robot.move_j(0, 0, 90, 0, 0, 0) is True
    assert endpoints(protocol) == [310, 311, 312, 313, 314, 315, 309, 316]
    assert unpack_value("float", protocol.calls[2]["payload"]) == 90.0
    # 实际角对应的固件指令要减去零位偏移（J4、J5）；其余关节原样下发。
    sent = [unpack_value("float", call["payload"]) for call in protocol.calls[:6]]
    assert sent[:3] == [0.0, 0.0, 90.0] and sent[5] == 0.0
    assert abs(sent[3] + JOINT_ZERO_OFFSETS_DEG[3]) < 1e-5
    assert abs(sent[4] + JOINT_ZERO_OFFSETS_DEG[4]) < 1e-5

    before = len(protocol.calls)
    try:
        robot.move_j(171, 0, 90, 0, 0, 0)
    except ValueError:
        pass
    else:
        raise AssertionError("out-of-range joint angle accepted")
    assert len(protocol.calls) == before

    try:
        robot.set_joint_speed(0)
    except ValueError:
        pass
    else:
        raise AssertionError("zero speed accepted")

    protocol.calls.clear()
    assert robot.move_l(100, 20, 200, 0, 90, 0) is False
    assert endpoints(protocol) == [318, 319, 320, 321, 322, 323, 317, 324]

    protocol.calls.clear()
    robot.homing()
    assert endpoints(protocol) == [7]
    assert protocol.calls[0]["timeout_ms"] == LONG_MOTION_TIMEOUT_MS

    protocol.calls.clear()
    robot.hand.set_angle(12.5)
    assert endpoints(protocol) == [297, 296]

    protocol.calls.clear()
    robot.set_joint_acc_staggered(100.0, passes=2, gap_ms=1)
    assert len(protocol.calls) == 24   # 2 passes × 6 joints × (arg + trigger)
    assert endpoints(protocol)[:4] == [34, 33, 75, 74]
    assert unpack_value("float", protocol.calls[0]["payload"]) == 150.0
    assert unpack_value("float", protocol.calls[2]["payload"]) == 100.0
    assert unpack_value("float", protocol.calls[8]["payload"]) == 200.0


def test_maintenance_guard_and_complete_joint_surface():
    protocol = FakeProtocol()
    executor = RiskExecutor()
    executor.allowed.add(RISK_MOTION)
    robot = DummyRobotAPI(protocol, executor)
    joint = robot.joint(1)

    try:
        joint.set_current_limit(1.5)
    except RuntimeError:
        pass
    else:
        raise AssertionError("maintenance endpoint bypassed guard")
    assert protocol.calls == []

    executor.allowed.add(RISK_MAINTENANCE)
    joint.set_current_limit(1.5)
    assert endpoints(protocol) == [30, 29]

    protocol.calls.clear()
    joint.set_dce_kp(1000)
    assert endpoints(protocol) == [40, 39]

    protocol.calls.clear()
    robot.tuning.set_tuning_freq_amp(1.0, 5.0)
    assert endpoints(protocol) == [332, 333, 331]

    protocol.calls.clear()
    robot.reboot()
    assert endpoints(protocol) == [302]
    assert protocol.calls[0]["expect_ack"] is False


def test_k230_public_wrapper_inventory():
    """Every firmware command has a stable top-level dc.* entry point."""
    names = (
        "serial_number", "controller_temperature", "controller_voltage",
        "device_info", "joint_angles", "joint_angle", "joint_temperature",
        "joint_update_angle", "joint_enable", "joint_temperature_monitor",
        "joint_position_with_time", "joint_position", "joint_velocity",
        "joint_velocity_limit", "joint_current", "joint_current_limit",
        "all_joint_current_limit",
        "joint_node_id", "joint_acceleration", "joint_enable_on_boot",
        "joint_stall_protect", "joint_dce_kp", "joint_dce_kv",
        "joint_dce_ki", "joint_dce_kd", "joint_apply_home_offset",
        "joint_calibrate", "joint_erase_configs", "joint_reboot",
        "hand_angle", "hand_enable", "hand_current_limit",
        "tuning_freq_amp", "tuning_flag", "robot_enable",
        "emergency_stop", "move_j", "move_l", "homing", "resting",
        "set_joint_speed", "set_joint_acc", "set_command_mode",
        "reboot_dummy", "calibrate_home_offset",
    )
    missing = [name for name in names if not callable(getattr(dc, name, None))]
    assert missing == []


def main():
    test_read_only_inventory()
    test_joint_zero_offset_converts_reads_commands_and_limits()
    test_motion_guard_and_high_level_packets()
    test_maintenance_guard_and_complete_joint_surface()
    test_k230_public_wrapper_inventory()
    print("PASS: Dummy complete robot API/risk gate offline tests")


if __name__ == "__main__":
    main()
