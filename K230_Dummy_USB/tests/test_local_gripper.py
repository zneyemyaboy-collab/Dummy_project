"""Offline tests for the K230-local PCA9685 gripper CLI adapter."""

from __future__ import annotations

import importlib
import pathlib
import sys
import types


ROOT = pathlib.Path(__file__).resolve().parents[1]
CANMV = ROOT / "canmv"
if str(CANMV) not in sys.path:
    sys.path.insert(0, str(CANMV))


class FakeController:
    def __init__(self):
        self.ready_checks = 0
        self.risks = []
        self.lock_depth = 0

    def _acquire(self):
        self.lock_depth += 1

    def _release(self):
        self.lock_depth -= 1

    def _require_ready(self):
        self.ready_checks += 1

    def _require_risk_authorization(self, risk):
        self.risks.append(risk)


class FakeGripper(types.ModuleType):
    def __init__(self):
        super().__init__("gripper")
        self.software_state = "uninitialized"
        self.pulses = []

    def init(self):
        self.software_state = "off"
        return self

    def off(self):
        if self.software_state != "uninitialized":
            self.software_state = "off"

    def set_pulse_us(self, pulse_us):
        self.pulses.append(int(pulse_us))
        self.software_state = "pulse=%dus" % int(pulse_us)
        return int(pulse_us)

    def state(self):
        return self.software_state


def _load_adapter():
    controller = FakeController()
    fake_dc = types.ModuleType("dummy_controller")
    fake_dc.get_controller = lambda: controller
    fake_gripper = FakeGripper()
    sys.modules["dummy_controller"] = fake_dc
    sys.modules["gripper"] = fake_gripper
    sys.modules.pop("local_gripper", None)
    adapter = importlib.import_module("local_gripper")
    adapter._path_exists = lambda name: False
    return adapter, controller, fake_gripper


def test_angle_mapping_and_motion_gate():
    adapter, controller, hardware = _load_adapter()
    closed = adapter.set_angle(0)
    opened = adapter.set_angle(30)
    middle = adapter.set_angle(15)

    assert hardware.pulses == [700, 2000, 1350]
    assert closed["last_cli_pulse_us"] == 700
    assert opened["last_cli_pulse_us"] == 2000
    assert middle["last_cli_angle_deg"] == 15.0
    assert controller.ready_checks == 3
    assert controller.risks == ["motion", "motion", "motion"]
    assert controller.lock_depth == 0


def test_status_is_read_only_and_enable_does_not_command_position():
    adapter, controller, hardware = _load_adapter()
    before = adapter.status()
    assert before["initialized"] is False
    assert hardware.pulses == []
    assert controller.ready_checks == 0

    enabled = adapter.enable()
    assert enabled["initialized"] is True
    assert enabled["pwm_active"] is False
    assert hardware.pulses == []


def test_open_close_disable_and_bounds():
    adapter, controller, hardware = _load_adapter()
    assert adapter.open()["last_cli_pulse_us"] == 2000
    assert adapter.close()["last_cli_pulse_us"] == 700
    assert adapter.grasp_25mm()["last_cli_pulse_us"] == 1700
    disabled = adapter.disable()
    assert disabled["state"] == "off"
    assert controller.lock_depth == 0

    try:
        adapter.set_angle(31)
    except ValueError as error:
        assert "0～30" in str(error)
    else:
        raise AssertionError("out-of-range angle was accepted")

    try:
        adapter.set_pulse_us(699)
    except ValueError as error:
        assert "700～2000" in str(error)
    else:
        raise AssertionError("out-of-range pulse was accepted")


def test_offline_markers_block_before_hardware_write():
    adapter, controller, hardware = _load_adapter()
    adapter._path_exists = lambda name: name == adapter.OFFLINE_RUNNING_FILE
    try:
        adapter.close()
    except RuntimeError as error:
        assert "脱机动作正在运行" in str(error)
    else:
        raise AssertionError("offline marker did not block the gripper")
    assert hardware.pulses == []
    assert controller.lock_depth == 0


def main():
    tests = [value for name, value in globals().items()
             if name.startswith("test_") and callable(value)]
    for test in tests:
        test()
    print("local gripper CLI adapter tests passed: %d" % len(tests))


if __name__ == "__main__":
    main()
