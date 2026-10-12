#!/usr/bin/env python3
"""Offline sequence checks for RGB-linked non-blocking vision lifecycle."""

import importlib.util
from pathlib import Path
import sys
import types


ROOT = Path(__file__).resolve().parents[1]


def load_sequence(fake_controller):
    original = sys.modules.get("dummy_controller")
    sys.modules["dummy_controller"] = fake_controller
    try:
        spec = importlib.util.spec_from_file_location(
            "offline_motion_test_under_test",
            ROOT / "canmv" / "offline_motion_test.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        if original is None:
            del sys.modules["dummy_controller"]
        else:
            sys.modules["dummy_controller"] = original


def test_vision_follows_blue_red_and_never_waits_on_stop():
    events = []

    def record(name, result=None):
        def call(*args):
            events.append((name, args))
            return result
        return call

    fake_controller = types.SimpleNamespace(
        rgb_enable=record("rgb_enable"),
        rgb_mode=record("rgb_mode"),
        arm_motion=record("arm_motion"),
        set_joint_speed=record("speed"),
        robot_enable=record("robot_enable"),
        move_j=record("move_j", True),
        resting=record("resting", True),
        disarm=record("disarm"),
    )
    sequence = load_sequence(fake_controller)
    sequence._wait_ready = lambda: events.append(("ready", ()))
    sequence._sleep_ms = lambda delay: events.append(("sleep", (delay,)))

    vision_state = {"running": False}

    class FakeVisionService:
        def status(self, log=False):
            del log
            return {"thread_running": vision_state["running"]}

    fake_service = FakeVisionService()

    def vision_start(allow_initialize=True):
        events.append(("vision_start", (allow_initialize,)))
        if allow_initialize:
            vision_state["running"] = True
            return True
        return False

    def vision_stop(wait_ms=8000):
        events.append(("vision_stop", (wait_ms,)))
        vision_state["running"] = False
        return True

    fake_vision = types.SimpleNamespace(
        start=vision_start,
        stop=vision_stop,
        get_service=lambda: fake_service,
    )
    original_vision = sys.modules.get("vision_service")
    sys.modules["vision_service"] = fake_vision
    try:
        assert sequence.run() is True
    finally:
        if original_vision is None:
            del sys.modules["vision_service"]
        else:
            sys.modules["vision_service"] = original_vision

    names = [name for name, _ in events]
    blue = events.index(("rgb_mode", (sequence.RGB_START_MODE,)))
    red = events.index(("rgb_mode", (sequence.RGB_SECOND_STAGE_MODE,)))
    first_green = events.index(("rgb_mode", (sequence.RGB_END_MODE,)))
    final_green = len(events) - 1 - list(reversed(events)).index(
        ("rgb_mode", (sequence.RGB_END_MODE,)))

    assert names[blue + 1] == "vision_start"
    assert names[first_green + 1] == "sleep"
    assert names[red + 1] == "vision_start"
    assert names[final_green + 1] == "vision_stop"
    assert [args for name, args in events if name == "vision_stop"] == [
        (0,)]
    assert [args for name, args in events if name == "vision_start"] == [
        (True,), (False,)]
    assert [args for name, args in events if name == "move_j"][-1] == (
        0.0, -73.0, 180.0, 0.0, 0.0, 0.0)
    assert names[-1] == "disarm"


def main():
    test_vision_follows_blue_red_and_never_waits_on_stop()
    print("PASS: offline RGB/vision sequence tests")


if __name__ == "__main__":
    main()
