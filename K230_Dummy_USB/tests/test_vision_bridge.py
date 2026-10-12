#!/usr/bin/env python3
"""Offline tests for the observe-only K230 visual bridge."""

from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))

from vision_bridge import (  # noqa: E402
    VisionBridge,
    normalize_target_color,
    select_target,
)


class FakeLogger:
    def __init__(self):
        self.lines = []

    def info(self, module, message):
        self.lines.append(("INFO", module, message))

    def warn(self, module, message):
        self.lines.append(("WARN", module, message))


class FakeController:
    state = "READY"


class FakeClock:
    def __init__(self):
        self.value = 0

    def __call__(self):
        return self.value


DETECTIONS = [
    {
        "track_id": 1,
        "color": "RED",
        "cx": 40,
        "cy": 40,
        "area": 900,
        "confidence": 0.95,
    },
    {
        "track_id": 2,
        "color": "BLUE",
        "cx": 205,
        "cy": 118,
        "area": 700,
        "confidence": 0.80,
    },
    {
        "track_id": 3,
        "color": "GREEN",
        "cx": 201,
        "cy": 119,
        "area": 2000,
        "confidence": 0.99,
        "missed_frames": 2,
    },
]


def test_validation():
    assert normalize_target_color(None) is None
    assert normalize_target_color(" red ") == "RED"
    for bad in (3, "PURPLE", ""):
        try:
            normalize_target_color(bad)
        except ValueError:
            pass
        else:
            raise AssertionError("invalid target color accepted: %r" % (bad,))


def test_selection():
    assert select_target(DETECTIONS)["track_id"] == 2
    assert select_target(DETECTIONS, "RED")["track_id"] == 1
    assert select_target(DETECTIONS, "GREEN") is None


def test_selection_rejects_predicted_missed_track():
    stale = dict(DETECTIONS[2])
    assert stale["missed_frames"] > 0
    assert select_target([stale]) is None


def test_bridge_is_observe_only():
    logger = FakeLogger()
    clock = FakeClock()
    bridge = VisionBridge(
        FakeController(), logger, clock=clock, summary_interval_ms=1000)
    target = bridge.update(DETECTIONS, 22.5)
    assert target["track_id"] == 2
    snapshot = bridge.status()
    assert snapshot["dummy_state"] == "READY"
    assert snapshot["actuation_enabled"] is False
    assert any(module == "TARGET" for _, module, _ in logger.lines)
    assert any("actuation=disabled" in message
               for _, _, message in logger.lines)

    clock.value = 2000
    bridge.update([], 21.0)
    assert bridge.status()["target"] is None
    assert any(level == "WARN" and module == "TARGET"
               for level, module, _ in logger.lines)


def test_status_is_copy_and_stopped_expires_target():
    logger = FakeLogger()
    clock = FakeClock()
    bridge = VisionBridge(FakeController(), logger, clock=clock,
                          target_stale_timeout_ms=1000)
    bridge.update([DETECTIONS[0]], 20.0)
    first = bridge.status()
    first["target"]["cx"] = 999
    assert bridge.status()["target"]["cx"] == DETECTIONS[0]["cx"]

    clock.value = 1001
    stale_status = bridge.status()
    assert stale_status["target"] is None
    assert stale_status["target_fresh"] is False

    bridge.stopped()
    stopped = bridge.status()
    assert stopped["target"] is None
    assert stopped["detections"] == 0


def test_source_has_no_fibre_writes():
    source = (ROOT / "canmv" / "vision_bridge.py").read_text(
        encoding="utf-8")
    forbidden = (
        ".rgb_enable(",
        ".rgb_mode(",
        ".call(",
        "EP_",
    )
    for marker in forbidden:
        assert marker not in source, marker


def test_manual_start_and_open_view_policy():
    vision_root = ROOT.parent / "K230" / "_Color_Blocks"
    config_source = (vision_root / "config.py").read_text(encoding="utf-8")
    visual_main = (vision_root / "main.py").read_text(encoding="utf-8")
    uploader = (ROOT / "tools" / "upload_canmv_files.py").read_text(
        encoding="utf-8")
    boot_source = (ROOT / "canmv" / "boot.py").read_text(encoding="utf-8")
    main_source = (ROOT / "canmv" / "main.py").read_text(encoding="utf-8")

    assert "GRIPPER_OPEN_ON_START = False" in config_source
    assert "if config.GRIPPER_ENABLED and config.GRIPPER_OPEN_ON_START:" in visual_main
    assert "bridge.update(detections" in visual_main
    assert '(vision_root / "main.py", "/sdcard/vision_main.py")' in uploader
    assert "vision_main" not in boot_source
    assert "vision_main" not in main_source


def test_osd_text_failure_is_nonfatal():
    source = (ROOT.parent / "K230" / "_Color_Blocks" /
              "color_detect.py").read_text(encoding="utf-8")
    assert "self._text_overlay_enabled = True" in source
    assert "文字叠加层已关闭" in source
    assert "self._draw_text(tx, ty, 18, label, color)" in source

    detector_source = (ROOT.parent / "K230" / "_Color_Blocks" / "color_detect.py").read_text(
        encoding="utf-8")
    assert "except BaseException:" in detector_source
    assert "self.deinit()" in detector_source


if __name__ == "__main__":
    test_validation()
    test_selection()
    test_selection_rejects_predicted_missed_track()
    test_bridge_is_observe_only()
    test_status_is_copy_and_stopped_expires_target()
    test_source_has_no_fibre_writes()
    test_manual_start_and_open_view_policy()
    test_osd_text_failure_is_nonfatal()
    print("PASS: visual bridge offline tests")
