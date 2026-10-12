#!/usr/bin/env python3
"""Offline lifecycle tests for the non-blocking K230 vision service."""

from pathlib import Path
import sys
import threading
import time
import types


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))

from vision_service import (  # noqa: E402
    FAULT,
    RUNNING,
    STOPPED,
    VisionService,
)


class FakeLogger:
    def __init__(self):
        self.lines = []

    def info(self, module, message):
        self.lines.append(("INFO", module, message))

    def warn(self, module, message):
        self.lines.append(("WARN", module, message))

    def error(self, module, message):
        self.lines.append(("ERROR", module, message))


def wait_for(service, state, timeout=1.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if service.status(log=False)["state"] == state:
            return
        time.sleep(0.005)
    raise AssertionError(
        "vision state did not become %s: %r" %
        (state, service.status(log=False)))


def test_nonblocking_start_status_and_clean_stop():
    logger = FakeLogger()
    runtime = {
        "frames": 0,
        "fps": 18.5,
        "detections": 1,
        "target": {"color": "RED", "cx": 200, "cy": 120},
        "actuation_enabled": True,  # service must override this to False
    }

    def runner(stop_requested, ready_callback):
        ready_callback()
        while not stop_requested():
            runtime["frames"] += 1
            time.sleep(0.005)

    service = VisionService(
        runner=runner,
        status_provider=lambda: dict(runtime),
        logger=logger,
    )
    started_at = time.monotonic()
    assert service.start() is True
    assert time.monotonic() - started_at < 0.2
    wait_for(service, RUNNING)

    snapshot = service.status(log=True)
    assert snapshot["thread_running"] is True
    assert snapshot["frames"] >= 0
    assert snapshot["target"]["color"] == "RED"
    assert snapshot["actuation_enabled"] is False
    assert service.start() is False

    assert service.stop(1000) is True
    wait_for(service, STOPPED)
    stopped = service.status(log=False)
    assert stopped["thread_running"] is False
    assert stopped["target"]["color"] == "RED"
    assert any(module == "VISION" for _, module, _ in logger.lines)


def test_worker_fault_is_reported_and_can_be_stopped_safely():
    logger = FakeLogger()

    def failing_runner(_stop_requested, _ready_callback):
        raise RuntimeError("camera init failed")

    service = VisionService(runner=failing_runner, logger=logger)
    assert service.start() is True
    wait_for(service, FAULT)
    snapshot = service.status(log=True)
    assert snapshot["thread_running"] is False
    assert "camera init failed" in snapshot["last_error"]
    assert snapshot["actuation_enabled"] is False
    assert service.stop(100) is True
    assert any(level == "ERROR" for level, _, _ in logger.lines)


def test_nonblocking_only_start_never_initializes_camera():
    logger = FakeLogger()
    called = []

    def runner(_stop_requested, _ready_callback):
        called.append(True)

    service = VisionService(runner=runner, logger=logger)
    assert service.start(allow_initialize=False) is False
    assert called == []
    assert service.status(log=False)["thread_running"] is False


def test_default_camera_prepare_runs_on_calling_thread():
    logger = FakeLogger()
    events = []
    caller_thread = threading.get_ident()
    runtime = {"frames": 0}

    class FakeSession:
        def run(self, stop_requested=None, ready_callback=None,
                raise_errors=False):
            del raise_errors
            events.append(("run", threading.get_ident()))
            ready_callback()
            while not stop_requested():
                runtime["frames"] += 1
                time.sleep(0.005)

    def prepare_vision():
        events.append(("prepare", threading.get_ident()))
        return FakeSession()

    original = sys.modules.get("vision_main")
    sys.modules["vision_main"] = types.SimpleNamespace(
        prepare_vision=prepare_vision,
        get_runtime_status=lambda: dict(runtime),
    )
    try:
        service = VisionService(logger=logger)
        assert service.start() is True
        wait_for(service, RUNNING)
        assert events[0] == ("prepare", caller_thread)
        assert events[1][0] == "run"
        assert events[1][1] != caller_thread
        assert service.stop(1000) is True
        wait_for(service, STOPPED)
    finally:
        if original is None:
            del sys.modules["vision_main"]
        else:
            sys.modules["vision_main"] = original


def test_service_is_manual_and_observe_only_in_source():
    service_source = (ROOT / "canmv" / "vision_service.py").read_text(
        encoding="utf-8")
    boot_source = (ROOT / "canmv" / "boot.py").read_text(encoding="utf-8")
    main_source = (ROOT / "canmv" / "main.py").read_text(encoding="utf-8")
    visual_source = (ROOT.parent / "K230" / "_Color_Blocks" /
                     "main.py").read_text(encoding="utf-8")
    uploader = (ROOT / "tools" / "upload_canmv_files.py").read_text(
        encoding="utf-8")

    assert "_service.start()" not in service_source
    assert "vision_service" not in boot_source
    assert "vision_service" not in main_source
    assert 'snapshot["actuation_enabled"] = False' in service_source
    assert "stop_requested" in visual_source
    assert "ready_callback" in visual_source
    assert "def prepare_vision():" in visual_source
    assert "timeout=timeout" in (ROOT.parent / "K230" / "_Color_Blocks" /
                                  "color_detect.py").read_text(encoding="utf-8")
    assert "vision_service.py\", \"/sdcard/vision_service.py" in uploader


def main():
    test_nonblocking_start_status_and_clean_stop()
    test_worker_fault_is_reported_and_can_be_stopped_safely()
    test_nonblocking_only_start_never_initializes_camera()
    test_default_camera_prepare_runs_on_calling_thread()
    test_service_is_manual_and_observe_only_in_source()
    print("PASS: non-blocking vision service lifecycle tests")


if __name__ == "__main__":
    main()
