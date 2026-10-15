"""Offline tests for structured PC <-> K230 command correlation."""

from __future__ import annotations

import contextlib
import importlib
import io
import json
import pathlib
import sys


ROOT = pathlib.Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "canmv"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from cli.k230_protocol import (  # noqa: E402
    FRAME_PREFIX,
    K230RpcProtocol,
    RpcFrame,
)
from cli.session import (  # noqa: E402
    FAILED,
    RETURNED,
    TIMED_OUT,
    RequestTracker,
    command_timeout,
)
from cli.main import DummyCli  # noqa: E402
import cli.main  # noqa: E402

# 测试里的 DummyCli 不得写实机事件日志 calibration_data/cli_events.log。
cli.main.EVENT_LOG_PATH = None


def _frame(phase, request_id=None, label="status", **fields):
    payload = {"version": 1, "phase": phase, "label": label}
    if request_id is not None:
        payload["id"] = request_id
    payload.update(fields)
    parsed = K230RpcProtocol.parse_line(FRAME_PREFIX + json.dumps(payload))
    assert parsed is not None
    return parsed


def test_k230_wrapper_emits_parseable_lifecycle_without_eval():
    cli_rpc = importlib.import_module("cli_rpc")
    output = io.StringIO()

    def fail():
        raise RuntimeError("模拟失败")

    with contextlib.redirect_stdout(output):
        cli_rpc.hello()
        assert cli_rpc.run(7, "status", lambda: {"ready": True}) is None
        assert cli_rpc.run(8, "movej", fail) is None

    frames = [K230RpcProtocol.parse_line(line)
              for line in output.getvalue().splitlines()]
    assert all(frame is not None for frame in frames)
    assert [frame.phase for frame in frames] == [
        "HELLO", "STARTED", "RETURNED", "STARTED", "ERROR"]
    assert frames[2].request_id == 7
    assert "ready" in frames[2].data["result"]
    assert frames[4].data["error_type"] == "RuntimeError"
    assert frames[4].data["message"] == "模拟失败"

    source = (ROOT / "canmv" / "cli_rpc.py").read_text(encoding="utf-8")
    assert "eval(" not in source
    assert "exec(" not in source


def test_pc_protocol_wraps_only_trusted_generated_calls():
    protocol = K230RpcProtocol()
    wrapped = protocol.wrap_call(
        12,
        "robot speed 20",
        "import dummy_controller as dc; dc.set_joint_speed(20.0)",
    )
    assert wrapped is not None
    assert "_dcli.run(12" in wrapped
    assert "lambda: (dc.set_joint_speed(20.0))" in wrapped
    assert "eval(" not in wrapped and "exec(" not in wrapped

    vision = protocol.wrap_call(
        13, "vision status",
        "import vision_service as vs; vs.status()")
    assert vision is not None and "vs.status()" in vision
    gripper = protocol.wrap_call(
        14, "hand close",
        "import local_gripper as grip; grip.set_pulse_us(1100)")
    assert gripper is not None and "grip.set_pulse_us(1100)" in gripper
    assert protocol.wrap_call(15, "py", "print('unsafe raw path')") is None
    assert protocol.parse_line("ordinary K230 output") is None
    assert protocol.parse_line(FRAME_PREFIX + "not-json") is None
    assert "cli_rpc.py" in protocol.handshake_source()


def test_request_tracker_correlates_results_and_never_claims_motion_complete():
    current = [100.0]
    tracker = RequestTracker(clock=lambda: current[0])
    assert tracker.handle(_frame("HELLO"))[0].kind == "INFO"
    assert tracker.rpc_available is True

    request = tracker.begin("movej 0 0 90 0 0 0", timeout_s=10)
    tracker.mark_sent(request.request_id)
    started = tracker.handle(_frame("STARTED", request.request_id))
    assert "开始处理" in started[0].message
    assert tracker.has_active()

    returned = tracker.handle(
        _frame("RETURNED", request.request_id, result="True"))
    assert returned[0].kind == "SUCCESS"
    assert "不代表机械臂物理动作已经完成" in returned[0].message
    assert "运动完成" not in returned[0].message
    assert request.phase == RETURNED
    assert not tracker.has_active()

    failed = tracker.begin("status", timeout_s=10)
    tracker.mark_sent(failed.request_id)
    updates = tracker.handle(_frame(
        "ERROR", failed.request_id,
        error_type="ProtocolError", message="ACK超时"))
    assert updates[0].kind == "ERROR"
    assert failed.phase == FAILED


def test_request_timeout_blocks_queue_until_explicit_clear():
    current = [0.0]
    tracker = RequestTracker(clock=lambda: current[0])
    request = tracker.begin("status", timeout_s=2)
    tracker.mark_sent(request.request_id)
    current[0] = 3.0
    updates = tracker.expire()
    assert len(updates) == 1
    assert "已锁定后续命令" in updates[0].message
    assert request.phase == TIMED_OUT
    assert tracker.has_active()
    tracker.clear_requests()
    assert not tracker.has_active()

    assert command_timeout("robot home") == 320.0
    assert command_timeout("vision start") == 90.0
    assert command_timeout("status") == 20.0


def test_dummy_cli_wraps_one_request_and_blocks_command_queue():
    class CaptureSerial:
        is_open = True

        def __init__(self):
            self.writes = []

        def write(self, data):
            self.writes.append(bytes(data))
            return len(data)

        def flush(self):
            pass

    output = io.StringIO()
    cli = DummyCli(
        "COM_TEST", 115200, color=False, stream=output,
        input_stream=io.StringIO(), persist_history=False)
    serial = CaptureSerial()
    cli.link.serial = serial
    cli.session.handle(_frame("HELLO"))

    cli._send(
        "movej 0 0 90 0 0 0",
        "import dummy_controller as dc; dc.move_j(0,0,90,0,0,0)")
    assert len(serial.writes) > 1
    assert max(map(len, serial.writes)) <= 32
    wire = b"".join(serial.writes).decode("utf-8")
    assert "_dcli.run(1" in wire
    assert "dc.move_j" in wire
    compile(wire, "<serial>", "exec")

    cli._send("status", "import dummy_controller as dc; dc.status()")
    assert b"".join(serial.writes).decode("utf-8") == wire
    assert "本次命令未发送" in output.getvalue()

    cli._on_serial_line(FRAME_PREFIX + json.dumps({
        "version": 1, "phase": "STARTED", "id": 1,
        "label": "movej 0 0 90 0 0 0"}))
    cli._on_serial_line(FRAME_PREFIX + json.dumps({
        "version": 1, "phase": "RETURNED", "id": 1,
        "label": "movej 0 0 90 0 0 0", "result": "True"}))
    assert not cli.session.has_active()
    assert "动作是否完成需现场确认" in output.getvalue()
    assert "已发送：" not in output.getvalue()
    assert "开始处理：" not in output.getvalue()


def test_normal_rpc_gripper_result_is_one_short_line_and_debug_keeps_details():
    class CaptureSerial:
        is_open = True

        def write(self, data):
            return len(data)

        def flush(self):
            pass

    for mode in ("NORMAL", "DEBUG"):
        output = io.StringIO()
        cli = DummyCli("COM_TEST", 115200, color=False, stream=output,
                       input_stream=io.StringIO(), persist_history=False,
                       log_mode=mode)
        cli.link.serial = CaptureSerial()
        cli._on_serial_line(FRAME_PREFIX + json.dumps({
            "version": 1, "phase": "HELLO"}))
        cli._send("hand close", "import local_gripper as grip; grip.set_pulse_us(1100)")
        for phase, fields in (
                ("STARTED", {}),
                ("RETURNED", {"result": "{'state': 'pulse=1100us', 'last_cli_pulse_us': 1100}"})):
            cli._on_serial_line(FRAME_PREFIX + json.dumps({
                "version": 1, "phase": phase, "id": 1,
                "label": "hand close", **fields}))
        rendered = output.getvalue()
        if mode == "NORMAL":
            assert "夹爪脉宽 1100 µs 已设置；夹持未验证" in rendered
            assert rendered.count("[SYSTEM] ✓") == 1
            assert "已发送：" not in rendered
            assert "开始处理：" not in rendered
            assert "pulse_range_us" not in rendered
        else:
            assert "已发送：" in rendered
            assert "开始处理：" in rendered
            assert "last_cli_pulse_us" in rendered


def test_normal_hand_status_keeps_the_useful_pwm_value():
    output = io.StringIO()
    cli = DummyCli("COM_TEST", 115200, color=False, stream=output,
                   input_stream=io.StringIO(), persist_history=False)
    cli.session.handle(_frame("HELLO"))
    request = cli.session.begin("hand status")
    cli.session.mark_sent(request.request_id)
    cli._on_serial_line(FRAME_PREFIX + json.dumps({
        "version": 1, "phase": "RETURNED", "id": request.request_id,
        "label": "hand status",
        "result": "{'state': 'pulse=700us', 'pwm_active': True, 'last_cli_pulse_us': 700}"}))
    rendered = output.getvalue()
    assert "hand status：PWM 开启，当前 700 µs" in rendered
    assert "pulse_range_us" not in rendered


def test_false_rpc_result_is_not_reported_as_success():
    output = io.StringIO()
    cli = DummyCli("COM_TEST", 115200, color=False, stream=output,
                   input_stream=io.StringIO(), persist_history=False)
    cli.session.handle(_frame("HELLO"))
    request = cli.session.begin("vision start")
    cli.session.mark_sent(request.request_id)
    cli._on_serial_line(FRAME_PREFIX + json.dumps({
        "version": 1, "phase": "RETURNED", "id": request.request_id,
        "label": "vision start", "result": "False"}))
    assert "控制操作未获确认" in output.getvalue()
    assert "[SYSTEM] ✓ vision start" not in output.getvalue()


def test_repl_syntax_error_releases_only_unstarted_rpc_request():
    class CaptureSerial:
        is_open = True

        def write(self, data):
            return len(data)

        def flush(self):
            pass

    output = io.StringIO()
    cli = DummyCli("COM_TEST", 115200, color=False, stream=output,
                   input_stream=io.StringIO(), persist_history=False)
    cli.link.serial = CaptureSerial()
    cli.session.handle(_frame("HELLO"))
    cli._send("robot resting", "import dummy_controller as dc; dc.resting()")
    assert cli.session.has_active()
    cli._on_serial_line("SyntaxError: invalid syntax")
    assert not cli.session.has_active()
    assert "该动作未执行" in output.getvalue()


def main():
    tests = [value for name, value in globals().items()
             if name.startswith("test_") and callable(value)]
    for test in tests:
        test()
    print("CLI RPC tests passed: %d" % len(tests))


if __name__ == "__main__":
    main()
