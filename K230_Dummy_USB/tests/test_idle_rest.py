"""在主机上检查板端单次回位，不连接串口或真实驱动。"""

import ast
import importlib
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from workbench import standby
from workbench.simulator import RESTING


ROOT = Path(__file__).resolve().parents[1]
START = (0., -35., 155., 2.743, 5., 0.)


@pytest.fixture
def board(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "canmv"))
    module = importlib.import_module("idle_rest")
    robot = Mock()
    robot.set_joint_speed.return_value = None  # 真固件的 void 回执
    robot.move_j.return_value = True
    control = Mock()
    control.robot.return_value = robot
    control.arm_motion.return_value = control.disarm.return_value = True
    control.get_controller.return_value.authorization_status.return_value = {
        "maintenance_armed": False, "motion_armed": False}
    snap = SimpleNamespace(joints=START, timestamp_us=450000, reply_age_ms=5,
                           state=0, fault=0, flags=1 | (63 << 9))
    monkeypatch.setattr(module, "_last_request", None)
    monkeypatch.setattr(module, "os", SimpleNamespace(listdir=Mock(return_value=[])))
    monkeypatch.setattr(module, "dc", control)
    monkeypatch.setattr(module.stream, "read_state", Mock(return_value=snap))
    monkeypatch.setattr(module, "local_gripper", Mock())
    monkeypatch.setattr(module, "vision_service", Mock())
    module.local_gripper.status.return_value = {"state": "pulse=2000us"}
    module.vision_service.get_service.return_value.status.return_value = {"state": "STOPPED"}
    args = ("I_UNDERSTAND_MOTION", id(robot), 200000, START, RESTING)
    return SimpleNamespace(mod=module, ctrl=control, robot=robot, state=snap, args=args)


def test_board_check_then_fixed_move_then_immediate_relock(board):
    b = board
    assert b.mod.return_once(*b.args) is True
    assert b.robot.method_calls == [call.set_joint_speed(10.), call.move_j(*RESTING)]
    b.ctrl.arm_motion.assert_called_once_with("I_UNDERSTAND_MOTION", 10)
    b.ctrl.disarm.assert_called_once_with()
    b.ctrl.robot_enable.assert_not_called()
    assert b.mod.local_gripper.method_calls == [call.status()]
    with pytest.raises(RuntimeError, match="重复"):
        b.mod.return_once(*b.args)
    b.robot.move_j.assert_called_once()


@pytest.mark.parametrize("failure", ["arm", "speed", "move", "exception", "lock"])
def test_board_errors_always_relock_and_never_replay(board, failure):
    b = board
    if failure == "arm":
        b.ctrl.arm_motion.side_effect = ValueError("授权错误")
    if failure == "speed":
        b.robot.set_joint_speed.return_value = False
    if failure == "move":
        b.robot.move_j.return_value = False
    if failure == "exception":
        b.robot.move_j.side_effect = OSError("USB故障")
    if failure == "lock":
        b.ctrl.disarm.return_value = False
    if failure == "move":
        assert b.mod.return_once(*b.args) is False
    else:
        with pytest.raises((RuntimeError, OSError, ValueError)):
            b.mod.return_once(*b.args)
    b.ctrl.disarm.assert_called_once()
    assert b.robot.move_j.call_count == int(failure not in ("arm", "speed"))
    with pytest.raises(RuntimeError, match="重复"):
        b.mod.return_once(*b.args)
    b.ctrl.arm_motion.assert_called_once()


@pytest.mark.parametrize("field,value", [
    ("state", 1), ("flags", 63 << 9), ("flags", 1), ("fault", 1),
    ("reply_age_ms", 25), ("timestamp_us", 1900000), ("timestamp_us", 200000),
    ("joints", (1.,) + START[1:]), ("joints", (float("nan"),) + START[1:]),
    ("joints", (0., -78., 182., 0., 0., 0.)),
])
def test_last_moment_change_blocks_authorization(board, field, value):
    b = board
    setattr(b.state, field, value)
    with pytest.raises((RuntimeError, ValueError)):
        b.mod.return_once(*b.args)
    b.ctrl.arm_motion.assert_not_called()
    assert not b.robot.method_calls


@pytest.mark.parametrize("reason", ["foreign", "goal", "grip", "offline", "vision",
                                    "maintenance", "unneeded"])
def test_target_cannot_be_replaced_and_interlocks_hold(board, reason):
    b = board
    args = list(b.args)
    if reason == "foreign":
        args[1] += 1
    if reason == "goal":
        args[-1] = START
    if reason == "grip":
        b.mod.local_gripper.status.return_value = {"state": "pulse=1100us"}
    if reason == "offline":
        b.mod.os.listdir.return_value = ["offline_motion_test.enable"]
    if reason == "vision":
        b.mod.vision_service.get_service.return_value.status.return_value = {"state": "RUNNING"}
    if reason == "maintenance":
        b.ctrl.get_controller.return_value.authorization_status.return_value["maintenance_armed"] = True
    if reason == "unneeded":
        args[3] = b.state.joints = RESTING
    with pytest.raises((ValueError, RuntimeError)):
        b.mod.return_once(*args)
    b.ctrl.arm_motion.assert_not_called()
    assert not b.robot.method_calls


def test_host_payload_roundtrips_to_board_and_fits_cli_envelope(board, monkeypatch):
    from cli.k230_protocol import K230RpcProtocol
    from workbench import simulator
    b = board
    b.ctrl.get_controller.return_value.rgb_enabled = True
    b.state.timestamp_us = 200000
    monkeypatch.setitem(sys.modules, "gripper", SimpleNamespace(state=lambda: "pulse=2000us"))
    monkeypatch.setitem(sys.modules, "vision_service", b.mod.vision_service)
    # 仅执行工程内静态、只读的探测表达式，使用假设备。
    wrapped = K230RpcProtocol.wrap_call(1, standby.PROBE, standby.PROBE_PAYLOAD)
    expression = simulator._CALL_RE.search(wrapped).group(3)
    result = eval(expression, {"dc": b.ctrl})
    assert len(repr(result)) < 240
    sample = standby.Sample.parse(repr(result))
    sample.check()
    payload = sample.return_payload(standby.resting_pose())
    args = ast.literal_eval(payload.split("return_once", 1)[1])
    assert args == b.args
    b.state.timestamp_us += 200000
    assert b.mod.return_once(*args)
    b.robot.move_j.assert_called_once_with(*RESTING)


def test_module_only_deployment_does_not_touch_controller_or_boot(monkeypatch):
    from tools import upload_canmv_files as upload
    monkeypatch.setattr(sys, "argv", ["upload", "--port", "SIM", "--idle-rest-only"])
    monkeypatch.setattr(upload, "find_k230_port", lambda port: port)
    from unittest.mock import MagicMock
    monkeypatch.setattr(upload.serial, "Serial", MagicMock())
    for name in ("enter_friendly_repl", "prepare_hot_deploy", "upload", "command"):
        monkeypatch.setattr(upload, name, Mock())
    upload.main()
    upload.upload.assert_called_once()
    args, kw = upload.upload.call_args
    assert args[1].name == "idle_rest.py" and args[1].is_file()
    assert args[2] == "/sdcard/idle_rest.py"
    assert kw == dict(module_names=("idle_rest",), stop_controller=False)
    assert upload.prepare_hot_deploy.call_args.kwargs["stop_vision"] is False
    upload.command.assert_not_called()


def test_controller_gates_and_actual_fibre_endpoints_after_normal_expiry(monkeypatch):
    """真实的授权器、协议编码与板端 API，只有 USB 传输及外围硬件是假设备。"""
    monkeypatch.syspath_prepend(str(ROOT / "canmv"))
    import dummy_controller as dc
    import dummy_interface as di
    import idle_rest
    from tests.test_canmv_controller import FakeClock, drive_ready, make_controller
    from tests.test_dummy_stream import pack_state

    present, clock, protocols = {"value": False}, FakeClock(), []
    controller = make_controller(present, clock, [], protocols)
    drive_ready(controller, present)
    transport = protocols[-1]
    transport.profile = di.PROFILE_STREAM
    original = transport.call

    def call_usb(ep, *args, **kw):
        original(ep, *args, **kw)
        if ep == di.EP_STREAM_STATE:
            return pack_state(350000, 1, 1 | 63 << 9, START, state=0)
        if ep == di.ROBOT_FUNCTIONS["move_j"][2][0]:
            return di.pack_value("bool", True)
        return b""

    monkeypatch.setattr(transport, "call", call_usb)
    monkeypatch.setattr(dc, "get_controller", lambda: controller)
    monkeypatch.setattr(idle_rest, "_last_request", None)
    monkeypatch.setattr(idle_rest, "os", SimpleNamespace(listdir=lambda _: []))
    monkeypatch.setattr(idle_rest, "local_gripper", SimpleNamespace(status=lambda: {"state": "pulse=2000us"}))
    vision = SimpleNamespace(status=lambda _: {"state": "STOPPED"})
    monkeypatch.setattr(idle_rest, "vision_service", SimpleNamespace(get_service=lambda: vision))
    assert dc.arm_motion("I_UNDERSTAND_MOTION", 300) is True
    clock.advance(305000)
    assert controller.authorization_status(False)["motion_armed"] is False
    transport.calls.clear()
    with pytest.raises(RuntimeError, match="未解锁"):
        dc.move_j(*RESTING)
    assert not transport.calls
    assert idle_rest.return_once("I_UNDERSTAND_MOTION", id(dc.robot()), 290000, START, RESTING)
    assert [entry[0] for entry in transport.calls] == [343, 326, 325, 310, 311, 312, 313, 314, 315, 309, 316]
    assert di.unpack_value("float", transport.calls[1][1]) == 10.
    assert tuple(di.unpack_value("float", c[1]) for c in transport.calls[3:9]) == RESTING
    assert controller.authorization_status(False) == dict(motion_armed=False, maintenance_armed=False)
    with pytest.raises(RuntimeError, match="未解锁"):
        dc.move_j(*START)
