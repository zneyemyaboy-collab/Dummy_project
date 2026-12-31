"""Exercise the real USB startup and cleanup with virtual serial ports only."""
import ast
from unittest import mock
from types import SimpleNamespace

import pytest

from tools.imitation import cameras, dual_usb
import test_dual_usb as usb_fakes


def test_trace_instrumentation_is_finite_and_does_not_change_legacy_script():
    template = cameras.CAM_TOP_BOARD_SCRIPT
    expected = (template.replace("__W__", "640").replace("__H__", "480")
                .replace("__SKIP__", "1").replace("__MPP_JPEG__", "True"))
    raw = ("\n".join(s for s in expected.splitlines() if s.strip() and not s.lstrip().startswith("#")) + "\n").encode()
    assert cameras._build_cam_top_board_script(640,480,1,True) == raw
    traced = cameras._build_cam_top_board_script(640,480,1,True,trace_usb_steps=True)
    ast.parse(traced)
    assert b"\n".join(s for s in traced.split(b"\n") if b'@@USB_STEP:' not in s) == raw
    stage_lines = [s for s in traced.splitlines() if b'@@USB_STEP:' in s]
    assert 6 <= len(stage_lines) <= 10
    for stage in ("sensor_create","sensor_reset","media_init","encoder_start","sensor_run","warmup"):
        assert b"@@USB_STEP:"+stage.encode()+b"'" in traced
    for node in ast.walk(ast.parse(traced)):
        if isinstance(node, (ast.While, ast.For)):
            assert "@@USB_STEP:" not in ast.unparse(node)


def test_split_trace_ignores_untrusted_data_and_frames():
    data = bytearray(b"OK@@USB_STEP:sensor_create\r\n@@USB_STEP:sensor_re")
    assert cameras._parse_last_usb_step(data) == "sensor_create"
    data += b"set\n@@USB_STEP:untrusted\n"
    assert cameras._parse_last_usb_step(data) == "sensor_reset"
    data += b"@@TOP_READY HW\n@@USB_STEP:warmup\n@@FRM:7,44\n"
    original = bytes(data)
    assert cameras._parse_last_usb_step(data) == "sensor_reset"
    assert original == data


@pytest.fixture
def rig():
    fixture = usb_fakes.DualUsbTestCase()
    fixture.setUp()
    try:
        yield fixture
    finally:
        fixture.tearDown()


@pytest.mark.parametrize("camera",["cam_top","cam_wrist"])
@pytest.mark.parametrize("stage",["sensor_create","sensor_reset","media_init","encoder_start","sensor_run","warmup"])
def test_board_failure_captured_before_teardown(rig,camera,stage):
    selected = rig.top_board if camera=="cam_top" else rig.wrist_board
    selected.script_fail_output = b"@@USB_STEP:" + stage.encode() + b"\r\nprivate-serial-output"
    hub=dual_usb.DualUsbHub(log=lambda _:None)
    with pytest.raises(RuntimeError):
        hub.start()
    assert hub.startup_failure=={"camera":camera,"stage":stage}
    assert hub.top_client is None and hub.wrist_client is None
    assert selected.closed_count==1
    if camera=="cam_top":assert not rig.wrist_board.uploaded_scripts
    else:assert rig.top_board.clean_stops==1


def test_identity_failure_never_uploads_and_success_clears_previous_failure(rig):
    rig.top_board.verify_error=RuntimeError("do not log port or chip id")
    hub=dual_usb.DualUsbHub(log=lambda _:None)
    with pytest.raises(RuntimeError):
        hub.start()
    assert hub.startup_failure==dict(camera="cam_top",stage="identity")
    assert not rig.top_board.uploaded_scripts
    rig.top_board.verify_error=None
    try:
        hub.start()
        assert hub.startup_failure is None
        for client in (hub.top_client,hub.wrist_client):
            assert client.startup_stage=="streaming"
    finally:
        hub.stop()


def test_ambiguous_attachment_never_guesses_role():
    hub=dual_usb.DualUsbHub()
    with mock.patch.object(dual_usb,"detect_dual_ports",side_effect=ValueError("untrusted")):
        with pytest.raises(ValueError):
            hub.start()
    assert hub.startup_failure==dict(camera="dual",stage="resolve_ports")
    for unsafe in ("secret", ["sensor_run"], b"warmup", object()):
        assert dual_usb._safe_client_startup_stage(SimpleNamespace(startup_stage=unsafe))=="unknown"
