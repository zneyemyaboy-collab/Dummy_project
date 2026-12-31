"""使用虚拟 Raw REPL 验证单张腕部拍摄和串口回调时序。"""

import base64
import binascii
import hashlib
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from test_wrist_stream import Board, OWNER, OTHER
from workbench import wrist_stream, wrist_usb


JPEG = b"\xff\xd8" + bytes(range(256)) * 64 + b"\xff\xd9"


@pytest.fixture
def board(monkeypatch):
    b = Board()
    b.modules["ubinascii"] = NS(b2a_base64=lambda v, _: base64.b64encode(v),
                               hexlify=binascii.hexlify)
    b.modules["hashlib"] = hashlib
    b.modules["_thread"].allocate_lock = Mock
    b.modules["time"].sleep_ms = lambda delay: setattr(b, "t", b.t + delay)
    b.sensor.snapshot.return_value.compress.return_value = JPEG
    monkeypatch.setattr(wrist_stream, "time", NS(sleep=lambda _: None))
    monkeypatch.setattr(wrist_usb, "time", NS(sleep=lambda _: None, monotonic=lambda: b.t / 1000))
    monkeypatch.setattr(Board, "in_waiting", property(lambda self: min(27, len(self.rx))))
    yield b
    assert not b.raw and b"\x03" not in b"".join(b.tx)
    assert b"network" not in b"".join(b.tx)
    assert not b.sta.method_calls and not b.encoder.method_calls


def test_original_jpeg_sync_and_close(board):
    wrist_usb.start(board, OWNER)
    board.sensor.set_framesize.assert_called_once_with(width=640, height=480, chn=0)
    board.sensor.set_pixformat.assert_called_once_with(board.modules["media.sensor"].Sensor.RGB565, chn=0)
    old = board.globals["print"]

    def with_logs(text):
        old(text)
        if text.startswith("@WU:0:"):
            old("status log")
    board.globals["print"] = with_logs
    pending = []
    assert wrist_usb.fetch(board, OWNER, lambda: pending.append(len(board.rx))) == JPEG
    assert len(pending) == 1 and pending[0] > len(JPEG)
    board.sensor.snapshot.return_value.compress.assert_called_once_with(quality=40)
    wrist_usb.stop(board, OWNER)
    wrist_usb.stop(board, OWNER)
    board.sensor.stop.assert_called_once()
    board.media.deinit.assert_called_once()
    assert board.globals["_CW_STATE"] is None


def test_wrong_owner_and_rearm_refused(board):
    wrist_usb.start(board, OWNER)
    for operation in (wrist_usb.start, wrist_usb.stop):
        with pytest.raises(RuntimeError, match="占用"):
            operation(board, OTHER)
    cb = Mock()
    with pytest.raises(RuntimeError):
        wrist_usb.fetch(board, OTHER, cb)
    board.modules["dummy_controller"].get_controller = lambda: NS(
        authorization_status=lambda _: {"motion_armed": True})
    with pytest.raises(RuntimeError, match="锁定"):
        wrist_usb.fetch(board, OWNER, cb)
    cb.assert_not_called()
    board.sensor.stop.assert_not_called()
    wrist_usb.stop(board, OWNER)


def test_wifi_owner_untouched_and_start_failure_cleaned(board):
    board.globals["_CW_STATE"] = {"ver": 9, "alive": True, "wb_owner": OWNER.encode()}
    with pytest.raises(RuntimeError, match="占用"):
        wrist_usb.start(board, OWNER)
    board.sensor.reset.assert_not_called()
    board.globals["_CW_STATE"] = None
    board.sensor.run.side_effect = OSError()
    with pytest.raises(RuntimeError, match="失败"):
        wrist_usb.start(board, OWNER)
    board.sensor.run.assert_called_once()
    board.sensor.stop.assert_called_once()
    board.media.deinit.assert_called_once()


def test_watchdog_and_old_worker(board):
    wrist_usb.start(board, OWNER)
    board.worker()
    assert board.t == 30000
    board.sensor.stop.assert_called_once()
    assert board.globals["_CW_STATE"] is None
    previous = board.worker
    wrist_usb.start(board, OTHER)
    previous()
    board.sensor.stop.assert_called_once()
    assert board.globals["_CW_STATE"]["usb_owner"] == OTHER.encode()


def test_missing_chunk_and_callback_error_do_not_leave_unread_jpeg(board):
    wrist_usb.start(board, OWNER)
    old = board.globals["print"]
    board.globals["print"] = lambda s: None if s.startswith("@WU:576:") else old(s)
    with pytest.raises(RuntimeError, match="不连续"):
        wrist_usb.fetch(board, OWNER, Mock())
    board.globals["print"] = old
    with pytest.raises(RuntimeError, match="俯视"):
        wrist_usb.fetch(board, OWNER, Mock(side_effect=ValueError()))
    assert not board.rx
    wrist_usb.stop(board, OWNER)


def test_size_limit(board):
    wrist_usb.start(board, OWNER)
    board.sensor.snapshot.return_value.compress.return_value = b"x"*65537
    with pytest.raises(RuntimeError, match="64 KiB"):
        wrist_usb.fetch(board, OWNER, Mock())
    assert not board.rx
