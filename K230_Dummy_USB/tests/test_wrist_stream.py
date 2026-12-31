"""在模拟串口中执行实际生成的板端脚本，不使用本机网络、配置或硬件。"""

from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from workbench import wrist_stream as ws


OWNER = "1" * 32
OTHER = "2" * 32
HOST, PEER = "192.168.4.5", "192.168.4.2"


class Board:
    def __init__(self):
        self.rx = bytearray()
        self.tx = []
        self.program = bytearray()
        self.raw = False
        self.t = 0
        self.worker = None
        self.clients = []
        self.vision = {"state": "STOPPED", "thread_running": False}
        self.media, self.sensor, self.encoder, self.srv = Mock(), Mock(), Mock(), Mock()
        self.unbind = Mock(return_value=0)
        self.sensor.bind_info.return_value = (1, 2, 3)
        self.srv.accept.side_effect = self.accept
        self.sta = Mock()
        self.sta.ifconfig.return_value = (HOST, "255.255.255.0", "", "")
        self.sta.config.return_value = "mock-lan"
        self.sta.isconnected.return_value = True
        self.modules = {
            "sys": NS(modules={}), "gc": Mock(), "uselect": NS(),
            "mpp": NS(sys=NS(kd_mpi_sys_unbind=self.unbind)),
            "mpp.sys_struct": NS(k_mpp_chn=NS),
            "vision_service": NS(get_service=lambda: NS(status=lambda _: self.vision)),
            "dummy_controller": NS(get_controller=lambda: NS(authorization_status=lambda _: {"motion_armed": False})),
            "time": NS(ticks_ms=lambda: self.t, ticks_diff=lambda a, b: a-b, sleep_ms=self.sleep),
            "socket": NS(AF_INET=2, SOCK_STREAM=1, socket=lambda *_: self.srv),
            "network": NS(WLAN=lambda _: self.sta, STA_IF=0),
            "uctypes": NS(bytes_at=lambda a, b: b"frame"),
            "_thread": NS(start_new_thread=self.start_thread),
            "media.sensor": NS(Sensor=Mock(return_value=self.sensor), CAM_CHN_ID_0=0),
            "media.media": NS(MediaManager=self.media, VIDEO_ENCODE_MOD_ID=0,
                              VENC_DEV_ID=0, VENC_CHN_ID_0=0),
            "media.vencoder": NS(Encoder=lambda: self.encoder, ChnAttrStr=Mock(),
                                 StreamData=lambda: NS(pack_cnt=1, data_size=[5], data=[0])),
        }
        import builtins
        self.globals = {"__builtins__": dict(vars(builtins),
                                             __import__=lambda name, *args: self.modules[name]),
                        "print": lambda s: self.rx.extend((s + "\r\n").encode())}

    def start_thread(self, callback, args):
        # 由用例推进虚拟时间和工作线程，不创建任何线程。
        self.worker = callback

    def sleep(self, delay):
        self.t += delay
        if self.worker and self.globals["_CW_STATE"]["stop"]:
            self.worker()

    def accept(self):
        if self.clients:
            return self.clients.pop(0)
        self.t += 100
        raise OSError(11)

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, size):
        assert self.rx, "通讯协议异常"
        chunk = bytes(self.rx[:size])
        del self.rx[:size]
        return chunk

    def write(self, data):
        self.tx.append(data)
        if data == b"\x01":
            self.rx.extend(b"raw REPL; CTRL-B to exit\r\n>")
            self.raw = True
        elif data == b"\x02":
            self.raw = False
            self.rx.extend(b">>> ")
        elif data == b"\x04":
            assert self.raw and self.program
            self.rx.extend(b"OK")
            exec(bytes(self.program), self.globals)
            self.program.clear()
            self.rx.extend(b"\x04\x04>")
        else:
            assert self.raw
            self.program.extend(data)
        return len(data)


@pytest.fixture
def board(monkeypatch):
    monkeypatch.setattr(ws, "load_wifi_config", Mock(return_value={
        "ssid": "mock-lan", "password": "mock-only", "wrist_tcp_port": 8088}))
    monkeypatch.setattr(ws, "time", NS(sleep=lambda _: None))
    udp = Mock()
    udp.getsockname.return_value = (PEER, 3000)
    from contextlib import nullcontext
    monkeypatch.setattr(ws, "socket", NS(AF_INET=2, SOCK_DGRAM=2,
                                         socket=lambda *_: nullcontext(udp)))
    b = Board()
    yield b
    assert b"\x03" not in b"".join(b.tx)
    assert not b.raw


def test_own_reuse_and_stop_only_own_stream(board):
    assert ws.start(board, OWNER) == (HOST, 8088)
    assert ws.start(board, OWNER) == (HOST, 8088)
    assert b"mock-only" not in b"".join(board.tx)
    assert b"mock-lan" not in b"".join(board.tx)
    board.srv.bind.assert_called_once_with((HOST, 8088))
    ws.load_wifi_config.assert_called_once()
    with pytest.raises(RuntimeError, match="占用"):
        ws.start(board, OTHER)
    with pytest.raises(RuntimeError, match="占用"):
        ws.stop(board, OTHER)
    board.sensor.stop.assert_not_called()
    ws.stop(board, OWNER)
    ws.stop(board, OWNER)
    assert board.globals["_CW_STATE"] is None
    board.sensor.stop.assert_called_once()
    board.unbind.assert_called_once_with(NS(mod_id=1, dev_id=2, chn_id=3),
                                         NS(mod_id=0, dev_id=0, chn_id=0))
    board.encoder.Destroy.assert_called_once()
    board.media.deinit.assert_called_once()


@pytest.mark.parametrize("condition", ["RUNNING", "thread", "_HUD", "_CW_STATE", "capture"])
def test_conflicts_rejected_before_loading_settings(board, condition):
    if condition == "RUNNING":
        board.vision["state"] = "RUNNING"
    elif condition == "thread":
        board.vision["thread_running"] = True
    elif condition == "capture":
        board.modules["sys"].modules["calibration_capture"] = NS(_session=NS(state="READY"))
    else:
        board.globals[condition] = {"ver": 9, "alive": True}
    with pytest.raises(RuntimeError, match="占用"):
        ws.start(board, OWNER)
    ws.load_wifi_config.assert_not_called()
    board.media.init.assert_not_called()
    board.sensor.stop.assert_not_called()


def test_authentication_before_frames_and_auto_close(board):
    ws.start(board, OWNER)
    stranger, invalid, valid = Mock(), Mock(), Mock()
    invalid.recv.return_value = OTHER.encode()
    valid.recv.side_effect = [OWNER[:11].encode(), OSError(11), OWNER[11:].encode()]
    packets = []

    def send(data):
        packets.append(bytes(data))
        raise OSError(104)

    valid.send.side_effect = send
    board.clients = [(stranger, ("192.168.4.6", 10)), (invalid, (PEER, 10)), (valid, (PEER, 11))]
    board.worker()
    stranger.recv.assert_not_called()
    invalid.send.assert_not_called()
    assert len(packets) == 1 and packets[0][:4] == b"JPEG" and packets[0][12:] == b"frame"
    assert 8000 <= board.t < 8500
    assert board.globals["_CW_STATE"] is None
    board.media.deinit.assert_called_once()


def test_no_client_expiry(board):
    ws.start(board, OWNER)
    board.worker()
    assert 20000 <= board.t < 20500
    assert board.globals["_CW_STATE"] is None
    board.srv.close.assert_called_once()
    board.sensor.stop.assert_called_once()


def test_fresh_board_lock_check(board):
    board.modules["dummy_controller"].get_controller = lambda: NS(authorization_status=lambda _: {"motion_armed": True})
    with pytest.raises(RuntimeError, match="运动已锁定"):
        ws.start(board, OWNER)
    board.sensor.reset.assert_not_called()


def test_busy_encoder_does_not_unbind_or_retry(board):
    board.media.link.side_effect = RuntimeError("already bound")
    with pytest.raises(RuntimeError, match="没有启动"):
        ws.start(board, OWNER)
    board.media.link.assert_called_once()
    board.unbind.assert_not_called()
    board.media.deinit.assert_not_called()
    board.sensor.stop.assert_called_once()
    board.srv.close.assert_called_once()


def test_encoder_timeout_releases_link_without_releasing_an_invalid_frame(board):
    board.encoder.GetStream.return_value = -1
    with pytest.raises(RuntimeError, match="没有启动"):
        ws.start(board, OWNER)
    assert board.encoder.GetStream.call_args.args[-1] == 1000
    board.encoder.ReleaseStream.assert_not_called()
    board.unbind.assert_called_once()
    board.encoder.Destroy.assert_called_once()
    board.media.deinit.assert_called_once()
    assert board.globals["_CW_STATE"] is None


def test_preview_has_its_own_skip_and_keeps_original_resolution(board):
    from tools.imitation.config import DEFAULT_WRIST_SKIP
    ws.start(board, OWNER)
    st = board.globals["_CW_STATE"]
    assert (st["w"], st["h"], st["skip"]) == (640, 480, 2)
    assert DEFAULT_WRIST_SKIP == 3
    ws.stop(board, OWNER)


def test_no_raw_confirmation_no_ctrl_d(board, monkeypatch):
    def fail(*args):
        raise TimeoutError("mock-only")
    monkeypatch.setattr(ws.RawRepl, "_read_until", fail)
    with pytest.raises(RuntimeError) as caught:
        ws.start(board, OWNER)
    assert "mock-only" not in str(caught.value)
    assert board.tx == [b"\x01", b"\x02"]


def test_invalid_owner_and_secret_safe_error(board):
    with pytest.raises(ValueError):
        ws.start(board, "bad\nowner")
    assert not board.tx
    board.sta.isconnected.side_effect = RuntimeError("mock-lan mock-only " + OWNER)
    with pytest.raises(RuntimeError) as caught:
        ws.start(board, OWNER)
    assert not any(s in str(caught.value) for s in ("mock-lan", "mock-only", OWNER))
    board.sensor.reset.assert_not_called()


def test_network_does_not_switch_or_retry(board):
    board.sta.config.return_value = "different-lan"
    with pytest.raises(RuntimeError, match="局域网"):
        ws.start(board, OWNER)
    board.sta.disconnect.assert_not_called()
    board.sta.connect.assert_not_called()
    board.sta.isconnected.return_value = False
    with pytest.raises(RuntimeError, match="局域网"):
        ws.start(board, OWNER)
    board.sta.connect.assert_called_once()
    board.sensor.reset.assert_not_called()


@pytest.mark.parametrize("ap", [NS(ssid=b"mock-lan"), {"ssid": "mock-lan"}, b"mock-lan"])
def test_canmv_status_ap_when_essid_returns_true(board, ap):
    board.sta.config.return_value = True
    board.sta.status.return_value = ap
    assert ws.start(board, OWNER) == (HOST, 8088)
    board.sta.status.assert_called_once_with("ap")
    board.sta.connect.assert_not_called()
    ws.stop(board, OWNER)


@pytest.mark.parametrize("ap", [NS(ssid=b"other"), True, None, {}, NS(ssid=b"")])
def test_no_stream_on_unconfirmed_canmv_hotspot(board, ap):
    board.sta.config.return_value = True
    board.sta.status.return_value = ap
    with pytest.raises(RuntimeError, match="局域网"):
        ws.start(board, OWNER)
    board.sta.disconnect.assert_not_called()
    board.sta.connect.assert_not_called()
    board.srv.bind.assert_not_called()
    board.sensor.reset.assert_not_called()


@pytest.mark.parametrize("address", ["8.8.8.8", "192.168.5.1", PEER])
def test_refuse_nonlocal_destinations_before_camera_start(board, address):
    board.sta.ifconfig.return_value = (address, "255.255.255.0", "", "")
    with pytest.raises(RuntimeError, match="私网|局域网"):
        ws.start(board, OWNER)
    board.srv.bind.assert_not_called()
    board.sensor.reset.assert_not_called()
